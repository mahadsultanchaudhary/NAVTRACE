"""Project and import routes (tasks 9.14; Requirements 1.1 to 1.3, 6.4, 6.6, 10.6, 11.4, 33.4, 33.5, 33.10).

All state-changing routes sit behind the Host/Origin guard in `guard.py` (added in `create_app`).

What the browser may send:
- One local path, to the model file the developer chose (and optionally the folder it lives in).
  `resolve_import_selection` checks it. After that the browser only sends ids issued by the server
  (import id, project id) and joint names, numbers and choices. No later request carries a path.
- Request bodies must be JSON. FastAPI refuses other content types for these bodies.

Responses are data: `{"ok": bool, "issues": [...]}` with readable reasons. Raw MuJoCo text and
stack traces appear only as secondary `detail`.
"""

from __future__ import annotations

from collections.abc import Callable
from typing import Any

from fastapi import APIRouter, Query, Request
from fastapi.responses import JSONResponse

from navtrace.importer.issues import ImportIssue
from navtrace.importer.preflight import TRUST_WARNING
from navtrace.importer.uploads import ALLOWED_EXTENSIONS, is_upload_id
from navtrace.importer.urdf_actuators import DEFAULT_KV, SUPPORTED_SUBSET, WheelInputs
from navtrace.projects.manager import (
    DEFAULT_INCIDENT_CHOICE,
    Project,
    ProjectManager,
    is_valid_id,
)

SUPPORTED_MODELS_TEXT = (
    "Supported in this version: MJCF models (.xml) that have their own velocity actuators on two wheel joints "
    "(you confirm the joints; NAVTRACE does not add actuators to MJCF), and URDF models "
    f"(.urdf) with {SUPPORTED_SUBSET}, where NAVTRACE adds the wheel actuators after you confirm the joints. "
    "Meshes: binary STL and OBJ. Textures (.png, .jpg) are not supported in this version. "
    "Other models may compile, but then only the Passive profile is offered. "
    "NAVTRACE does not claim that arbitrary models are supported."
)
_WHEEL_KEYS = ("left_joint", "right_joint", "wheel_radius_m", "wheel_separation_m", "ctrl_min", "ctrl_max",
               "base_body", "kv", "force_limit")


def issue_dict(i: ImportIssue) -> dict[str, Any]:
    return {"code": i.code, "reason": i.reason, "field": i.field, "path": i.path, "detail": i.detail}


def _fail(status: int, issues: list[ImportIssue] | list[dict[str, Any]], **extra: Any) -> JSONResponse:
    items = [issue_dict(i) if isinstance(i, ImportIssue) else i for i in issues]
    return JSONResponse({"ok": False, "issues": items, **extra}, status_code=status)


def _bad(code: str, reason: str, fld: str = "") -> JSONResponse:
    return _fail(400, [ImportIssue(code, reason, fld, "")])


def project_dict(p: Project) -> dict[str, Any]:
    d = p.to_dict()
    profiles = list(p.supported_features.get("control_profiles", []))
    d["differential_drive_available"] = "differential_drive" in profiles
    fmt = p.source.get("format")
    imported = p.source.get("kind") == "import"
    d["wheel_setup_available"] = imported and fmt in ("URDF", "MJCF")
    d["wheel_setup_mode"] = ("urdf_add_actuators" if fmt == "URDF" else "mjcf_native_actuators") if imported else None
    return d


def report_dict(report: Any) -> dict[str, Any]:
    d = report.to_dict()
    d.pop("staged_main_file", None)  # server-side paths stay on the server
    d.pop("staged_files", None)
    d["trust_warning"] = TRUST_WARNING
    d["supported_models"] = SUPPORTED_MODELS_TEXT
    return d


def build_router(get_manager: Callable[[], ProjectManager]) -> APIRouter:
    router = APIRouter(prefix="/api")

    @router.get("/supported")
    def supported() -> dict[str, Any]:
        return {"text": SUPPORTED_MODELS_TEXT, "urdf_subset": SUPPORTED_SUBSET, "trust_warning": TRUST_WARNING,
                "textures_supported": False, "default_kv": DEFAULT_KV, "default_incident_choice": DEFAULT_INCIDENT_CHOICE}

    @router.get("/examples")
    def examples() -> dict[str, Any]:
        return {"examples": get_manager().examples()}

    @router.get("/projects")
    def list_projects() -> dict[str, Any]:
        return {"projects": [s.to_dict() for s in get_manager().list()]}

    @router.post("/projects/from-example")
    def from_example(body: dict[str, Any]) -> JSONResponse:
        ex = body.get("example_id")
        if not isinstance(ex, str):
            return _bad("example_invalid", "Choose one of the built-in examples.", "example_id")
        res = get_manager().create_from_example(ex)
        if not res.ok or res.project is None:
            return _fail(404, res.issues)
        return JSONResponse({"ok": True, "project": project_dict(res.project)}, status_code=201)

    # ---- import
    @router.post("/imports/preflight")
    def preflight(body: dict[str, Any]) -> JSONResponse:
        m = get_manager()
        session, issues = m.begin_import(body.get("main_file"), body.get("source_dir"))
        if session is None:
            return _fail(400, issues)
        ready = session.report.ready_to_simulate
        out = {"ok": True, "ready_to_simulate": ready, "import_id": session.import_id if ready else None,
               "report": report_dict(session.report)}
        if not ready:
            m.discard_import(session.import_id)  # nothing to create from; remove the staged copy now
        return JSONResponse(out)

    @router.post("/imports/{import_id}/create")
    def create_import(import_id: str, body: dict[str, Any]) -> JSONResponse:
        if not is_valid_id(import_id):
            return _bad("import_id_invalid", "That is not a valid import id.", "import_id")
        name = body.get("name")
        if name is not None and not isinstance(name, str):
            return _bad("name_invalid", "The project name must be text.", "name")
        res = get_manager().create_from_session(import_id, name)
        if not res.ok or res.project is None:
            return _fail(409 if res.issues and res.issues[0].code == "not_ready" else 404, res.issues)
        return JSONResponse({"ok": True, "project": project_dict(res.project)}, status_code=201)

    @router.delete("/imports/{import_id}")
    def discard_import(import_id: str) -> JSONResponse:
        if not is_valid_id(import_id):
            return _bad("import_id_invalid", "That is not a valid import id.", "import_id")
        return JSONResponse({"ok": get_manager().discard_import(import_id)})

    # ---- browser folder upload: the browser sends file contents one request per file, never the original location
    upload_status = {"file_too_large": 413, "upload_too_large": 413, "too_many_files": 413, "duplicate_path": 409,
                     "duplicate_path_case": 409, "path_is_folder": 409, "path_under_file": 409, "path_blocked": 409,
                     "path_unwritable": 409}

    def _upload_limits(m: ProjectManager) -> dict[str, Any]:
        lim = m.uploads.limits
        return {"max_file_bytes": lim.max_file_bytes, "max_total_bytes": lim.max_total_bytes, "max_files": lim.max_files,
                "expires_in_s": m.uploads.ttl_s, "allowed_extensions": list(ALLOWED_EXTENSIONS)}

    @router.post("/uploads")
    def create_upload() -> JSONResponse:
        m = get_manager()
        s = m.uploads.create()
        return JSONResponse({"ok": True, "upload_id": s.upload_id, **_upload_limits(m)}, status_code=201)

    @router.put("/uploads/{upload_id}/file")
    async def put_upload_file(upload_id: str, request: Request, path: str = Query(default="")) -> JSONResponse:
        m = get_manager()
        session = m.uploads.get(upload_id)
        if session is None:
            return _fail(404, [ImportIssue("upload_not_found", "That upload is no longer available. Choose the folder again.", "upload_id", "")])
        length = request.headers.get("content-length", "")
        writer, issue = m.uploads.open_file(session, path, int(length) if length.isdigit() else None)
        if issue is not None or writer is None:
            assert issue is not None
            return _fail(upload_status.get(issue.code, 400), [issue])
        try:
            async for chunk in request.stream():
                bad = writer.write(chunk)
                if bad is not None:
                    return _fail(upload_status.get(bad.code, 400), [bad])
            writer.finish()
        except Exception as exc:  # a dropped connection or a disk error: nothing partial is kept
            bad = writer.abort(ImportIssue("upload_interrupted", "The upload of this file was interrupted.", "path", writer.rel, str(exc)))
            return _fail(400, [bad])
        return JSONResponse({"ok": True, "path": writer.rel, "size": writer.written}, status_code=201)

    @router.get("/uploads/{upload_id}")
    def upload_status_route(upload_id: str) -> JSONResponse:
        m = get_manager()
        session = m.uploads.get(upload_id)
        if session is None:
            return _fail(404, [ImportIssue("upload_not_found", "That upload is no longer available. Choose the folder again.", "upload_id", "")])
        return JSONResponse({"ok": True, **session.to_dict(), **_upload_limits(m)})

    @router.post("/uploads/{upload_id}/preflight")
    def upload_preflight(upload_id: str, body: dict[str, Any]) -> JSONResponse:
        if not is_upload_id(upload_id):
            return _bad("upload_id_invalid", "That is not a valid upload id.", "upload_id")
        m = get_manager()
        session, issues = m.begin_import_from_upload(upload_id, body.get("main_file"))
        if session is None:
            return _fail(404 if issues and issues[0].code == "upload_not_found" else 400, issues)
        ready = session.report.ready_to_simulate
        out = {"ok": True, "ready_to_simulate": ready, "import_id": session.import_id if ready else None,
               "report": report_dict(session.report)}
        if not ready:
            m.discard_import(session.import_id)  # removes the staged copy and the uploaded folder
            out["upload_discarded"] = True
        return JSONResponse(out)

    @router.delete("/uploads/{upload_id}")
    def discard_upload(upload_id: str) -> JSONResponse:
        if not is_upload_id(upload_id):
            return _bad("upload_id_invalid", "That is not a valid upload id.", "upload_id")
        return JSONResponse({"ok": get_manager().uploads.discard(upload_id)})

    # ---- projects
    @router.get("/projects/{project_id}")
    def reopen(project_id: str) -> JSONResponse:
        res = get_manager().reopen(project_id)
        if not res.ok or res.project is None:
            return _fail(400 if res.issues[0].code == "project_id_invalid" else 404, res.issues)
        return JSONResponse({"ok": True, "project": project_dict(res.project),
                             "integrity_issues": [issue_dict(i) for i in res.integrity]})

    @router.delete("/projects/{project_id}")
    def remove(project_id: str, incidents: str | None = Query(default=None)) -> JSONResponse:
        res = get_manager().remove(project_id, incidents)
        if res.needs_choice:
            return JSONResponse({"ok": False, "needs_choice": True, "incident_count": res.incident_count,
                                 "default_choice": res.default_choice, "issues": []}, status_code=409)
        if not res.ok:
            code = res.issues[0].code if res.issues else ""
            return _fail(404 if code == "project_not_found" else 400, res.issues)
        return JSONResponse({"ok": True, "incident_count": res.incident_count, "kept_models": res.kept_models})

    @router.get("/projects/{project_id}/inspection")
    def inspection(project_id: str) -> JSONResponse:
        if not is_valid_id(project_id):
            return _bad("project_id_invalid", "That is not a valid project id.", "project_id")
        info = get_manager().inspect_project(project_id)
        if info is None:
            return _fail(404, [ImportIssue("inspection_unavailable", "The project's managed model could not be inspected.", "project_id", "")])
        return JSONResponse({"ok": True, **info})

    def _wheels(project_id: str, body: dict[str, Any], store: bool) -> JSONResponse:
        if not is_valid_id(project_id):
            return _bad("project_id_invalid", "That is not a valid project id.", "project_id")
        if body.get("confirmed") is not True:
            return _bad("confirmation_required",
                        "Confirm the left and right wheel joints before wheel actuators are added. "
                        "NAVTRACE's suggestions are not applied without your confirmation.", "confirmed")
        inputs = WheelInputs(**{k: body[k] for k in _WHEEL_KEYS if k in body})
        res = get_manager().wheel_setup(project_id, inputs, store, use_my_values_anyway=body.get("use_my_values_anyway") is True)
        payload = {
            "ok": res.ok, "stored": res.stored, "start_enabled": res.start_enabled,
            "profiles_offered": res.profiles_offered, "error": res.error,
            "issues": [issue_dict(i) for i in res.issues], "gate_reasons": res.gate_reasons,
            "supported_subset": res.supported_subset, "plausibility": res.plausibility,
            "needs_second_confirmation": res.needs_second_confirmation, "saved_profiles": res.saved_profiles,
            "added_actuators": (res.metadata or {}).get("derived_model", {}).get("injected_actuators", []),
        }
        return JSONResponse(payload, status_code=200 if res.ok else (409 if res.needs_second_confirmation else 422))

    @router.post("/projects/{project_id}/wheels/validate")
    def wheels_validate(project_id: str, body: dict[str, Any]) -> JSONResponse:
        return _wheels(project_id, body, store=False)

    @router.post("/projects/{project_id}/wheels/apply")
    def wheels_apply(project_id: str, body: dict[str, Any]) -> JSONResponse:
        return _wheels(project_id, body, store=True)

    return router
