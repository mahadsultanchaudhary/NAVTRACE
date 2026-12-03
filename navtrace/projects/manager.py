"""Project_Manager and managed storage (Requirements 6.1 to 6.6, 28.9 to 28.12).

Layout under the injected data root (never the real data directory unless the caller passes it):

    projects/<project_id>/project.json     the Project record
    projects/<project_id>/model/           managed copy of the main model file and accepted assets
    projects/<project_id>/derived/         derived MJCF and its meshes (URDF with added wheel actuators)
    staging/<import_id>/                   the copy MuJoCo compiled during preflight (removed after use)

Rules kept here:
- Original files are only read (by the preflight). They are never written, moved or locked.
- The managed copy is made from the preflight's staged copy, which is the exact content MuJoCo
  compiled. It is hashed and recompiled again after copying.
- Runs, replays and reports use `managed_model_path`, never the original path. The original path
  is stored for display only.
- Browser input is limited to one local file path (`resolve_import_selection`) and to ids issued
  by this module. An id that is not a 32-character hex token is rejected before it touches a path.
- Removal never touches originals. It asks about Incidents (default "keep", OQ-20 pending). Keeping
  Incidents keeps `model/` and `derived/` so they stay replayable.

Results are data (`ImportIssue`), not exceptions. This is basic validation. It does not make a
hostile file safe.
"""

from __future__ import annotations

import json
import os
import re
import shutil
import uuid
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from navtrace.core.hashing import sha256_file
from navtrace.examples.registry import EXAMPLES_DIR, get_example, list_examples, load_example_config
from navtrace.importer.compile import compile_model
from navtrace.importer.inspector import inspect_model
from navtrace.importer.issues import ImportIssue
from navtrace.importer.limits import DEFAULT_LIMITS, ImportLimits
from navtrace.importer.plausibility import DEFAULT_TOLERANCE, check_plausibility, tolerance_problem
from navtrace.importer.preflight import PreflightReport, run_preflight
from navtrace.importer.uploads import UPLOAD_TTL_S, UploadStore
from navtrace.importer.urdf_actuators import (
    DERIVED_FILE_NAME,
    PROFILE_PASSIVE,
    SUPPORTED_SUBSET,
    WheelInputs,
    build_actuated_model,
    write_derived,
)
from navtrace.storage.paths import DataPaths

SCHEMA_VERSION = 2
PROJECT_FILE = "project.json"
RETAINED_FILE = "retained.json"
MODEL_DIR = "model"
DERIVED_DIR = "derived"
STAGING_DIR = "staging"
DETECTORS = ("detector_a", "detector_b", "detector_c")
INCIDENTS_KEEP, INCIDENTS_DELETE = "keep", "delete"
DEFAULT_INCIDENT_CHOICE = INCIDENTS_KEEP  # OQ-20, pending approval
_ID = re.compile(r"^[0-9a-f]{32}$")
_REQUIRED_KEYS = ("schema_version", "project_id", "name", "source", "model_identity", "derived_model",
                  "control_profile", "import_status", "supported_features", "incident_ids")


def _issue(code: str, reason: str, fld: str = "", path: str = "", detail: str | None = None) -> ImportIssue:
    return ImportIssue(code, reason, fld, path, detail)


def is_valid_id(value: object) -> bool:
    return isinstance(value, str) and _ID.match(value) is not None


def _now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


# --------------------------------------------------------------------------- import selection
@dataclass(frozen=True)
class ImportSelection:
    main_file: Path  # resolved, inside source_dir
    source_dir: Path  # resolved folder the developer chose to import from


def resolve_import_selection(
    main_file: object, source_dir: object = None, data_root: Path | None = None
) -> tuple[ImportSelection | None, ImportIssue | None]:
    """Check the one path the browser sends. Returns (selection, None) or (None, issue).

    The main file must be an absolute path to a regular file. The folder the developer chose is
    `source_dir` when given, otherwise the file's own folder. The file, after symlinks are
    resolved, must lie inside that folder. The folder must not be the filesystem root or contain
    or lie inside NAVTRACE managed storage.
    """
    if not isinstance(main_file, str) or not main_file.strip() or "\x00" in main_file:
        return None, _issue("selection_invalid", "Enter the full path of the model file (.xml or .urdf).", "main_file")
    if source_dir is not None and (not isinstance(source_dir, str) or not source_dir.strip() or "\x00" in source_dir):
        return None, _issue("selection_invalid", "The import folder must be a full folder path, or left empty.", "source_dir")
    given = Path(main_file)
    if not given.is_absolute():
        return None, _issue("selection_not_absolute", "Enter the full path, starting with '/'.", "main_file", main_file)
    chosen_dir = Path(source_dir) if isinstance(source_dir, str) else given.parent
    if not chosen_dir.is_absolute():
        return None, _issue("selection_not_absolute", "Enter the full path of the import folder, starting with '/'.", "source_dir", str(chosen_dir))
    try:
        main_real = Path(os.path.realpath(given))
        dir_real = Path(os.path.realpath(chosen_dir))
    except (OSError, ValueError):
        return None, _issue("selection_unreadable", "The path could not be resolved.", "main_file", main_file)
    if not main_real.is_file():
        return None, _issue("selection_not_file", "The model file was not found or is not a regular file.", "main_file", main_file)
    if not dir_real.is_dir():
        return None, _issue("selection_not_folder", "The import folder was not found.", "source_dir", str(chosen_dir))
    if dir_real == Path(dir_real.anchor):
        return None, _issue("selection_folder_too_broad", "Choose the folder that holds the model, not the filesystem root.", "source_dir", str(chosen_dir))
    if dir_real != main_real.parent and dir_real not in main_real.parents:
        return None, _issue(
            "selection_outside_folder",
            "The model file is not inside the import folder you chose (after following links). "
            "NAVTRACE only reads files inside that folder.",
            "main_file", main_file)
    if data_root is not None:
        root_real = Path(os.path.realpath(data_root))
        if dir_real == root_real or root_real in dir_real.parents or dir_real in root_real.parents:
            return None, _issue(
                "selection_in_managed_storage",
                "That folder overlaps NAVTRACE's own storage. Choose the folder that holds your model.",
                "source_dir", str(chosen_dir))
    return ImportSelection(main_real, dir_real), None


# --------------------------------------------------------------------------- records
@dataclass
class Project:
    project_id: str
    name: str
    source: dict[str, Any]
    model_identity: dict[str, Any]
    derived_model: dict[str, Any]
    control_profile: dict[str, Any]
    import_status: str
    supported_features: dict[str, Any]
    incident_ids: list[str] = field(default_factory=list)
    created_at: str = ""
    mujoco_version: str | None = None
    schema_version: int = SCHEMA_VERSION

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema_version": self.schema_version, "project_id": self.project_id, "name": self.name,
            "created_at": self.created_at, "source": self.source, "model_identity": self.model_identity,
            "derived_model": self.derived_model, "control_profile": self.control_profile,
            "import_status": self.import_status, "supported_features": self.supported_features,
            "mujoco_version": self.mujoco_version, "incident_ids": list(self.incident_ids),
        }

    @classmethod
    def from_dict(cls, d: Any) -> Project:
        if not isinstance(d, dict):
            raise ValueError("project.json must hold a JSON object")
        missing = [k for k in _REQUIRED_KEYS if k not in d]
        if missing:
            raise ValueError("project.json is missing: " + ", ".join(missing))
        if d["schema_version"] != SCHEMA_VERSION:
            raise ValueError(f"unsupported schema_version {d['schema_version']!r}")
        if not is_valid_id(d["project_id"]):
            raise ValueError("project_id is not valid")
        if not isinstance(d["incident_ids"], list) or not all(isinstance(i, str) for i in d["incident_ids"]):
            raise ValueError("incident_ids must be a list of text ids")
        for k in ("source", "model_identity", "derived_model", "control_profile", "supported_features"):
            if not isinstance(d[k], dict):
                raise ValueError(f"{k} must be an object")
        return cls(
            d["project_id"], str(d["name"]), d["source"], d["model_identity"], d["derived_model"],
            d["control_profile"], str(d["import_status"]), d["supported_features"], list(d["incident_ids"]),
            str(d.get("created_at", "")), d.get("mujoco_version"), d["schema_version"])


@dataclass(frozen=True)
class ProjectSummary:
    """What the Projects screen shows (Requirement 6.4)."""

    project_id: str
    name: str
    model_name: str
    model_hash: str
    import_status: str
    control_profiles: tuple[str, ...]
    detectors: tuple[str, ...]
    source_kind: str
    incident_count: int
    readable: bool = True
    problem: str | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "project_id": self.project_id, "name": self.name, "model_name": self.model_name,
            "model_hash": self.model_hash, "import_status": self.import_status,
            "control_profiles": list(self.control_profiles), "detectors": list(self.detectors),
            "source_kind": self.source_kind, "incident_count": self.incident_count,
            "readable": self.readable, "problem": self.problem,
        }


@dataclass
class CreateResult:
    ok: bool
    project: Project | None = None
    issues: list[ImportIssue] = field(default_factory=list)


@dataclass
class OpenResult:
    ok: bool
    project: Project | None = None
    issues: list[ImportIssue] = field(default_factory=list)  # unreadable record
    integrity: list[ImportIssue] = field(default_factory=list)  # managed file missing or changed


@dataclass
class RemoveResult:
    ok: bool
    needs_choice: bool = False
    incident_count: int = 0
    default_choice: str = DEFAULT_INCIDENT_CHOICE
    kept_models: bool = False
    issues: list[ImportIssue] = field(default_factory=list)


@dataclass
class ImportSession:
    import_id: str
    report: PreflightReport
    staging_dir: Path
    original_path: str  # display only
    created_at: str = field(default_factory=_now)
    upload_id: str | None = None  # set when the files came from a browser upload; that folder is removed with the session


@dataclass
class WheelResult:
    ok: bool
    stored: bool = False
    start_enabled: bool = False
    profiles_offered: list[str] = field(default_factory=lambda: [PROFILE_PASSIVE])
    error: str | None = None
    issues: list[ImportIssue] = field(default_factory=list)
    metadata: dict[str, Any] | None = None
    gate_reasons: list[str] = field(default_factory=list)
    supported_subset: str = SUPPORTED_SUBSET
    plausibility: dict[str, Any] | None = None  # measured values, warnings and notes (never "verified")
    needs_second_confirmation: bool = False  # warnings exist and "use my values anyway" was not given
    saved_profiles: list[str] = field(default_factory=list)  # what the saved project offers now


# --------------------------------------------------------------------------- manager
class ProjectManager:
    """All state lives under `paths.data_root`. Nothing is created until it is needed."""

    def __init__(self, paths: DataPaths, limits: ImportLimits = DEFAULT_LIMITS, examples_dir: Path = EXAMPLES_DIR,
                 plausibility_tolerance: float = DEFAULT_TOLERANCE, upload_ttl_s: float = UPLOAD_TTL_S, upload_clock=None):
        problem = tolerance_problem(plausibility_tolerance)
        if problem:
            raise ValueError(problem)
        self.plausibility_tolerance = plausibility_tolerance  # pending approval, configurable
        self.paths = paths
        clock_args = {} if upload_clock is None else {"clock": upload_clock}
        self.uploads = UploadStore(paths.data_root / "uploads", limits, upload_ttl_s, **clock_args)
        self.limits = limits
        self.examples_dir = examples_dir
        self._sessions: dict[str, ImportSession] = {}

    # ---- paths
    def project_dir(self, project_id: str) -> Path:
        if not is_valid_id(project_id):
            raise ValueError("invalid project id")
        return self.paths.projects_dir / project_id

    def managed_main_path(self, project: Project) -> Path | None:
        rel = project.source.get("main_model_file")
        return None if not rel else self.project_dir(project.project_id) / rel

    def managed_model_path(self, project: Project) -> Path | None:
        """The file Runs, replays and reports compile: derived MJCF when present, else the managed copy."""
        dm = project.derived_model
        if dm.get("present") and dm.get("file"):
            return self.project_dir(project.project_id) / DERIVED_DIR / dm["file"]
        return self.managed_main_path(project)

    # ---- examples
    def create_from_example(self, example_id: str) -> CreateResult:
        info = get_example(example_id)
        if info is None:
            return CreateResult(False, issues=[_issue("unknown_example", f"'{example_id}' is not a built-in example.", "example_id")])
        cfg = load_example_config(example_id, self.examples_dir)
        if not cfg.ok or cfg.config is None:
            return CreateResult(False, issues=[_issue(i.code, i.reason, "example", i.path or "", i.detail) for i in cfg.issues])
        config = cfg.config
        model_path = self.examples_dir / info.model_file
        try:
            asset_hashes = {f: sha256_file(self.examples_dir / f) for f in config.get("shared_model_files", [])}
            model_hash = sha256_file(model_path)
        except OSError as exc:
            return CreateResult(False, issues=[_issue("example_unreadable", "A built-in example file could not be read.", "example", info.model_file, str(exc))])
        kind = str(config.get("control_profile", {}).get("kind", PROFILE_PASSIVE))
        project = Project(
            project_id=uuid.uuid4().hex, name=info.title,
            source={"kind": "builtin", "example_id": example_id, "main_model_file": None, "format": "MJCF"},
            model_identity={"model_name": example_id, "model_hash": model_hash, "asset_hashes": asset_hashes},
            derived_model=_empty_derived(),
            control_profile={"kind": kind, "config": {}},
            import_status="not_imported",
            supported_features={"control_profiles": [kind, PROFILE_PASSIVE] if kind != PROFILE_PASSIVE else [PROFILE_PASSIVE],
                                "detectors": list(DETECTORS)},
            created_at=_now(), mujoco_version=_mujoco_version())
        self._write_project(project)
        return CreateResult(True, project)

    # ---- import
    def begin_import(self, main_file: object, source_dir: object = None) -> tuple[ImportSession | None, list[ImportIssue]]:
        """Check the selection, run the preflight into a new staging folder, keep the session."""
        sel, issue = resolve_import_selection(main_file, source_dir, self.paths.data_root)
        if issue is not None or sel is None:
            return None, [issue] if issue else []
        import_id = uuid.uuid4().hex
        staging = self.paths.data_root / STAGING_DIR / import_id
        report = run_preflight(sel.main_file, sel.source_dir, staging, self.limits)
        session = ImportSession(import_id, report, staging, str(sel.main_file))
        self._sessions[import_id] = session
        return session, []

    def begin_import_from_upload(self, upload_id: object, main_file: object) -> tuple[ImportSession | None, list[ImportIssue]]:
        """Run the preflight on a browser upload. The upload folder is the only thing read.

        The folder is checked for links and special files first; if anything is wrong, or the main file
        is not one of the accepted uploads, nothing is read and the upload is discarded.
        """
        upload = self.uploads.get(upload_id)
        if upload is None:
            return None, [_issue("upload_not_found", "That upload is no longer available (it expires after an hour). Choose the folder again.", "upload_id")]
        bad = self.uploads.verify_tree(upload)
        if bad:
            self.uploads.discard(upload.upload_id)
            return None, bad
        main, issue = self.uploads.resolve_main(upload, main_file)
        if issue is not None or main is None:
            return None, [issue] if issue else []
        import_id = uuid.uuid4().hex
        staging = self.paths.data_root / STAGING_DIR / import_id
        report = run_preflight(main, upload.root, staging, self.limits)
        session = ImportSession(import_id, report, staging, f"browser upload: {main.relative_to(upload.root).as_posix()} (file contents only)",
                                upload_id=upload.upload_id)
        self._sessions[import_id] = session
        return session, []

    def get_session(self, import_id: str) -> ImportSession | None:
        return self._sessions.get(import_id) if is_valid_id(import_id) else None

    def discard_import(self, import_id: str) -> bool:
        session = self.get_session(import_id)
        if session is None:
            return False
        self._sessions.pop(import_id, None)
        _rmtree_inside(session.staging_dir, self.paths.data_root / STAGING_DIR)
        if session.upload_id:
            self.uploads.discard(session.upload_id)
        return True

    def create_from_session(self, import_id: str, name: str | None = None) -> CreateResult:
        session = self.get_session(import_id)
        if session is None:
            return CreateResult(False, issues=[_issue("import_not_found", "That import is no longer available. Run the preflight again.", "import_id")])
        result = self.create_from_import(session.report, session.staging_dir, name, session.original_path)
        if result.ok:
            self.discard_import(import_id)
        return result

    def create_from_import(
        self, report: PreflightReport, staging_dir: Path, name: str | None = None, original_path: str | None = None
    ) -> CreateResult:
        """Create a Project from a ready preflight report. Copies from the staged (compiled) copy."""
        if not report.ready_to_simulate:
            return CreateResult(False, issues=[_issue(
                "not_ready", "The preflight report is not ready to simulate, so no project was created.", "ready_to_simulate")])
        staging = Path(staging_dir)
        staging_real = Path(os.path.realpath(staging))
        if not report.staged_main_file or not report.staged_files:
            return CreateResult(False, issues=[_issue("staged_missing", "The staged copy of the model is missing. Run the preflight again.", "staging")])
        main_abs = Path(os.path.realpath(report.staged_main_file))
        if staging_real not in main_abs.parents:
            return CreateResult(False, issues=[_issue("staged_invalid", "The staged model is not inside its staging folder.", "staging", report.staged_main_file)])
        main_rel = main_abs.relative_to(staging_real).as_posix()
        pid = uuid.uuid4().hex
        pdir = self.project_dir(pid)
        mdir = pdir / MODEL_DIR
        try:
            hashes: dict[str, str] = {}
            for rel in report.staged_files:
                src = (staging_real / rel)
                src_real = Path(os.path.realpath(src))
                if staging_real not in src_real.parents or not src_real.is_file():
                    raise _CopyError(_issue("staged_invalid", f"The staged file '{rel}' is missing or outside the staging folder.", "staging", rel))
                dst = mdir / rel
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(src_real, dst)
                hashes[Path(rel).as_posix()] = sha256_file(dst)
                if hashes[Path(rel).as_posix()] != sha256_file(src_real):
                    raise _CopyError(_issue("copy_mismatch", f"The copy of '{rel}' does not match the staged file.", "model", rel))
            managed_main = mdir / main_rel
            check = compile_model(managed_main)
            if not check.ok:
                reason = check.issue.reason if check.issue else "The managed copy does not compile."
                raise _CopyError(_issue("managed_compile_failed", reason, "compile", main_rel))
        except _CopyError as exc:
            _rmtree_inside(pdir, self.paths.projects_dir)
            return CreateResult(False, issues=[exc.issue])
        except OSError as exc:
            _rmtree_inside(pdir, self.paths.projects_dir)
            return CreateResult(False, issues=[_issue("copy_failed", "The model could not be copied into NAVTRACE storage.", "model", str(pdir), str(exc))])
        model_hash = hashes.pop(main_rel)
        profiles = list(report.profiles_offered) or [PROFILE_PASSIVE]
        project = Project(
            project_id=pid, name=(name or report.model_name or Path(main_rel).stem).strip()[:120] or "Imported model",
            source={"kind": "import", "example_id": None, "main_model_file": f"{MODEL_DIR}/{main_rel}",
                    "format": report.format, "original_path": original_path},  # display only
            model_identity={"model_name": report.model_name, "model_hash": model_hash, "asset_hashes": dict(sorted(hashes.items()))},
            derived_model=_empty_derived(), control_profile={"kind": PROFILE_PASSIVE, "config": {}},
            import_status="ready",
            supported_features={"control_profiles": profiles, "detectors": list(DETECTORS)},
            created_at=_now(), mujoco_version=_mujoco_version())
        try:
            self._write_project(project)
        except OSError as exc:
            _rmtree_inside(pdir, self.paths.projects_dir)
            return CreateResult(False, issues=[_issue("write_failed", "The project record could not be written.", "project", str(pdir), str(exc))])
        return CreateResult(True, project)

    # ---- list, reopen
    def list(self) -> list[ProjectSummary]:
        root = self.paths.projects_dir
        out: list[tuple[str, ProjectSummary]] = []
        if root.is_dir():
            for d in sorted(root.iterdir()):
                if not d.is_dir() or not is_valid_id(d.name) or not (d / PROJECT_FILE).exists():
                    continue  # retained model folders (no project.json) are not projects
                try:
                    p = self._read_project(d.name)
                except (OSError, ValueError) as exc:
                    out.append(("", ProjectSummary(d.name, f"Unreadable project {d.name[:8]}", "", "", "unreadable", (), (), "", 0, False, str(exc))))
                    continue
                out.append((p.created_at, _summary(p)))
        return [s for _, s in sorted(out, key=lambda t: t[0], reverse=True)]

    def reopen(self, project_id: str) -> OpenResult:
        if not is_valid_id(project_id):
            return OpenResult(False, issues=[_issue("project_id_invalid", "That is not a valid project id.", "project_id")])
        try:
            project = self._read_project(project_id)
        except FileNotFoundError:
            return OpenResult(False, issues=[_issue("project_not_found", "That project does not exist.", "project_id", project_id)])
        except (OSError, ValueError) as exc:
            return OpenResult(False, issues=[_issue("project_unreadable", "The project record could not be read.", "project_id", project_id, str(exc))])
        return OpenResult(True, project, integrity=self.check_integrity(project))

    def check_integrity(self, project: Project) -> list[ImportIssue]:
        """Compare each managed file with the hash recorded when it was copied."""
        problems: list[ImportIssue] = []
        if project.source.get("kind") != "import":
            return problems
        pdir = self.project_dir(project.project_id)
        main = project.source.get("main_model_file") or ""
        entries = {main: project.model_identity.get("model_hash")}
        for rel, h in (project.model_identity.get("asset_hashes") or {}).items():
            entries[(Path(MODEL_DIR) / rel).as_posix()] = h
        dm = project.derived_model
        if dm.get("present") and dm.get("file"):
            entries[f"{DERIVED_DIR}/{dm['file']}"] = dm.get("sha256")
        for rel, expected in entries.items():
            path = pdir / rel
            if not _inside(path, pdir):
                problems.append(_issue("managed_path_invalid", f"'{rel}' is outside the project folder.", "model", rel))
            elif not path.is_file():
                problems.append(_issue("managed_file_missing", f"The managed file '{rel}' is missing.", "model", rel))
            elif expected and sha256_file(path) != expected:
                problems.append(_issue("managed_file_changed", f"The managed file '{rel}' changed since it was imported.", "model", rel))
        return problems

    # ---- remove
    def remove(self, project_id: str, incidents: str | None = None) -> RemoveResult:
        """Remove the Project record. Originals are never touched.

        A Project with saved Incidents needs the `incidents` choice ("keep" or "delete"); without it
        the result has `needs_choice` and nothing is removed. "keep" removes project.json and keeps
        the managed model copies so the Incidents stay replayable. "delete" removes everything,
        including the Incidents' folders.
        """
        if not is_valid_id(project_id):
            return RemoveResult(False, issues=[_issue("project_id_invalid", "That is not a valid project id.", "project_id")])
        try:
            project = self._read_project(project_id)
        except FileNotFoundError:
            return RemoveResult(False, issues=[_issue("project_not_found", "That project does not exist.", "project_id", project_id)])
        except (OSError, ValueError) as exc:
            return RemoveResult(False, issues=[_issue("project_unreadable", "The project record could not be read, so it was not removed.", "project_id", project_id, str(exc))])
        count = len(project.incident_ids)
        if incidents not in (None, INCIDENTS_KEEP, INCIDENTS_DELETE):
            return RemoveResult(False, incident_count=count, issues=[_issue("choice_invalid", "Choose 'keep' or 'delete' for the Incidents.", "incidents")])
        pdir = self.project_dir(project_id)
        if count == 0:
            _rmtree_inside(pdir, self.paths.projects_dir)
            return RemoveResult(True)
        if incidents is None:
            return RemoveResult(False, needs_choice=True, incident_count=count)
        if incidents == INCIDENTS_KEEP:
            (pdir / RETAINED_FILE).write_text(json.dumps({
                "project_id": project_id, "name": project.name, "incident_ids": project.incident_ids,
                "model_hash": project.model_identity.get("model_hash"),
                "main_model_file": project.source.get("main_model_file"),
                "derived_model": project.derived_model.get("file"), "removed_at": _now(),
            }, indent=2), encoding="utf-8")
            (pdir / PROJECT_FILE).unlink()
            return RemoveResult(True, incident_count=count, kept_models=True)
        for iid in project.incident_ids:  # delete: Incident folders go too (only plain ids, inside incidents_dir)
            if re.fullmatch(r"[A-Za-z0-9_-]{1,64}", iid):
                _rmtree_inside(self.paths.incidents_dir / iid, self.paths.incidents_dir)
        _rmtree_inside(pdir, self.paths.projects_dir)
        return RemoveResult(True, incident_count=count)

    # ---- URDF wheel setup
    def inspect_project(self, project_id: str) -> dict[str, Any] | None:
        """Compile the managed copy and list elements and wheel suggestions (suggestions only)."""
        opened = self.reopen(project_id)
        if not opened.ok or opened.project is None:
            return None
        main = self.managed_main_path(opened.project)
        if main is None or not main.is_file():
            return None
        res = compile_model(main)
        if not res.ok or res.model is None:
            return {"compile_ok": False, "issue": res.issue.to_dict() if res.issue else None}
        summary = inspect_model(res.model, opened.project.source.get("format") or "MJCF")
        return {"compile_ok": True, "summary": summary.to_dict(), "format": opened.project.source.get("format"),
                "supported_subset": SUPPORTED_SUBSET}

    def wheel_setup(self, project_id: str, inputs: WheelInputs, store: bool, use_my_values_anyway: bool = False) -> WheelResult:
        """Run the wheel setup and report what the saved project offers, separately from the outcome."""
        result = self._wheel_setup(project_id, inputs, store, use_my_values_anyway)
        again = self.reopen(project_id)
        if again.ok and again.project is not None:
            result.saved_profiles = list(again.project.supported_features.get("control_profiles", []))
        return result

    def _wheel_setup(self, project_id: str, inputs: WheelInputs, store: bool, use_my_values_anyway: bool) -> WheelResult:
        """Validate the confirmed wheel inputs on the managed copy; with store=True keep a valid result.

        URDF: wheel actuators are added to an in-memory copy and the derived MJCF goes to `derived/`.
        MJCF: NAVTRACE never adds actuators. The model's own velocity actuators on the confirmed
        joints must pass the same compatibility gate, the control limits come from those actuators,
        and only the confirmation is recorded (no derived model). The managed copy is never modified.
        Until this succeeds the Project does not offer the Differential_Drive_Profile.
        """
        opened = self.reopen(project_id)
        if not opened.ok or opened.project is None:
            return WheelResult(False, error="That project could not be opened.", issues=opened.issues)
        project = opened.project
        fmt = project.source.get("format")
        if project.source.get("kind") != "import" or fmt not in ("URDF", "MJCF"):
            return WheelResult(False, error="Wheel setup applies to imported models only. Built-in examples already have their drive set up.",
                               issues=[_issue("wheel_setup_not_applicable", "Wheel setup applies to imported models only.", "format")])
        if opened.integrity:
            return WheelResult(False, error="A managed model file is missing or changed.", issues=opened.integrity)
        main = self.managed_main_path(project)
        assert main is not None
        native_actuators: list[str] = []
        if fmt == "MJCF":
            problems, native_actuators = _fill_native_limits(main, inputs)
            if problems:
                return WheelResult(False, error=problems[0].reason, issues=problems)
        built = build_actuated_model(main, inputs, main.parent)
        result = WheelResult(
            ok=built.ok, start_enabled=built.start_enabled and built.ok, profiles_offered=list(built.profiles_offered),
            error=built.error, issues=list(built.issues), metadata=built.metadata,
            gate_reasons=built.gate.messages if built.gate else [])
        if built.ok and fmt == "MJCF" and (built.actuators_added or not built.native_actuators_used):
            return WheelResult(False, error="NAVTRACE does not add actuators to MJCF models.",
                               issues=[_issue("mjcf_injection_refused", "NAVTRACE does not add actuators to MJCF models.", "format")])
        if built.ok:
            check = check_plausibility(built.model, inputs.left_joint, inputs.right_joint, inputs.base_body,
                                       float(inputs.wheel_radius_m), float(inputs.wheel_separation_m), self.plausibility_tolerance)
            result.plausibility = {**check.to_dict(), "accepted_anyway": check.has_warnings and use_my_values_anyway}
            if check.has_warnings and not use_my_values_anyway:
                result.ok, result.start_enabled, result.needs_second_confirmation = False, False, True
                result.profiles_offered = [PROFILE_PASSIVE]
                result.error = ("Some of your values differ from what NAVTRACE measured on the model. Check them, or choose "
                                "'Use my values anyway'. Nothing was saved.")
                return result
        if not built.ok or not store:
            return result
        assert built.metadata is not None
        pdir = self.project_dir(project_id)
        dm = dict(built.metadata["derived_model"])
        dm["plausibility"] = result.plausibility
        if fmt == "URDF":
            new_dir = pdir / f"{DERIVED_DIR}.new"
            _rmtree_inside(new_dir, pdir)
            written = write_derived(built, new_dir)
            if not written.ok:
                _rmtree_inside(new_dir, pdir)
                return WheelResult(False, error="The derived model could not be stored.", issues=written.issues)
            _rmtree_inside(pdir / DERIVED_DIR, pdir)
            os.replace(new_dir, pdir / DERIVED_DIR)
            dm = dict(built.metadata["derived_model"])
            dm["plausibility"] = result.plausibility
        else:
            dm["native_actuators"] = native_actuators
            dm["limits_source"] = "mjcf_actuators"
        project.derived_model = dm
        project.control_profile = {"kind": PROFILE_PASSIVE, "config": {}}
        have = list(project.supported_features.get("control_profiles", []))
        offered = list(built.profiles_offered)
        if built.model is not None and int(built.model.nu) > 0:
            offered.append("actuator_test")  # the model now has actuators (added for a URDF, native for an MJCF)
        project.supported_features = {**project.supported_features,
                                      "control_profiles": have + [p for p in offered if p not in have]}
        self._write_project(project)
        result.stored = True
        return result

    # ---- storage
    def _write_project(self, project: Project) -> None:
        d = self.project_dir(project.project_id)
        d.mkdir(parents=True, exist_ok=True)
        tmp = d / (PROJECT_FILE + ".tmp")
        tmp.write_text(json.dumps(project.to_dict(), indent=2), encoding="utf-8")
        os.replace(tmp, d / PROJECT_FILE)

    def _read_project(self, project_id: str) -> Project:
        text = (self.project_dir(project_id) / PROJECT_FILE).read_text(encoding="utf-8")
        try:
            data = json.loads(text)
        except ValueError as exc:
            raise ValueError(f"project.json is not valid JSON: {exc}") from exc
        return Project.from_dict(data)

    def examples(self) -> list[dict[str, str]]:
        return [{"example_id": e.example_id, "title": e.title} for e in list_examples()]


# --------------------------------------------------------------------------- helpers
class _CopyError(Exception):
    def __init__(self, issue: ImportIssue):
        super().__init__(issue.reason)
        self.issue = issue


def _fill_native_limits(main: Path, inp: WheelInputs) -> tuple[list[ImportIssue], list[str]]:
    """MJCF: take the control limits from the model's own actuators on the confirmed joints.

    Fills inp.ctrl_min and inp.ctrl_max (anything the browser sent for them is ignored) and returns
    the names of those actuators. A joint with no actuator leaves a placeholder range so the
    compatibility gate can name what is missing. A native actuator without a control range is a problem.
    """
    import mujoco

    res = compile_model(main)
    if not res.ok or res.model is None:
        return ([res.issue.to_import_issue()] if res.issue else [_issue("compile_failed", "The managed model does not compile.", "compile")]), []
    model = res.model
    lows: list[float] = []
    highs: list[float] = []
    names: list[str] = []
    for fld in ("left_joint", "right_joint"):
        joint = getattr(inp, fld)
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint) if isinstance(joint, str) else -1
        if jid < 0:
            continue
        for a in range(int(model.nu)):
            if int(model.actuator_trntype[a]) != int(mujoco.mjtTrn.mjTRN_JOINT) or int(model.actuator_trnid[a][0]) != jid:
                continue
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, a) or f"<unnamed actuator {a}>"
            if not int(model.actuator_ctrllimited[a]):
                return [_issue("native_ctrlrange_missing",
                               f"The actuator '{name}' on '{joint}' has no ctrlrange. Differential drive needs control "
                               "limits: add ctrlrange to the actuator in the MJCF file.", fld)], []
            lows.append(float(model.actuator_ctrlrange[a][0]))
            highs.append(float(model.actuator_ctrlrange[a][1]))
            names.append(name)
    inp.ctrl_min, inp.ctrl_max = (min(lows), max(highs)) if lows else (-1.0, 1.0)
    inp.kv, inp.force_limit = 0.2, None  # unused: MJCF actuators are never created or changed
    return [], names


def _empty_derived() -> dict[str, Any]:
    return {"present": False, "file": None, "injected_actuators": [], "confirmed_left_joint": None,
            "confirmed_right_joint": None, "wheel_radius_m": None, "wheel_separation_m": None, "actuator_limits": None}


def _mujoco_version() -> str | None:
    try:
        import mujoco
        return str(mujoco.__version__)
    except Exception:  # noqa: BLE001 - version is informational
        return None


def _summary(p: Project) -> ProjectSummary:
    return ProjectSummary(
        p.project_id, p.name, str(p.model_identity.get("model_name", "")), str(p.model_identity.get("model_hash", "")),
        p.import_status, tuple(p.supported_features.get("control_profiles", [])),
        tuple(p.supported_features.get("detectors", [])), str(p.source.get("kind", "")), len(p.incident_ids))


def _inside(path: Path, root: Path) -> bool:
    r = Path(os.path.realpath(root))
    p = Path(os.path.realpath(path))
    return r == p or r in p.parents


def _rmtree_inside(target: Path, root: Path) -> None:
    """Remove `target` only when it lies strictly inside `root`. A symlink is unlinked, never followed."""
    if not (target.exists() or target.is_symlink()):
        return
    r = Path(os.path.realpath(root))
    t = Path(os.path.realpath(target.parent)) / target.name
    if r not in t.parents:
        return
    if target.is_symlink() or target.is_file():
        target.unlink()
    else:
        shutil.rmtree(target)
