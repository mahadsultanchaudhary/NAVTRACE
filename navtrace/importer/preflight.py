"""Import preflight orchestrator (Requirements 9.1, 9.2, 10.1 to 10.7).

Stages, in this order: allowlist, paths, XML safety, forbidden scan, limits, compile, inspect.
Every rejection is recorded as data (`ImportIssue`: code, reason, field, path). Nothing in an
imported file is executed. This is basic validation. It does not make a hostile file safe, and
the report says so.

How the stages map onto the building blocks:
- allowlist: `classify_main_file` for the main file, then `classify_asset` for each asset once
  it has been found (an asset can only be classified after path discovery finds it).
- paths, XML safety, plugin scan: one `discover` call, always given the import limits. Its issues
  are sorted into their stages by code.
- limits: `check_all` over every discovered file (count, total size, include depth, mesh count).
  The body, joint, geometry and actuator limits need the compile step, so they are checked with
  `check_model_counts` on the compiled counts. A model over those limits has been compiled
  before it is rejected; the file size and count limits bound how large it can be.
- compile: only a staged copy is compiled. The files found are copied into `staging_dir`
  (content only) and MuJoCo is given the copy. The original is only read, never modified.
- inspect: the Model_Inspector lists elements and makes suggestions that need confirmation.

Compile and inspect run only when every earlier stage passed (Requirement 9.1).
`ready_to_simulate` is true only when all seven stages passed.
"""

from __future__ import annotations

import os
import shutil
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from navtrace.importer.compile import CompileIssue, compile_model, internal_error
from navtrace.importer.filetypes import classify_asset, classify_main_file
from navtrace.importer.inspector import ModelSummary, inspect_model
from navtrace.importer.issues import ImportIssue
from navtrace.importer.limits import (
    DEFAULT_LIMITS,
    ImportLimits,
    LimitCheck,
    check_all,
    check_model_counts,
)
from navtrace.importer.xml_safety import DiscoveryResult, discover, safe_parse

TRUST_WARNING = (
    "Import models only from sources you trust. NAVTRACE performs basic validation only. "
    "Basic validation does not make a hostile file safe."
)

ALLOWLIST = "allowlist"
PATHS = "paths"
XML_SAFETY = "xml_safety"
FORBIDDEN_SCAN = "forbidden_scan"
LIMITS = "limits"
COMPILE = "compile"
INSPECT = "inspect"
STAGE_ORDER = (ALLOWLIST, PATHS, XML_SAFETY, FORBIDDEN_SCAN, LIMITS, COMPILE, INSPECT)

PASSED, FAILED, SKIPPED = "passed", "failed", "skipped"

_PATH_CODES = frozenset({
    "path_empty", "path_invalid", "path_absolute", "path_escapes", "symlink_escapes",
    "file_missing", "uri_rejected", "include_cycle", "file_unreadable",
})
_XML_CODES = frozenset({"dtd_forbidden", "entity_forbidden", "external_reference_forbidden", "xml_parse_error"})
_FORBIDDEN_DECLARATION_XML = frozenset({"dtd_forbidden", "entity_forbidden", "external_reference_forbidden"})
_FORBIDDEN_ASSET_CODES = frozenset({"script_rejected", "executable_rejected", "mjz_not_supported"})
_LIMIT_CODES = frozenset({"file_too_large", "include_too_deep", "limit_invalid", "limit_exceeded"})
_MODEL_COUNT_LIMITS = frozenset({"max_bodies", "max_joints", "max_geoms", "max_actuators"})
_URDF_IGNORED = ("transmission", "gazebo", "ros2_control")


@dataclass
class StageResult:
    name: str
    status: str = SKIPPED
    issues: list[ImportIssue] = field(default_factory=list)


@dataclass
class PreflightReport:
    """Preflight_Report (Requirements 10.2 to 10.6). Plain data; `to_dict` is JSON-ready."""

    main_file: str
    format: str | None = None
    parse_result: str = "not run"
    compile_result: str = "not run"
    model_name: str = ""
    counts: dict[str, int] | None = None
    accepted_meshes: int = 0
    missing_assets: list[str] = field(default_factory=list)
    unsupported_assets: list[tuple[str, str]] = field(default_factory=list)
    invalid_paths: list[str] = field(default_factory=list)
    forbidden_declarations: list[str] = field(default_factory=list)
    unsupported_features: list[str] = field(default_factory=list)
    limit_status: list[dict[str, Any]] = field(default_factory=list)
    stages: list[StageResult] = field(default_factory=lambda: [StageResult(n) for n in STAGE_ORDER])
    issues: list[ImportIssue] = field(default_factory=list)
    compile_issue: CompileIssue | None = None
    inspection: ModelSummary | None = None
    profiles_offered: list[str] = field(default_factory=list)
    staged_main_file: str | None = None
    staged_files: list[str] = field(default_factory=list)
    trust_warning: str = TRUST_WARNING

    @property
    def ready_to_simulate(self) -> bool:
        return len(self.stages) == len(STAGE_ORDER) and all(s.status == PASSED for s in self.stages)

    def stage(self, name: str) -> StageResult:
        return next(s for s in self.stages if s.name == name)

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["ready_to_simulate"] = self.ready_to_simulate
        return d


# --------------------------------------------------------------------------- helpers
def _fail(report: PreflightReport, stage: str, issues: list[ImportIssue]) -> None:
    st = report.stage(stage)
    st.status = FAILED
    st.issues.extend(issues)
    report.issues.extend(issues)


def _pass(report: PreflightReport, stage: str) -> None:
    st = report.stage(stage)
    if st.status != FAILED:
        st.status = PASSED


def _limit_row(c: LimitCheck) -> dict[str, Any]:
    return {"name": c.name, "limit": c.limit, "measured": c.measured, "ok": c.ok, "result": c.result, "reason": c.reason}


def _collapse_file_size_rows(checks: tuple[LimitCheck, ...]) -> list[dict[str, Any]]:
    """check_all gives one max_file_bytes row per file; the report shows the largest file."""
    rows: list[dict[str, Any]] = []
    size_checks = [c for c in checks if c.name == "max_file_bytes"]
    for c in checks:
        if c.name != "max_file_bytes":
            rows.append(_limit_row(c))
    if size_checks:
        worst = max(size_checks, key=lambda c: c.measured)
        row = _limit_row(worst)
        row["ok"] = all(c.ok for c in size_checks)
        row["result"] = "pass" if row["ok"] else "fail"
        rows.insert(0, row)
    return rows


def _dedupe(issues: list[ImportIssue]) -> list[ImportIssue]:
    seen: set[tuple[str, str, str]] = set()
    out: list[ImportIssue] = []
    for i in issues:
        key = (i.code, i.field, i.path)
        if key not in seen:
            seen.add(key)
            out.append(i)
    return out


def _staging_problem(staging: Path, project: Path) -> ImportIssue | None:
    s, p = staging.resolve(), project.resolve()
    if s == p or p in s.parents or s in p.parents:
        return ImportIssue(
            "staging_invalid",
            "The staging folder must be separate from the folder being imported.",
            "staging_dir", str(staging))
    if s.exists() and (not s.is_dir() or any(s.iterdir())):
        return ImportIssue(
            "staging_not_empty",
            "The staging folder already has content. NAVTRACE does not write into a folder that is not empty.",
            "staging_dir", str(staging))
    return None


def _stage_copy(project_root: str, staging: Path, rels: list[str]) -> list[str]:
    copied: list[str] = []
    for rel in rels:
        src = Path(project_root) / rel
        dst = staging / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(src, dst)  # content only; the source is opened read-only
        copied.append(rel)
    return copied


def _urdf_ignored(root: Any) -> list[str]:
    found = sorted({el.tag for el in root.iter() if el.tag in _URDF_IGNORED})
    return [f"URDF <{t}> elements are ignored by MuJoCo; wheel actuators are added through the wheel setup." for t in found]


# --------------------------------------------------------------------------- orchestrator
def run_preflight(
    main_file: Path | str,
    project_dir: Path | str,
    staging_dir: Path | str,
    limits: ImportLimits = DEFAULT_LIMITS,
) -> PreflightReport:
    """Run every stage and return the report. Never raises; never modifies imported files.

    `main_file` and everything it refers to must lie inside `project_dir`. `staging_dir` is a
    separate, empty or new folder that receives the copy MuJoCo compiles. It is created only
    when stages 1 to 5 pass.
    """
    main = Path(main_file)
    report = PreflightReport(main_file=main.name, model_name=main.stem)
    try:
        _run(report, main, Path(project_dir), Path(staging_dir), limits)
    except Exception as exc:  # internal error: readable summary, trace as secondary detail
        issue = internal_error(exc, main.name, "model")
        stage = next((s.name for s in report.stages if s.status == SKIPPED), COMPILE)
        _fail(report, stage, [issue.to_import_issue()])
        report.compile_issue = issue
    return report


def _run(report: PreflightReport, main: Path, project: Path, staging: Path, limits: ImportLimits) -> None:
    # 1. allowlist: main file
    cls = classify_main_file(main)
    if cls.issue is not None:
        _fail(report, ALLOWLIST, [cls.issue])
        return
    report.format = cls.kind
    _pass(report, ALLOWLIST)  # the main file passed; an asset problem found later still fails this stage

    # 2-4. paths, XML safety, plugin scan: one discover call, always with the limits
    found: DiscoveryResult = discover(main, project, limits=limits)
    path_issues: list[ImportIssue] = []
    xml_issues: list[ImportIssue] = []
    forbidden_issues: list[ImportIssue] = []
    limit_issues: list[ImportIssue] = []
    for i in found.issues:
        if i.code in _XML_CODES:
            xml_issues.append(i)
        elif i.code == "plugin_not_supported":
            forbidden_issues.append(i)
        elif i.code in _LIMIT_CODES:
            limit_issues.append(i)
        else:  # path codes, and any code not listed, are path problems
            path_issues.append(i)

    # 1 (assets) and 4: classify every asset that was found
    accepted_meshes = 0
    allow_issues: list[ImportIssue] = []
    root_real = os.path.realpath(project)
    for a in found.assets:
        c = classify_asset(Path(root_real) / a.path)
        if c.issue is None:
            accepted_meshes += 1 if a.kind == "mesh" else 0
        else:
            issue = ImportIssue(c.issue.code, c.issue.reason, c.issue.field, a.path, c.issue.detail)
            (forbidden_issues if issue.code in _FORBIDDEN_ASSET_CODES else allow_issues).append(issue)
    report.accepted_meshes = accepted_meshes

    # 5. limits over everything found
    limits_valid = not limits.problems()
    paths_found = [f.path for f in found.files] + [a.path for a in found.assets]
    sizes: list[int] = []
    for rel in paths_found:
        try:
            size = os.path.getsize(Path(root_real) / rel)
        except OSError:
            continue  # discover already reported an unreadable file
        sizes.append(size)
        if limits_valid and size > limits.max_file_bytes:
            limit_issues.append(ImportIssue(
                "file_too_large", f"The file '{rel}' is over the limit of {limits.max_file_bytes} bytes.",
                "file", rel, f"limit={limits.max_file_bytes}; measured={size}"))
    if not found.files:  # discovery rejected the main file; still measure it for the limit table
        try:
            sizes.append(os.path.getsize(main))
        except OSError:
            pass
    depth = max((f.depth for f in found.files), default=0)
    mesh_files = sum(1 for a in found.assets if a.kind == "mesh")
    lim = check_all(file_sizes=sizes, include_depth=depth, meshes=mesh_files, limits=limits)
    # model-count rows are checked after compile; per-file size issues above name the file
    report.limit_status = _collapse_file_size_rows(tuple(c for c in lim.checks if c.name not in _MODEL_COUNT_LIMITS))
    limit_issues.extend(
        i for i in lim.issues
        if i.code == "limit_invalid" or (i.field not in _MODEL_COUNT_LIMITS and i.field != "max_file_bytes")
    )

    # record the stage results. A stage passes only if discovery got far enough to run it.
    report.parse_result = "failed" if xml_issues else ("ok" if found.files else "not run")
    for stage, issues in (
        (ALLOWLIST, allow_issues), (PATHS, path_issues), (XML_SAFETY, xml_issues),
        (FORBIDDEN_SCAN, forbidden_issues), (LIMITS, _dedupe(limit_issues)),
    ):
        if issues:
            _fail(report, stage, issues)
        elif found.files:
            _pass(report, stage)
    if not found.files and not found.issues:
        _fail(report, PATHS, [ImportIssue("nothing_found", "No model file was found to check.", "main_file", str(main))])
    _fill_lists(report)
    if not found.files or any(report.stage(n).status == FAILED for n in STAGE_ORDER[:5]):
        return

    # main file facts (it parsed safely above)
    root, _ = safe_parse(main.read_bytes(), main.name)
    if root is not None:
        report.model_name = (root.get("model") if report.format == "MJCF" else root.get("name")) or main.stem
        if report.format == "URDF":
            report.unsupported_features.extend(_urdf_ignored(root))

    # 6. compile the staged copy only
    problem = _staging_problem(staging, project)
    if problem is not None:
        _fail(report, COMPILE, [problem])
        report.compile_result = "not run"
        return
    staged = _stage_copy(root_real, staging, paths_found)
    report.staged_files = staged
    staged_main = staging / found.files[0].path
    report.staged_main_file = str(staged_main)
    res = compile_model(staged_main)
    if not res.ok or res.model is None or res.counts is None:
        report.compile_result = "failed"
        assert res.issue is not None
        report.compile_issue = res.issue
        _fail(report, COMPILE, [res.issue.to_import_issue()])
        return
    report.compile_result = "ok"
    report.counts = res.counts.to_dict()
    _pass(report, COMPILE)

    # limits that need the compiled counts
    c = res.counts
    model_checks = check_model_counts(c.bodies, c.joints, c.geoms, c.actuators, limits)
    report.limit_status.extend(_limit_row(x) for x in model_checks)
    over = [
        ImportIssue("limit_exceeded", x.reason, x.name, "", f"limit={x.limit}; measured={x.measured}; result={x.result}")
        for x in model_checks if not x.ok
    ]
    if over:
        _fail(report, LIMITS, over)
        return

    # 7. inspect
    summary = inspect_model(res.model, report.format or "MJCF")
    report.inspection = summary
    report.profiles_offered = list(summary.profiles_offered)
    _pass(report, INSPECT)


def _fill_lists(report: PreflightReport) -> None:
    """Fill the report's named lists (Requirement 10.3) from the stage issues."""
    for i in report.stage(ALLOWLIST).issues:
        if i.field == "asset":
            report.unsupported_assets.append((i.path, i.reason))
    for i in report.stage(PATHS).issues:
        (report.missing_assets if i.code == "file_missing" else report.invalid_paths).append(i.path)
    for i in report.stage(XML_SAFETY).issues:
        if i.code in _FORBIDDEN_DECLARATION_XML:
            report.forbidden_declarations.append(f"{i.path}: {i.reason}")
    for i in report.stage(FORBIDDEN_SCAN).issues:
        report.forbidden_declarations.append(f"{i.path}: {i.reason}")
