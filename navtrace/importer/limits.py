"""Import limits (OQ-13) and pure number checks against them.

The default values are OQ-13 proposals. They are configurable and PENDING user approval.
"MB" here means MiB (1024 * 1024 bytes). A measured value equal to the limit passes;
limit + 1 fails.

Checks take plain numbers and return data (LimitCheck, LimitReport, ImportIssue). Model
element counts are measured elsewhere (compile happens in a later task). Limits are basic
validation only. They do not make a hostile file safe.

Invalid limits (zero or negative) are not raised at construction. `ImportLimits.problems()`
lists them as ImportIssue data, and `check_all` reports them and fails.
"""

from __future__ import annotations

from dataclasses import dataclass, fields

from navtrace.importer.issues import ImportIssue

PENDING = True  # OQ-13 values are proposals awaiting user approval.

MIB = 1024 * 1024


@dataclass(frozen=True)
class ImportLimits:
    max_file_bytes: int = 50 * MIB
    max_total_bytes: int = 200 * MIB
    max_files: int = 500
    max_include_depth: int = 5
    max_meshes: int = 200
    max_bodies: int = 500
    max_joints: int = 500
    max_geoms: int = 2000
    max_actuators: int = 200

    def problems(self) -> list[ImportIssue]:
        """Return one issue per limit that is not a positive integer."""
        out: list[ImportIssue] = []
        for f in fields(self):
            value = getattr(self, f.name)
            if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
                out.append(
                    ImportIssue(
                        "limit_invalid",
                        f"The import limit {f.name} must be a whole number above zero (got {value!r}).",
                        f.name,
                        "",
                        f"value={value!r}",
                    )
                )
        return out


DEFAULT_LIMITS = ImportLimits()


@dataclass(frozen=True)
class LimitCheck:
    name: str
    limit: int
    measured: int
    ok: bool
    reason: str

    @property
    def result(self) -> str:
        return "pass" if self.ok else "fail"


@dataclass(frozen=True)
class LimitReport:
    checks: tuple[LimitCheck, ...]
    issues: tuple[ImportIssue, ...]
    ok: bool


def _check(name: str, limit: int, measured: int, label: str, unit: str = "") -> LimitCheck:
    ok = measured <= limit
    if ok:
        reason = f"{label}: {measured}{unit} is within the limit of {limit}{unit}."
    else:
        reason = f"{label}: {measured}{unit} is over the limit of {limit}{unit}."
    return LimitCheck(name, limit, measured, ok, reason)


def check_file_size(size_bytes: int, limits: ImportLimits = DEFAULT_LIMITS) -> LimitCheck:
    return _check("max_file_bytes", limits.max_file_bytes, size_bytes, "File size", " bytes")


def check_totals(file_count: int, total_bytes: int, limits: ImportLimits = DEFAULT_LIMITS) -> list[LimitCheck]:
    return [
        _check("max_files", limits.max_files, file_count, "File count"),
        _check("max_total_bytes", limits.max_total_bytes, total_bytes, "Total size", " bytes"),
    ]


def check_include_depth(depth: int, limits: ImportLimits = DEFAULT_LIMITS) -> LimitCheck:
    return _check("max_include_depth", limits.max_include_depth, depth, "Include depth")


def check_mesh_count(count: int, limits: ImportLimits = DEFAULT_LIMITS) -> LimitCheck:
    return _check("max_meshes", limits.max_meshes, count, "Mesh count")


def check_model_counts(
    bodies: int,
    joints: int,
    geoms: int,
    actuators: int,
    limits: ImportLimits = DEFAULT_LIMITS,
) -> list[LimitCheck]:
    return [
        _check("max_bodies", limits.max_bodies, bodies, "Body count"),
        _check("max_joints", limits.max_joints, joints, "Joint count"),
        _check("max_geoms", limits.max_geoms, geoms, "Geometry count"),
        _check("max_actuators", limits.max_actuators, actuators, "Actuator count"),
    ]


def check_all(
    *,
    file_sizes: list[int] | tuple[int, ...] = (),
    include_depth: int = 0,
    meshes: int = 0,
    bodies: int = 0,
    joints: int = 0,
    geoms: int = 0,
    actuators: int = 0,
    limits: ImportLimits = DEFAULT_LIMITS,
) -> LimitReport:
    """Run every check. file_sizes lists each file's size; count and total derive from it."""
    bad = limits.problems()
    if bad:
        return LimitReport((), tuple(bad), False)
    checks: list[LimitCheck] = [check_file_size(s, limits) for s in file_sizes]
    checks += check_totals(len(file_sizes), sum(file_sizes), limits)
    checks.append(check_include_depth(include_depth, limits))
    checks.append(check_mesh_count(meshes, limits))
    checks += check_model_counts(bodies, joints, geoms, actuators, limits)
    issues = tuple(
        ImportIssue(
            "limit_exceeded",
            c.reason,
            c.name,
            "",
            f"limit={c.limit}; measured={c.measured}; result={c.result}",
        )
        for c in checks
        if not c.ok
    )
    return LimitReport(tuple(checks), issues, not issues)
