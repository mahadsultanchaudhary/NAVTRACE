"""Compile an MJCF or URDF model with MuJoCo and turn failures into readable data.

Only the managed copy of a model is compiled, never the developer's original file. The
file is read by MuJoCo as data; nothing in it is run by NAVTRACE. Failures are returned as
data (`CompileIssue`), never raised. A compile issue names the file, the element or line
that MuJoCo reports, and a next step. The raw MuJoCo message is secondary detail. An
internal error keeps its stack trace as secondary detail (Requirement 9.4).

This is basic validation. A successful compile does not make a hostile file safe.
"""

from __future__ import annotations

import re
import traceback
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco

from navtrace.importer.issues import ImportIssue

_ELEMENT_LINE = re.compile(r"Element '([^']*)', line (\d+)")
_ELEMENT_NAME_LINE = re.compile(r"Element name '([^']*)', id (-?\d+), line (\d+)")
_LINE_NUMBER = re.compile(r"Line number=(\d+)")
_QUOTED = re.compile(r"'([^']*)'")
_PREFIXES = ("XML Error: ", "Error: ", "Error=")


@dataclass(frozen=True)
class ModelCounts:
    """Element counts of a compiled model. The world body is not counted as a body."""

    bodies: int
    joints: int
    geoms: int
    actuators: int
    sensors: int
    meshes: int

    def to_dict(self) -> dict[str, int]:
        return {
            "bodies": self.bodies,
            "joints": self.joints,
            "geoms": self.geoms,
            "actuators": self.actuators,
            "sensors": self.sensors,
            "meshes": self.meshes,
        }


def count_model(model: Any) -> ModelCounts:
    return ModelCounts(
        bodies=max(int(model.nbody) - 1, 0),
        joints=int(model.njnt),
        geoms=int(model.ngeom),
        actuators=int(model.nu),
        sensors=int(model.nsensor),
        meshes=int(model.nmesh),
    )


@dataclass(frozen=True)
class CompileIssue:
    """A readable compile problem. `raw_message` and `trace` are secondary detail."""

    code: str
    reason: str
    file: str
    next_step: str
    element: str | None = None
    line: int | None = None
    raw_message: str | None = None
    trace: str | None = None

    def to_import_issue(self) -> ImportIssue:
        """Same problem as validation data (reason, field, path) for the preflight report."""
        detail = self.raw_message if self.trace is None else f"{self.raw_message or ''}\n{self.trace}".strip()
        return ImportIssue(self.code, f"{self.reason} Next step: {self.next_step}", "compile", self.file, detail)

    def to_dict(self) -> dict[str, Any]:
        return {
            "code": self.code,
            "reason": self.reason,
            "file": self.file,
            "next_step": self.next_step,
            "element": self.element,
            "line": self.line,
            "raw_message": self.raw_message,
            "trace": self.trace,
        }


@dataclass(frozen=True)
class CompileResult:
    ok: bool
    model: Any = None
    counts: ModelCounts | None = None
    issue: CompileIssue | None = None
    file: str = ""


def _location(raw: str) -> tuple[str | None, int | None]:
    m = _ELEMENT_LINE.search(raw)
    if m:
        return m.group(1), int(m.group(2))
    m = _ELEMENT_NAME_LINE.search(raw)
    if m:
        return (m.group(1) or None), int(m.group(3))
    m = _LINE_NUMBER.search(raw)
    if m:
        return None, int(m.group(1))
    return None, None


def _first_line(raw: str) -> str:
    for line in raw.splitlines():
        line = line.strip()
        if line:
            for prefix in _PREFIXES:
                if line.startswith(prefix):
                    line = line[len(prefix):]
            return line
    return ""


def _classify(raw: str, first: str) -> tuple[str, str, str]:
    """Return (code, readable cause, next step) from MuJoCo's message text."""
    quoted = _QUOTED.findall(first)
    q = quoted[0] if quoted else ""
    low = first.lower()
    if raw.lstrip().startswith("XML parse error"):
        return (
            "compile_xml_syntax",
            "the XML is not well formed",
            "Fix the XML syntax at the reported line (for example a missing closing tag).",
        )
    if "unrecognized attribute" in low:
        return (
            "compile_unknown_attribute",
            f"the attribute '{q}' is not valid here" if q else "an attribute is not valid here",
            "Remove or rename the attribute, or check it against the MuJoCo XML reference.",
        )
    if "unrecognized element" in low:
        return (
            "compile_unknown_element",
            "an element is not valid in this place",
            "Remove or rename the element, or check it against the MuJoCo XML reference.",
        )
    if "error opening file" in low:
        return (
            "compile_asset_not_found",
            f"the file '{q}' could not be opened" if q else "a referenced file could not be opened",
            "Check that the file exists inside the model folder and that the path and meshdir are correct.",
        )
    if "bad format in attribute" in low:
        return (
            "compile_bad_value",
            f"the value of the attribute '{q}' is not in a valid format" if q else "an attribute value is not valid",
            "Correct the value (numbers separated by spaces, the right count of numbers).",
        )
    if "repeated name" in low:
        return (
            "compile_duplicate_name",
            f"the name '{q}' is used more than once" if q else "a name is used more than once",
            "Give each element of the same kind a different name.",
        )
    if low.startswith("urdf") or "urdf" in low:
        return (
            "compile_urdf_error",
            first[0].lower() + first[1:] if first else "the URDF could not be converted",
            "Check the link and joint definitions in the URDF (every joint needs an existing parent and child link).",
        )
    if "unknown" in low:
        return (
            "compile_unknown_reference",
            first[0].lower() + first[1:],
            "Check that every name used in the model refers to an element that exists.",
        )
    return (
        "compile_failed",
        first[0].lower() + first[1:] if first else "MuJoCo reported an error without details",
        "Check the element or line named here, then compare it with the MuJoCo XML reference.",
    )


def internal_error(exc: BaseException, file: str, what: str = "model") -> CompileIssue:
    """A readable summary of an unexpected error. The stack trace is secondary detail."""
    return CompileIssue(
        "internal_error",
        f"NAVTRACE hit an internal error while compiling the {what} '{file}'.",
        file,
        "Try again. If it keeps happening, report it and attach the technical detail.",
        raw_message=str(exc) or type(exc).__name__,
        trace="".join(traceback.format_exception(type(exc), exc, exc.__traceback__)),
    )


def translate_error(exc: BaseException, file: str, what: str = "model") -> CompileIssue:
    """Turn an exception from MuJoCo into a CompileIssue.

    A ValueError is MuJoCo rejecting the model. Any other exception is an internal error:
    the summary is readable and the stack trace is kept as secondary detail.
    """
    raw = str(exc)
    if not isinstance(exc, ValueError):
        return internal_error(exc, file, what)
    element, line = _location(raw)
    code, cause, step = _classify(raw, _first_line(raw))
    where = ""
    if element and line:
        where = f" (element <{element}>, line {line})"
    elif line:
        where = f" (line {line})"
    elif element:
        where = f" (element <{element}>)"
    reason = f"MuJoCo could not compile the {what} '{file}': {cause}{where}."
    return CompileIssue(code, reason, file, step, element, line, raw.strip())


def compile_spec(spec: Any, file: str, what: str = "model") -> tuple[Any, CompileIssue | None]:
    """Compile an in-memory MjSpec. Returns (model, None) or (None, issue)."""
    try:
        return spec.compile(), None
    except Exception as exc:  # MuJoCo raises ValueError; anything else is an internal error
        return None, translate_error(exc, file, what)


def compile_model(path: str | Path) -> CompileResult:
    """Compile an MJCF (.xml) or URDF (.urdf) file. Never raises; never modifies the file.

    Pass the managed copy. The file is opened read-only by MuJoCo. For a URDF the in-memory
    spec keeps static bodies (`fusestatic` off), as the Batch 1B spike did, so the base link
    and the wheel joints keep their structure for inspection. The file itself is not changed.
    """
    p = Path(path)
    label = p.name
    if not p.is_file():
        issue = CompileIssue(
            "compile_file_missing",
            f"The model file '{label}' was not found, so it could not be compiled.",
            label,
            "Check that the model file is still in the managed folder, then import it again.",
        )
        return CompileResult(False, issue=issue, file=label)
    try:
        spec = mujoco.MjSpec.from_file(str(p))
    except Exception as exc:
        return CompileResult(False, issue=translate_error(exc, label), file=label)
    if p.suffix.lower() == ".urdf":
        spec.compiler.fusestatic = False
    model, issue = compile_spec(spec, label)
    if model is None:
        return CompileResult(False, issue=issue, file=label)
    return CompileResult(True, model, count_model(model), None, label)
