"""Path confinement for referenced files. Paths are only resolved, never opened or executed.

This is basic validation. It does not make a hostile file safe.
"""

from __future__ import annotations

import os
import re
from dataclasses import dataclass
from pathlib import Path

from navtrace.importer.filetypes import check_uri
from navtrace.importer.issues import ImportIssue

_WINDOWS_DRIVE = re.compile(r"^[A-Za-z]:")


@dataclass(frozen=True)
class ConfineResult:
    """Result of confinement. resolved is set when accepted, issue when rejected."""

    resolved: Path | None
    issue: ImportIssue | None

    @property
    def ok(self) -> bool:
        return self.issue is None


def _reject(code: str, reason: str, field: str, path: str, detail: str | None = None) -> ConfineResult:
    return ConfineResult(None, ImportIssue(code, reason, field, path, detail))


def _inside(root: str, target: str) -> bool:
    try:
        return os.path.commonpath([root, target]) == root
    except ValueError:
        return False


def confine(
    reference: str,
    project_dir: Path | str,
    base_dir: Path | str | None = None,
    field: str = "path",
) -> ConfineResult:
    """Check that a relative reference stays inside project_dir after resolving symlinks.

    The reference is joined to base_dir (default project_dir). A missing target is accepted here
    (confinement is judged on the non-strict resolved path); existence is a separate check.
    """
    if not isinstance(reference, str) or not reference.strip():
        return _reject("path_empty", "The path is empty.", field, str(reference or ""))
    if "\x00" in reference:
        return _reject("path_invalid", "The path contains a NUL character.", field, repr(reference))
    uri_issue = check_uri(reference, field, reference)
    if uri_issue is not None:
        return ConfineResult(None, uri_issue)
    if reference.startswith(("/", "\\")) or _WINDOWS_DRIVE.match(reference) or os.path.isabs(reference):
        return _reject(
            "path_absolute",
            "Absolute paths are not allowed. Use a relative path inside the model folder.",
            field,
            reference,
        )

    root = os.path.realpath(project_dir)
    joined = os.path.join(base_dir if base_dir is not None else project_dir, reference.replace("\\", "/"))
    target = os.path.realpath(joined)
    if _inside(root, target):
        return ConfineResult(Path(target), None)

    link = os.path.normpath(joined)
    if os.path.islink(link) or link != target:
        reason = "The path leaves the model folder (through a symbolic link or '..')."
        code = "path_escapes"
        detail = f"link={link}, target={target}"
        if os.path.islink(link):
            code = "symlink_escapes"
            reason = "The path is a symbolic link that points outside the model folder."
        return _reject(code, reason, field, reference, detail)
    return _reject(
        "path_escapes",
        "The path leaves the model folder.",
        field,
        reference,
        f"link={link}, target={target}",
    )
