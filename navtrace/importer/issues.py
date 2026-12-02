"""Import validation issue record. Validation results are data, not exceptions."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ImportIssue:
    code: str
    reason: str
    field: str
    path: str
    detail: str | None = None
