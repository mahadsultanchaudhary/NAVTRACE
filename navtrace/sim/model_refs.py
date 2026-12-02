"""Model identity records and reference discovery. Pure logic: no MuJoCo calls.

Model files are read as bytes and parsed as XML data. Nothing in them is
executed. This is basic reference checking only; it does not make hostile
files safe (the importer adds stricter checks in Batch 4).

Assumption: `include` and asset `file` paths are resolved against the directory
of the main model file, with `meshdir`, `texturedir` and `assetdir` applied to
assets. This matches the flat layout of the built-in examples.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path, PurePosixPath
from types import MappingProxyType

from navtrace.core.hashing import sha256_bytes
from navtrace.importer.limits import DEFAULT_LIMITS
from navtrace.importer.xml_safety import safe_parse

_FORBIDDEN_CODES = {
    "dtd_forbidden": "dtd_not_supported",
    "entity_forbidden": "dtd_not_supported",
    "external_reference_forbidden": "dtd_not_supported",
}
_MESH_TAGS = {"mesh", "skin", "hfield"}


@dataclass(frozen=True)
class LoadIssue:
    """A readable problem. `detail` carries raw secondary information."""

    code: str
    message: str
    path: str | None = None
    detail: str | None = None


@dataclass(frozen=True)
class ModelIdentity:
    model_name: str
    model_hash: str
    asset_hashes: Mapping[str, str]
    mujoco_version: str

    def __post_init__(self) -> None:
        object.__setattr__(self, "asset_hashes", MappingProxyType(dict(self.asset_hashes)))


@dataclass(frozen=True)
class References:
    model_name: str | None
    asset_hashes: Mapping[str, str] = field(default_factory=dict)
    issues: tuple[LoadIssue, ...] = ()


def _parse(data: bytes, label: str) -> tuple[ET.Element | None, LoadIssue | None]:
    """Parse with the defusedxml-based check; map its issues to the existing LoadIssue codes."""
    root, issue = safe_parse(data, label)
    if issue is None:
        return root, None
    code = _FORBIDDEN_CODES.get(issue.code, issue.code)
    if code == "dtd_not_supported":
        return None, LoadIssue(code, f"{label}: DOCTYPE and ENTITY declarations are not supported.", path=label, detail=issue.detail)
    return None, LoadIssue(code, issue.reason, path=label, detail=issue.detail)


def _clean_relative(value: str) -> str | None:
    """Return a normalised relative POSIX path, or None if absolute, a URI or escaping."""
    if not value or "://" in value or "\\" in value:
        return None
    p = PurePosixPath(value)
    if p.is_absolute():
        return None
    parts: list[str] = []
    for part in p.parts:
        if part == "..":
            if not parts:
                return None
            parts.pop()
        elif part != ".":
            parts.append(part)
    return "/".join(parts) if parts else None


def model_name_from_xml(data: bytes) -> str | None:
    root, _ = _parse(data, "model")
    if root is None:
        return None
    return root.get("model")


def collect_references(main_file: Path) -> References:
    """Hash every included file and asset the model refers to, relative to the main file's directory."""
    root_dir = main_file.parent.resolve()
    hashes: dict[str, str] = {}
    issues: list[LoadIssue] = []
    state = {"meshdir": "", "texturedir": "", "assetdir": ""}
    name: str | None = None

    def add(rel_raw: str, base_dir: str, label: str) -> str | None:
        joined = f"{base_dir}/{rel_raw}" if base_dir else rel_raw
        rel = _clean_relative(joined)
        if rel is None:
            issues.append(LoadIssue("path_not_allowed", f"{label}: '{rel_raw}' is not a relative path inside the model directory.", path=rel_raw))
            return None
        target = (root_dir / rel).resolve()
        if root_dir not in target.parents:
            issues.append(LoadIssue("path_not_allowed", f"{label}: '{rel_raw}' points outside the model directory.", path=rel_raw))
            return None
        if not target.is_file():
            issues.append(LoadIssue("file_missing", f"{label}: referenced file '{rel}' was not found.", path=rel))
            return None
        if rel not in hashes:
            hashes[rel] = sha256_bytes(target.read_bytes())
        return rel

    max_depth = DEFAULT_LIMITS.max_include_depth

    def walk(element: ET.Element, depth: int, label: str) -> None:
        for el in element.iter():
            if el.tag == "compiler":
                for key in state:
                    if el.get(key) is not None:
                        state[key] = el.get(key) or ""
            elif el.tag == "include" and el.get("file"):
                if depth >= max_depth:
                    issues.append(LoadIssue("include_too_deep", f"{label}: includes are nested more than {max_depth} levels."))
                    continue
                rel = add(el.get("file", ""), "", label)
                if rel is not None:
                    child, issue = _parse((root_dir / rel).read_bytes(), rel)
                    if issue is not None:
                        issues.append(issue)
                    elif child is not None:
                        walk(child, depth + 1, rel)
            else:
                base = state["assetdir"]
                if el.tag in _MESH_TAGS:
                    base = state["meshdir"] or base
                elif el.tag == "texture":
                    base = state["texturedir"] or base
                for key, value in el.attrib.items():
                    if key == "file" or (el.tag == "texture" and key.startswith("file")):
                        add(value, base, label)

    try:
        data = main_file.read_bytes()
    except OSError as exc:
        return References(None, {}, (LoadIssue("file_unreadable", f"The model file '{main_file.name}' could not be read.", path=str(main_file), detail=str(exc)),))
    root, issue = _parse(data, main_file.name)
    if issue is not None or root is None:
        return References(None, {}, (issue,) if issue else ())
    name = root.get("model")
    walk(root, 0, main_file.name)
    return References(name, hashes, tuple(issues))
