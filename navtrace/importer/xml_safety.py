"""XML safety pre-parse and include/asset discovery.

`defusedxml` is needed because the standard library parser expands entities and reads
external entities by default. Every model file is parsed here first, and the parse must
finish with no issues before MuJoCo sees the file. Files are read as bytes only and are
never executed, imported or loaded.

This is basic validation. It does not make a hostile file safe.
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

from defusedxml import DTDForbidden, EntitiesForbidden, ExternalReferenceForbidden
from defusedxml.ElementTree import ParseError
from defusedxml.ElementTree import fromstring as _safe_fromstring

from navtrace.importer.issues import ImportIssue
from navtrace.importer.limits import DEFAULT_LIMITS, ImportLimits
from navtrace.importer.paths import confine

DEFAULT_MAX_INCLUDE_DEPTH = DEFAULT_LIMITS.max_include_depth
_ASSET_TAGS = {"mesh": "mesh", "skin": "skin", "hfield": "hfield", "texture": "texture", "model": "model"}
_MESH_DIR_TAGS = {"mesh", "skin", "hfield"}


def safe_parse(data: bytes, label: str) -> tuple[ET.Element | None, ImportIssue | None]:
    """Parse XML bytes with DTDs, entities and external references forbidden."""
    try:
        return _safe_fromstring(data, forbid_dtd=True, forbid_entities=True, forbid_external=True), None
    except DTDForbidden as exc:
        return None, ImportIssue(
            "dtd_forbidden",
            f"{label}: DOCTYPE declarations are not allowed in imported XML.",
            "xml",
            label,
            str(exc),
        )
    except EntitiesForbidden as exc:
        return None, ImportIssue(
            "entity_forbidden",
            f"{label}: entity declarations are not allowed in imported XML.",
            "xml",
            label,
            str(exc),
        )
    except ExternalReferenceForbidden as exc:
        return None, ImportIssue(
            "external_reference_forbidden",
            f"{label}: external references are not allowed in imported XML.",
            "xml",
            label,
            str(exc),
        )
    except (ParseError, LookupError, ValueError) as exc:
        # LookupError: unknown encoding declaration. ValueError: other decoder rejections.
        return None, ImportIssue("xml_parse_error", f"{label}: the XML could not be read.", "xml", label, str(exc))


def find_plugins(root: ET.Element, label: str) -> list[ImportIssue]:
    """Report any element or attribute whose name mentions a plugin."""
    issues: list[ImportIssue] = []
    for el in root.iter():
        tag = el.tag if isinstance(el.tag, str) else ""
        names = [f"<{tag}>"] if "plugin" in tag.lower() else []
        names += [f"{tag}@{key}" for key in el.attrib if "plugin" in key.lower()]
        for name in names:
            issues.append(
                ImportIssue(
                    "plugin_not_supported",
                    f"{label}: plugin declarations are not supported ({name}).",
                    "plugin",
                    label,
                    name,
                )
            )
    return issues


@dataclass(frozen=True)
class DiscoveredFile:
    path: str
    depth: int


@dataclass(frozen=True)
class DiscoveredAsset:
    path: str
    kind: str
    referenced_from: str
    depth: int


@dataclass(frozen=True)
class DiscoveryResult:
    files: tuple[DiscoveredFile, ...]
    assets: tuple[DiscoveredAsset, ...]
    issues: tuple[ImportIssue, ...]

    @property
    def ok(self) -> bool:
        return not self.issues


def discover(
    main_file: Path | str,
    project_dir: Path | str,
    max_include_depth: int = DEFAULT_MAX_INCLUDE_DEPTH,
    limits: ImportLimits | None = None,
) -> DiscoveryResult:
    """List the main file, its includes and its assets, with include depth.

    When limits is given it replaces max_include_depth. Invalid limits are returned as issues.
    The main file must resolve inside project_dir. A file over limits.max_file_bytes is not read.

    References resolve against the main file's directory, with meshdir, texturedir and
    assetdir applied to assets. Every reference is confined to project_dir.
    """
    main = Path(main_file)
    max_file_bytes: int | None = None
    if limits is not None:
        bad_limits = limits.problems()
        if bad_limits:
            return DiscoveryResult((), (), tuple(bad_limits))
        max_include_depth = limits.max_include_depth
        max_file_bytes = limits.max_file_bytes
    if isinstance(max_include_depth, bool) or not isinstance(max_include_depth, int) or max_include_depth <= 0:
        return DiscoveryResult(
            (),
            (),
            (
                ImportIssue(
                    "limit_invalid",
                    f"The import limit max_include_depth must be a whole number above zero (got {max_include_depth!r}).",
                    "max_include_depth",
                    "",
                    f"value={max_include_depth!r}",
                ),
            ),
        )
    real_root = os.path.realpath(project_dir)
    real_main = os.path.realpath(main)
    try:
        inside = os.path.commonpath([real_root, real_main]) == real_root
    except ValueError:
        inside = False
    if not inside:
        is_link = os.path.islink(main)
        return DiscoveryResult(
            (),
            (),
            (
                ImportIssue(
                    "symlink_escapes" if is_link else "path_escapes",
                    "The main file is outside the model folder (or is a symbolic link that points outside it).",
                    "main_file",
                    str(main),
                    f"link={main}, target={real_main}",
                ),
            ),
        )
    root_real = os.path.realpath(project_dir)
    main_dir = main.parent
    files: list[DiscoveredFile] = []
    assets: dict[str, DiscoveredAsset] = {}
    issues: list[ImportIssue] = []
    state = {"meshdir": "", "texturedir": "", "assetdir": ""}

    def rel_of(resolved: Path) -> str:
        return os.path.relpath(resolved, root_real).replace(os.sep, "/")

    def resolve(ref: str, base: str, field: str) -> Path | None:
        first = confine(ref, project_dir, main_dir, field)
        if not first.ok:
            assert first.issue is not None
            issues.append(first.issue)
            return None
        result = first
        if base:
            result = confine(f"{base}/{ref}", project_dir, main_dir, field)
            if not result.ok:
                assert result.issue is not None
                issues.append(result.issue)
                return None
        assert result.resolved is not None
        if not result.resolved.is_file():
            issues.append(
                ImportIssue("file_missing", f"The referenced file '{ref}' was not found.", field, ref)
            )
            return None
        return result.resolved

    def add_asset(ref: str, kind: str, base: str, source: str, depth: int) -> None:
        target = resolve(ref, base, kind)
        if target is not None:
            rel = rel_of(target)
            assets.setdefault(rel, DiscoveredAsset(rel, kind, source, depth))

    def visit(path: Path, label: str, depth: int, chain: tuple[str, ...]) -> None:
        try:
            if max_file_bytes is not None and path.stat().st_size > max_file_bytes:
                issues.append(
                    ImportIssue(
                        "file_too_large",
                        f"The file '{label}' is over the limit of {max_file_bytes} bytes.",
                        "file",
                        label,
                        f"limit={max_file_bytes}",
                    )
                )
                return
            data = path.read_bytes()
        except OSError as exc:
            issues.append(
                ImportIssue("file_unreadable", f"The file '{label}' could not be read.", "file", label, str(exc))
            )
            return
        root, issue = safe_parse(data, label)
        if issue is not None or root is None:
            if issue is not None:
                issues.append(issue)
            return
        plugin_issues = find_plugins(root, label)
        if plugin_issues:
            issues.extend(plugin_issues)
            return
        files.append(DiscoveredFile(label, depth))
        if root.tag == "robot":
            # MuJoCo's URDF extension <mujoco><compiler meshdir="..."/></mujoco> sets the mesh folder.
            for el in root.iter("compiler"):
                for key in state:
                    if el.get(key) is not None:
                        state[key] = el.get(key) or ""
            for el in root.iter("mesh"):
                filename = el.get("filename")
                if filename:
                    add_asset(filename, "mesh", state["meshdir"] or state["assetdir"], label, depth)
            return
        for el in root.iter():
            tag = el.tag
            if tag == "compiler":
                for key in state:
                    if el.get(key) is not None:
                        state[key] = el.get(key) or ""
            elif tag == "include" and el.get("file"):
                ref = el.get("file", "")
                if depth + 1 > max_include_depth:
                    issues.append(
                        ImportIssue(
                            "include_too_deep",
                            f"{label}: includes are nested more than {max_include_depth} levels.",
                            "include",
                            ref,
                            f"limit={max_include_depth}",
                        )
                    )
                    continue
                target = resolve(ref, "", "include")
                if target is None:
                    continue
                rel = rel_of(target)
                if rel in chain or rel == label:
                    issues.append(
                        ImportIssue(
                            "include_cycle",
                            f"{label}: including '{ref}' would create a cycle.",
                            "include",
                            ref,
                            " -> ".join((*chain, rel)),
                        )
                    )
                    continue
                visit(target, rel, depth + 1, (*chain, label))
            else:
                base = state["assetdir"]
                if tag in _MESH_DIR_TAGS:
                    base = state["meshdir"] or base
                elif tag == "texture":
                    base = state["texturedir"] or base
                kind = _ASSET_TAGS.get(tag, "file")
                for key, value in el.attrib.items():
                    if value and (key == "file" or (tag == "texture" and key.startswith("file"))):
                        add_asset(value, kind, base, label, depth)

    try:
        main_real = Path(os.path.realpath(main))
        label = rel_of(main_real)
    except (OSError, ValueError):
        label = main.name
    visit(main, label, 0, ())
    return DiscoveryResult(tuple(files), tuple(assets.values()), tuple(issues))
