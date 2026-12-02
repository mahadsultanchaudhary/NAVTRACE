"""File-type allowlist. Files are read as bytes only (bounded prefix), never executed or loaded.

This is basic validation. It does not make a hostile file safe.
"""

from __future__ import annotations

import os
import re
import struct
from dataclasses import dataclass
from pathlib import Path

from navtrace.importer.issues import ImportIssue

MJCF = "MJCF"
URDF = "URDF"
STL_BINARY = "STL_BINARY"
OBJ = "OBJ"

_PREFIX_BYTES = 4096
_OBJ_SCAN_BYTES = 1024 * 1024

SCRIPT_EXTENSIONS = frozenset(
    {".py", ".sh", ".bash", ".zsh", ".pl", ".rb", ".js", ".ps1", ".bat", ".cmd", ".php", ".lua"}
)
BINARY_EXTENSIONS = frozenset({".so", ".dll", ".dylib", ".exe", ".bin"})
TEXTURE_EXTENSIONS = frozenset({".png", ".jpg", ".jpeg"})
_URI_SCHEME = re.compile(r"^[A-Za-z][A-Za-z0-9+.\-]*://")
_MACHO_MAGICS = (
    b"\xfe\xed\xfa\xce",
    b"\xfe\xed\xfa\xcf",
    b"\xce\xfa\xed\xfe",
    b"\xcf\xfa\xed\xfe",
    b"\xca\xfe\xba\xbe",
)


@dataclass(frozen=True)
class FileClassification:
    """Result of classifying a file. kind is set when accepted, issue when rejected."""

    kind: str | None
    issue: ImportIssue | None

    @property
    def ok(self) -> bool:
        return self.issue is None


def _reject(code: str, reason: str, field: str, path: Path | str, detail: str | None = None) -> FileClassification:
    return FileClassification(None, ImportIssue(code, reason, field, str(path), detail))


def _read_prefix(path: Path, n: int = _PREFIX_BYTES) -> bytes | None:
    try:
        with open(path, "rb") as f:
            return f.read(n)
    except OSError:
        return None


def _forbidden_by_content(path: Path, prefix: bytes, field: str) -> FileClassification | None:
    """Reject executables, shared libraries and scripts by magic bytes or extension."""
    ext = path.suffix.lower()
    if ext == ".mjz":
        return _reject(
            "mjz_not_supported",
            "MJZ archives are not supported in this version.",
            field,
            path,
        )
    if ext in SCRIPT_EXTENSIONS:
        return _reject("script_rejected", f"Script files ({ext}) cannot be imported.", field, path)
    if ext in BINARY_EXTENSIONS:
        return _reject(
            "executable_rejected",
            f"Executables and shared libraries ({ext}) cannot be imported.",
            field,
            path,
        )
    if prefix.startswith(b"#!"):
        return _reject("script_rejected", "The file starts with a script header (#!) and cannot be imported.", field, path)
    if prefix.startswith(b"\x7fELF"):
        return _reject("executable_rejected", "The file is an ELF executable or library and cannot be imported.", field, path)
    if prefix.startswith(b"MZ"):
        return _reject("executable_rejected", "The file is a Windows executable or library and cannot be imported.", field, path)
    if prefix.startswith(_MACHO_MAGICS):
        return _reject("executable_rejected", "The file is a Mach-O executable or library and cannot be imported.", field, path)
    return None


def classify_main_file(path: Path | str) -> FileClassification:
    """Classify the selected main model file: .xml is MJCF, .urdf is URDF."""
    p = Path(path)
    field = "main_file"
    prefix = _read_prefix(p)
    if prefix is None:
        return _reject("file_unreadable", "The file could not be read.", field, p)
    bad = _forbidden_by_content(p, prefix, field)
    if bad is not None:
        return bad
    ext = p.suffix.lower()
    if ext == ".xml":
        return FileClassification(MJCF, None)
    if ext == ".urdf":
        return FileClassification(URDF, None)
    return _reject(
        "unsupported_main_format",
        f"Unsupported model format '{ext or p.name}'. Select an MJCF (.xml) or URDF (.urdf) file.",
        field,
        p,
    )


def classify_asset(path: Path | str) -> FileClassification:
    """Classify a referenced asset: binary STL or OBJ mesh only."""
    p = Path(path)
    field = "asset"
    prefix = _read_prefix(p)
    if prefix is None:
        return _reject("file_unreadable", "The file could not be read.", field, p)
    bad = _forbidden_by_content(p, prefix, field)
    if bad is not None:
        return bad
    ext = p.suffix.lower()
    if ext == ".stl":
        return _check_stl(p, prefix, field)
    if ext == ".obj":
        return _check_obj(p, field)
    if ext in TEXTURE_EXTENSIONS:
        return _reject(
            "unsupported_asset_format",
            f"Texture images ({ext}) are not supported in this version. Only binary STL and OBJ meshes are supported.",
            field,
            p,
        )
    return _reject(
        "unsupported_asset_format",
        f"Unsupported asset format '{ext or p.name}'. Only binary STL and OBJ meshes are supported.",
        field,
        p,
    )


def _check_stl(p: Path, prefix: bytes, field: str) -> FileClassification:
    try:
        size = os.path.getsize(p)
    except OSError:
        return _reject("file_unreadable", "The file could not be read.", field, p)
    ascii_msg = "ASCII STL is not supported: only binary STL is supported. Convert the mesh to binary STL."
    if size < 84:
        if prefix.lstrip().startswith(b"solid"):
            return _reject("ascii_stl_rejected", ascii_msg, field, p)
        return _reject("stl_size_mismatch", "The STL file is too short to be a binary STL.", field, p)
    count = struct.unpack("<I", prefix[80:84])[0]
    expected = 84 + 50 * count
    if size == expected:
        return FileClassification(STL_BINARY, None)
    if prefix.lstrip().startswith(b"solid"):
        return _reject("ascii_stl_rejected", ascii_msg, field, p)
    return _reject(
        "stl_size_mismatch",
        "The file does not match the binary STL layout (size differs from 84 + 50 x face count).",
        field,
        p,
        f"size={size}, expected={expected}, faces={count}",
    )


def _check_obj(p: Path, field: str) -> FileClassification:
    try:
        with open(p, "rb") as f:
            data = f.read(_OBJ_SCAN_BYTES)
    except OSError:
        return _reject("file_unreadable", "The file could not be read.", field, p)
    if b"\x00" in data:
        return _reject("obj_not_text", "The OBJ file contains binary data and is not a text OBJ.", field, p)
    try:
        data.decode("utf-8")
    except UnicodeDecodeError as exc:
        # A multi-byte character may be cut by the bounded read; otherwise fall back to latin-1 text.
        if exc.start < len(data) - 4:
            try:
                data.decode("latin-1")
            except UnicodeDecodeError:  # pragma: no cover - latin-1 decodes any byte
                return _reject("obj_not_text", "The OBJ file is not readable text.", field, p)
    return FileClassification(OBJ, None)


def check_uri(value: str, field: str = "uri", path: Path | str = "") -> ImportIssue | None:
    """Reject any scheme:// reference (package://, file://, http://, https://, ...)."""
    text = value.strip()
    if _URI_SCHEME.match(text):
        scheme = text.split("://", 1)[0].lower()
        return ImportIssue(
            "uri_rejected",
            f"References using '{scheme}://' are not supported. Use a relative path to a file inside the model folder.",
            field,
            str(path),
            text,
        )
    return None
