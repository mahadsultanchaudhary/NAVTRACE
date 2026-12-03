"""Browser folder upload (task 9.17): temporary copies under `data_root/uploads/<upload_id>/`.

The browser sends file CONTENTS, one request per file, never the original location. Nothing here
runs, loads or parses a file. This module only stores bytes in a private folder, after checks, so the
existing preflight can read that folder like any other import folder.

Rules:
- The only place written is `uploads/<upload_id>/` (a server-issued 32-character hex id). Every
  destination is resolved with `realpath` and must lie inside that folder.
- A relative path from the browser is sanitised like path confinement: no absolute path, drive prefix,
  backslash, NUL or other control or invisible character, `.` or `..` segment, empty segment, overlong
  segment or path, and no case-insensitive duplicate. A path may not be both a file and a folder.
- Files are created with `O_CREAT|O_EXCL|O_NOFOLLOW` as regular files (mode 0600). An existing
  symlink, device or FIFO at the destination is never opened for writing.
- Limits come from the Import_Limits (per file, total size, file count) and are enforced while the
  bytes arrive. A file over a limit is deleted, not kept partly.
- Only file types NAVTRACE reads are stored (.xml, .urdf, .stl, .obj, and .png, .jpg, .jpeg so the
  preflight can name textures as unsupported). Other files are rejected with a reason.
- A folder lives until the project is created, the import is discarded, or it expires (default one
  hour, configurable, pending). Folders with no session (after a restart) are removed on the next use.
- `verify_tree` rejects any symlink or non-regular entry before the preflight reads the folder.

Rejected files are kept in the session with a readable reason so the UI can show them. This is basic
validation and does not make a hostile file safe.
"""

from __future__ import annotations

import os
import shutil
import stat
import time
import unicodedata
import uuid
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from navtrace.importer.issues import ImportIssue
from navtrace.importer.limits import DEFAULT_LIMITS, ImportLimits

UPLOAD_TTL_S = 3600  # one hour; configurable, pending approval
ALLOWED_EXTENSIONS = (".xml", ".urdf", ".stl", ".obj", ".png", ".jpg", ".jpeg")
MAX_PATH_CHARS = 1024
MAX_SEGMENT_BYTES = 255
MAX_DEPTH = 32
_HEX = frozenset("0123456789abcdef")


def is_upload_id(value: object) -> bool:
    return isinstance(value, str) and len(value) == 32 and set(value) <= _HEX


def _issue(code: str, reason: str, path: str = "", detail: str | None = None) -> ImportIssue:
    return ImportIssue(code, reason, "path", _shown(path), detail)


def _shown(text: object) -> str:
    """A browser-supplied path, shortened for display. The UI shows it as text, never as HTML."""
    s = str(text)
    return s if len(s) <= 200 else s[:197] + "..."


def sanitize_relative_path(raw: object) -> tuple[str | None, ImportIssue | None]:
    """Return (clean posix relative path, None) or (None, issue)."""
    if not isinstance(raw, str) or not raw:
        return None, _issue("path_empty", "The file has no path.", "")
    if len(raw) > MAX_PATH_CHARS:
        return None, _issue("path_too_long", f"The path is longer than {MAX_PATH_CHARS} characters.", raw)
    if "\\" in raw:
        return None, _issue("path_backslash", "The path contains a backslash. Folders must be separated by '/'.", raw)
    if any(unicodedata.category(c).startswith("C") for c in raw):
        return None, _issue("path_control_char", "The path contains a control or invisible character.", raw)
    if raw.startswith("/"):
        return None, _issue("path_absolute", "The path is absolute. Files are stored relative to the folder you chose.", raw)
    if len(raw) >= 2 and raw[1] == ":" and raw[0].isalpha():
        return None, _issue("path_drive", "The path starts with a drive letter. Files are stored relative to the folder you chose.", raw)
    parts = raw.split("/")
    if len(parts) > MAX_DEPTH:
        return None, _issue("path_too_deep", f"The path has more than {MAX_DEPTH} folder levels.", raw)
    for seg in parts:
        if seg == "":
            return None, _issue("path_empty_segment", "The path has an empty folder or file name (a doubled or trailing '/').", raw)
        if seg in (".", ".."):
            return None, _issue("path_traversal", f"The path contains '{seg}', which could leave the upload folder.", raw)
        if len(seg.encode("utf-8", "surrogatepass")) > MAX_SEGMENT_BYTES:
            return None, _issue("path_segment_too_long", f"A folder or file name is longer than {MAX_SEGMENT_BYTES} bytes.", raw)
    return "/".join(parts), None


def _key(rel: str) -> str:
    return unicodedata.normalize("NFC", rel).casefold()


@dataclass
class UploadSession:
    upload_id: str
    root: Path  # realpath of uploads/<upload_id>
    created: float
    files: dict[str, int] = field(default_factory=dict)  # accepted relative path -> size
    keys: dict[str, str] = field(default_factory=dict)  # case-folded path -> relative path (includes files being written)
    dirs: set[str] = field(default_factory=set)  # case-folded folder paths
    rejected: list[dict[str, str]] = field(default_factory=list)
    total_bytes: int = 0

    def reject(self, issue: ImportIssue) -> None:
        self.rejected.append({"path": issue.path, "code": issue.code, "reason": issue.reason})

    def to_dict(self) -> dict[str, Any]:
        return {"upload_id": self.upload_id, "files": [{"path": p, "size": n} for p, n in sorted(self.files.items())],
                "rejected": list(self.rejected), "total_bytes": self.total_bytes}


class FileWriter:
    """One file being received. Call write() for each chunk, then finish(); abort() on any failure."""

    def __init__(self, store: UploadStore, session: UploadSession, rel: str, dest: Path, fd: int):
        self._store, self._session, self.rel, self._dest, self._fd = store, session, rel, dest, fd
        self.written = 0
        self.closed = False

    def write(self, chunk: bytes) -> ImportIssue | None:
        """Write one chunk. Returns an issue (and removes the file) when a limit is passed."""
        lim = self._store.limits
        self.written += len(chunk)
        if self.written > lim.max_file_bytes:
            return self.abort(_issue("file_too_large", f"The file is over the limit of {lim.max_file_bytes} bytes.", self.rel,
                                     f"limit={lim.max_file_bytes}"))
        if self._session.total_bytes + self.written > lim.max_total_bytes:
            return self.abort(_issue("upload_too_large", f"The upload is over the total limit of {lim.max_total_bytes} bytes.", self.rel,
                                     f"limit={lim.max_total_bytes}"))
        try:
            view = memoryview(chunk)
            while view:
                n = os.write(self._fd, view)
                view = view[n:]
        except OSError as exc:
            return self.abort(_issue("write_failed", "The file could not be stored.", self.rel, str(exc)))
        return None

    def finish(self) -> None:
        if self.closed:
            return
        os.close(self._fd)
        self.closed = True
        self._session.files[self.rel] = self.written
        self._session.total_bytes += self.written

    def abort(self, issue: ImportIssue) -> ImportIssue:
        if not self.closed:
            os.close(self._fd)
            self.closed = True
        try:
            st = os.lstat(self._dest)
            if stat.S_ISREG(st.st_mode):
                os.unlink(self._dest)  # only the regular file this writer created
        except OSError:
            pass
        self._session.keys.pop(_key(self.rel), None)
        self._session.reject(issue)
        return issue


class UploadStore:
    def __init__(self, uploads_dir: Path, limits: ImportLimits = DEFAULT_LIMITS, ttl_s: float = UPLOAD_TTL_S,
                 clock: Callable[[], float] = time.time):
        if not isinstance(ttl_s, (int, float)) or isinstance(ttl_s, bool) or ttl_s <= 0:
            raise ValueError("The upload expiry must be a number of seconds above 0.")
        self.uploads_dir, self.limits, self.ttl_s, self._clock = Path(uploads_dir), limits, ttl_s, clock
        self._sessions: dict[str, UploadSession] = {}

    # ---- sessions
    def create(self) -> UploadSession:
        self.cleanup()
        self.uploads_dir.mkdir(parents=True, exist_ok=True)
        uid = uuid.uuid4().hex
        root = self.uploads_dir / uid
        root.mkdir(mode=0o700)
        session = UploadSession(uid, Path(os.path.realpath(root)), self._clock())
        self._sessions[uid] = session
        return session

    def get(self, upload_id: object) -> UploadSession | None:
        if not is_upload_id(upload_id):
            return None
        session = self._sessions.get(str(upload_id))
        if session is None:
            return None
        if self._expired(session):
            self.discard(session.upload_id)
            return None
        return session

    def discard(self, upload_id: object) -> bool:
        if not is_upload_id(upload_id):
            return False
        session = self._sessions.pop(str(upload_id), None)
        existed = (self.uploads_dir / str(upload_id)).exists()
        self._remove(self.uploads_dir / str(upload_id))
        return session is not None or existed

    def cleanup(self) -> int:
        """Remove expired sessions and any upload folder that has no session. Returns how many were removed."""
        removed = 0
        for uid, session in list(self._sessions.items()):
            if self._expired(session):
                self.discard(uid)
                removed += 1
        if self.uploads_dir.is_dir():
            for child in list(self.uploads_dir.iterdir()):
                if child.name not in self._sessions:
                    self._remove(child)
                    removed += 1
        return removed

    def _expired(self, session: UploadSession) -> bool:
        return self._clock() - session.created > self.ttl_s

    def _remove(self, target: Path) -> None:
        """Remove `target` only when it is a direct child of the uploads folder. A symlink is unlinked, not followed."""
        try:
            parent = Path(os.path.realpath(target.parent))
            if parent != Path(os.path.realpath(self.uploads_dir)) or target.name in ("", ".", ".."):
                return
            if target.is_symlink() or target.is_file():
                target.unlink()
            elif target.is_dir():
                shutil.rmtree(target)
        except OSError:
            pass

    # ---- receiving a file
    def open_file(self, session: UploadSession, raw_path: object, content_length: int | None = None) -> tuple[FileWriter | None, ImportIssue | None]:
        """Check the path and limits and create the file. Returns a writer, or an issue (recorded as rejected)."""
        rel, issue = sanitize_relative_path(raw_path)
        if issue is not None or rel is None:
            assert issue is not None
            session.reject(issue)
            return None, issue
        problem = self._check_new(session, rel, content_length)
        if problem is not None:
            session.reject(problem)
            return None, problem
        root = session.root
        dest = root / rel
        try:
            problem = self._make_parent(root, rel)
            if problem is None:
                parent_real = Path(os.path.realpath(dest.parent))
                dest = parent_real / dest.name
                fd = os.open(dest, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
                if not stat.S_ISREG(os.fstat(fd).st_mode):
                    os.close(fd)
                    problem = _issue("path_not_regular", "The destination is not a regular file.", rel)
        except OSError as exc:
            problem = _issue("path_unwritable", "The file could not be created in the upload folder. "
                             "A file or folder with that name may already exist.", rel, str(exc))
        if problem is not None:
            session.reject(problem)
            return None, problem
        session.keys[_key(rel)] = rel
        parts = _key(rel).split("/")
        for i in range(1, len(parts)):
            session.dirs.add("/".join(parts[:i]))
        return FileWriter(self, session, rel, dest, fd), None

    @staticmethod
    def _make_parent(root: Path, rel: str) -> ImportIssue | None:
        """Create the folders of `rel` one level at a time inside `root`. A symlink or a non-folder in the way
        stops it before anything is created, so nothing is ever written outside the upload folder."""
        cur = root
        for part in rel.split("/")[:-1]:
            cur = cur / part
            if os.path.lexists(cur):
                st = os.lstat(cur)
                if stat.S_ISLNK(st.st_mode) or not stat.S_ISDIR(st.st_mode):
                    return _issue("path_blocked", "A folder in this path is a link or a file, so the file was not stored.", rel)
            else:
                os.mkdir(cur, 0o700)
        real = Path(os.path.realpath(cur))
        if real != root and root not in real.parents:
            return _issue("path_escapes", "The path would be stored outside the upload folder.", rel)
        return None

    def _check_new(self, session: UploadSession, rel: str, content_length: int | None) -> ImportIssue | None:
        ext = os.path.splitext(rel)[1].lower()
        if ext not in ALLOWED_EXTENSIONS:
            return _issue("type_not_read", f"NAVTRACE reads only model files and meshes ({', '.join(ALLOWED_EXTENSIONS[:4])}) "
                          f"and names unsupported textures. Files of type '{ext or 'none'}' are not stored.", rel)
        key = _key(rel)
        if key in session.keys:
            other = session.keys[key]
            if other == rel:
                return _issue("duplicate_path", "A file with this path was already uploaded. Start a new upload to replace it.", rel)
            return _issue("duplicate_path_case", f"This path differs only by letter case from '{other}', which was already uploaded.", rel)
        if key in session.dirs:
            return _issue("path_is_folder", "This path is already used as a folder by another file.", rel)
        parts = key.split("/")
        for i in range(1, len(parts)):
            if "/".join(parts[:i]) in session.keys:
                return _issue("path_under_file", "A folder in this path is already used as a file.", rel)
        if len(session.files) + 1 > self.limits.max_files:
            return _issue("too_many_files", f"The upload is over the limit of {self.limits.max_files} files.", rel)
        if content_length is not None and content_length > self.limits.max_file_bytes:
            return _issue("file_too_large", f"The file is over the limit of {self.limits.max_file_bytes} bytes.", rel,
                          f"limit={self.limits.max_file_bytes}; declared={content_length}")
        if content_length is not None and session.total_bytes + content_length > self.limits.max_total_bytes:
            return _issue("upload_too_large", f"The upload is over the total limit of {self.limits.max_total_bytes} bytes.", rel)
        return None

    # ---- before the preflight reads the folder
    def verify_tree(self, session: UploadSession) -> list[ImportIssue]:
        """Reject any symlink or non-regular entry in the upload folder."""
        issues: list[ImportIssue] = []
        root = session.root
        for dirpath, dirnames, filenames in os.walk(root, followlinks=False):
            for name in [*dirnames, *filenames]:
                p = Path(dirpath) / name
                st = os.lstat(p)
                rel = p.relative_to(root).as_posix()
                if stat.S_ISLNK(st.st_mode):
                    issues.append(_issue("upload_symlink", "The upload folder contains a symbolic link. It was not read.", rel))
                elif not (stat.S_ISREG(st.st_mode) or stat.S_ISDIR(st.st_mode)):
                    issues.append(_issue("upload_not_regular", "The upload folder contains an entry that is not a regular file. It was not read.", rel))
        return issues

    def resolve_main(self, session: UploadSession, raw_main: object) -> tuple[Path | None, ImportIssue | None]:
        """The main model file, chosen from the files that were accepted. Returns its real path inside the upload folder."""
        rel, issue = sanitize_relative_path(raw_main)
        if issue is not None or rel is None:
            return None, issue
        if rel not in session.files or os.path.splitext(rel)[1].lower() not in (".xml", ".urdf"):
            return None, _issue("main_not_uploaded", "Choose one of the uploaded .xml or .urdf files as the main model file.", rel)
        real = Path(os.path.realpath(session.root / rel))
        if session.root not in real.parents or not real.is_file():
            return None, _issue("main_outside", "The main model file is not inside the upload folder.", rel)
        return real, None
