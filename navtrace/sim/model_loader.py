"""Compile a MuJoCo model from a path or an MJCF string and describe its identity.

Compilation is the only thing done with the model. Files are read as data and
handed to MuJoCo; nothing in them is run by NAVTRACE.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import mujoco

from navtrace.core.hashing import sha256_bytes
from navtrace.sim.model_refs import (
    LoadIssue,
    ModelIdentity,
    References,
    collect_references,
    model_name_from_xml,
)


@dataclass(frozen=True)
class LoadResult:
    ok: bool
    model: mujoco.MjModel | None = None
    identity: ModelIdentity | None = None
    issues: tuple[LoadIssue, ...] = ()


def _failed(*issues: LoadIssue) -> LoadResult:
    return LoadResult(ok=False, issues=tuple(issues))


def _compile_error(exc: Exception) -> LoadIssue:
    return LoadIssue(
        "compile_failed",
        "MuJoCo could not compile this model. Check the element named in the detail and the files it refers to.",
        detail=str(exc),
    )


def load_model_from_path(path: str | Path) -> LoadResult:
    """Compile an MJCF file. Returns identity: name, Model_Hash, Asset_Hashes, MuJoCo version."""
    main = Path(path)
    refs: References = collect_references(main)
    if refs.issues:
        return _failed(*refs.issues)
    try:
        model = mujoco.MjModel.from_xml_path(str(main))
    except Exception as exc:  # MuJoCo raises ValueError; keep any other error readable too
        return _failed(_compile_error(exc))
    identity = ModelIdentity(
        model_name=refs.model_name or main.stem,
        model_hash=sha256_bytes(main.read_bytes()),
        asset_hashes=refs.asset_hashes,
        mujoco_version=mujoco.__version__,
    )
    return LoadResult(True, model, identity)


def load_model_from_string(xml: str, assets: Mapping[str, bytes] | None = None) -> LoadResult:
    """Compile an MJCF string. `assets` maps names to bytes for any file the XML refers to."""
    assets = dict(assets or {})
    try:
        model = mujoco.MjModel.from_xml_string(xml, assets)
    except Exception as exc:
        return _failed(_compile_error(exc))
    identity = ModelIdentity(
        model_name=model_name_from_xml(xml.encode("utf-8")) or "unnamed",
        model_hash=sha256_bytes(xml.encode("utf-8")),
        asset_hashes={name: sha256_bytes(data) for name, data in sorted(assets.items())},
        mujoco_version=mujoco.__version__,
    )
    return LoadResult(True, model, identity)
