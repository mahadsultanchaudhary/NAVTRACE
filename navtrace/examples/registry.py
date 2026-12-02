"""Registry of the three built-in examples.

Model and configuration files are read as data (XML text for MuJoCo, JSON for
configuration). Nothing in them is executed.
"""

from __future__ import annotations

import json
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from navtrace.sim.model_loader import LoadResult, load_model_from_path
from navtrace.sim.model_refs import LoadIssue

EXAMPLES_DIR = Path(__file__).resolve().parent
SCHEMA_VERSION = 1
REQUIRED_CONFIG_KEYS = (
    "schema_version",
    "example_id",
    "model_file",
    "randomness",
    "robot",
    "control_profile",
    "run_configuration",
    "detector_profile",
    "expected_outcome",
)


@dataclass(frozen=True)
class ExampleInfo:
    example_id: str
    title: str
    model_file: str
    config_file: str


# Exactly three built-in examples, in display order.
_EXAMPLES: tuple[ExampleInfo, ...] = (
    ExampleInfo("nominal", "Nominal navigation", "nominal.xml", "nominal.json"),
    ExampleInfo("robust", "Robust navigation", "robust.xml", "robust.json"),
    ExampleInfo("incident", "Blocked corridor incident", "incident.xml", "incident.json"),
)


@dataclass(frozen=True)
class ConfigResult:
    ok: bool
    config: Mapping[str, Any] | None = None
    issues: tuple[LoadIssue, ...] = ()


def list_examples() -> tuple[ExampleInfo, ...]:
    return _EXAMPLES


def get_example(example_id: str) -> ExampleInfo | None:
    return next((e for e in _EXAMPLES if e.example_id == example_id), None)


def example_model_path(example_id: str, examples_dir: Path = EXAMPLES_DIR) -> Path | None:
    info = get_example(example_id)
    return None if info is None else examples_dir / info.model_file


def load_example_config(example_id: str, examples_dir: Path = EXAMPLES_DIR) -> ConfigResult:
    info = get_example(example_id)
    if info is None:
        return ConfigResult(False, issues=(LoadIssue("unknown_example", f"'{example_id}' is not a built-in example."),))
    path = examples_dir / info.config_file
    try:
        config = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        return ConfigResult(False, issues=(LoadIssue("config_unreadable", f"The configuration for '{example_id}' could not be read.", path=info.config_file, detail=str(exc)),))
    if not isinstance(config, dict):
        return ConfigResult(False, issues=(LoadIssue("config_invalid", "The configuration must be a JSON object.", path=info.config_file),))
    missing = [k for k in REQUIRED_CONFIG_KEYS if k not in config]
    issues = [LoadIssue("config_missing_field", f"Missing field '{k}'.", path=info.config_file) for k in missing]
    if config.get("schema_version") != SCHEMA_VERSION:
        issues.append(LoadIssue("config_schema_version", f"Expected schema_version {SCHEMA_VERSION}.", path=info.config_file))
    if config.get("example_id") != example_id or config.get("model_file") != info.model_file:
        issues.append(LoadIssue("config_mismatch", "The configuration does not match its registry entry.", path=info.config_file))
    if issues:
        return ConfigResult(False, issues=tuple(issues))
    return ConfigResult(True, config)


def load_example_model(example_id: str, examples_dir: Path = EXAMPLES_DIR) -> LoadResult:
    path = example_model_path(example_id, examples_dir)
    if path is None:
        return LoadResult(False, issues=(LoadIssue("unknown_example", f"'{example_id}' is not a built-in example."),))
    return load_model_from_path(path)
