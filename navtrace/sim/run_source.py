"""Where a run's model comes from: a built-in example or a managed project.

A RunSource is plain data (strings, numbers, dicts) so it can be sent to the worker process. It holds
paths that the server resolved from a project id; the browser never supplies a path. Files are only
compiled by MuJoCo or copied as bytes. Nothing in them is executed.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from navtrace.examples.registry import EXAMPLES_DIR, get_example, load_example_config


@dataclass
class RunSource:
    kind: str                          # "example" or "project"
    source_id: str                     # example id or project id (never a path)
    title: str
    model_path: str                    # file MuJoCo compiles
    main_model_file: str               # name of that file inside an incident's model folder
    model_files: dict[str, str]        # incident-relative name -> absolute path, copied into an incident
    robot: dict[str, Any]
    profile_config: dict[str, Any]     # differential-drive waypoints, speed limits, tolerance
    run_configuration: dict[str, Any]
    detector_a: dict[str, Any]
    draw_all_static_geoms: bool = False   # imported models: also draw box and cylinder geoms that are not the robot's

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @staticmethod
    def from_dict(d: dict[str, Any]) -> "RunSource":
        return RunSource(**d)

    def cfg(self) -> dict[str, Any]:
        """The configuration shape the run manager reads (same keys as an example configuration)."""
        return {"robot": dict(self.robot), "control_profile": {"kind": "differential_drive", "config": dict(self.profile_config)},
                "run_configuration": dict(self.run_configuration), "detector_profile": {"detector_a": dict(self.detector_a)}}


def example_source(example_id: str, examples_dir: Path = EXAMPLES_DIR) -> RunSource | None:
    info = get_example(example_id)
    loaded = load_example_config(example_id, examples_dir)
    if info is None or not loaded.ok or loaded.config is None:
        return None
    c = loaded.config
    names = [info.model_file, *c.get("shared_model_files", [])]
    return RunSource("example", example_id, info.title, str(examples_dir / info.model_file), info.model_file,
                     {n: str(examples_dir / n) for n in names}, dict(c["robot"]), dict(c["control_profile"]["config"]),
                     dict(c["run_configuration"]), dict(c["detector_profile"]["detector_a"]))


def incident_defaults(examples_dir: Path = EXAMPLES_DIR) -> tuple[dict[str, Any], dict[str, Any]]:
    """Detector_A thresholds and window lengths of the incident example, used for imported projects."""
    c = load_example_config("incident", examples_dir).config
    assert c is not None
    return dict(c["detector_profile"]["detector_a"]), dict(c["run_configuration"])


__all__ = ["RunSource", "example_source", "incident_defaults"]
