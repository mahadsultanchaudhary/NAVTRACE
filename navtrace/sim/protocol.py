"""Worker-to-main message protocol (enveloped messages over bounded multiprocessing queues).

Every message is a dict: type, run_id, seq (per type, from 0), step, payload.
Step_Index: state k is after k steps; control row k is applied at state k and produces state k+1;
a telemetry row k and a checkpoint k describe state k.
"""
from __future__ import annotations

TELEMETRY = "TELEMETRY"
CHECKPOINT = "STATE_CHECKPOINT"
CONTROL = "CONTROL_INPUT"
STATUS = "RUN_STATUS"
EXIT = "WORKER_EXIT"
MESSAGE_TYPES = (TELEMETRY, CHECKPOINT, CONTROL, STATUS, EXIT)

# Queue bounds in messages (configurable placeholders accepted at Checkpoint 4, still marked pending).
QUEUE_BOUNDS = {TELEMETRY: 500, CHECKPOINT: 64, CONTROL: 4096, STATUS: 64, EXIT: 1}
DROPPABLE = frozenset({TELEMETRY})   # when full, the newest message is dropped and a Gap is recorded
TELEMETRY_EVERY_STEPS = 10           # 50 Hz at the 0.002 s example timestep
CHECKPOINT_EVERY_STEPS = 500         # 1.0 s of simulated time at the example timestep
COMMAND_POLL_EVERY_STEPS = 10

# Commands (main to worker).
CMD_STOP = "STOP"
CMD_PAUSE = "PAUSE"
CMD_RESUME = "RESUME"

# Final reasons reported in RUN_STATUS before WORKER_EXIT.
FINAL_COMPLETED = "completed"
FINAL_LIMIT = "limit_reached"
FINAL_STOPPED = "stopped"


def envelope(kind: str, run_id: str, seq: int, step: int, payload: object) -> dict:
    return {"type": kind, "run_id": run_id, "seq": seq, "step": step, "payload": payload}
