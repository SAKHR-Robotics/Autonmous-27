"""Health and preview decisions. No ROS API, agent lifecycle or actuator outputs."""

import json
import math
from pathlib import Path


def load_boards(path):
    boards = json.loads(Path(path).read_text(encoding="utf-8"))
    if not boards.get("drive", {}).get("enabled"):
        raise ValueError("The physical profile requires drive feedback")
    seen = {"agent": set(), "client": set(), "topic": set()}
    for name, spec in boards.items():
        if not isinstance(spec["enabled"], bool):
            raise ValueError(f"{name}: enabled must be a boolean")
        if not spec["enabled"]:
            continue
        for key, used in seen.items():
            value = spec[key]
            if not isinstance(value, str) or not value or value in used:
                raise ValueError(f"{name}: missing or duplicate {key}")
            if key != "agent" and not value.startswith("/"):
                raise ValueError(f"{name}: {key} must be an absolute ROS name")
            used.add(value)
        if spec["topic"] in ("/drive/arm", "/wheel_cmd", "/cmd_vel", "/supervisor/state"):
            raise ValueError(f"{name}: expected a dedicated feedback topic")
        timeout = spec["timeout_s"]
        if not isinstance(spec["type"], str) or "/msg/" not in spec["type"]:
            raise ValueError(f"{name}: use a ROS message type such as sensor_msgs/msg/Imu")
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError(f"{name}: timeout_s must be positive and finite")
    if boards["drive"]["type"] != "std_msgs/msg/Float32MultiArray":
        raise ValueError("Drive must use the 23- or 24-field Float32MultiArray contract")
    return boards


def drive_feedback(data):
    if (len(data) not in (23, 24) or (len(data) == 24 and data[23] < 0) or not all(map(math.isfinite, data))
            or any(data[i] not in (0, 1) for i in (10, 11, 22))):
        return {"status": "invalid", "armed": None}
    faults = []
    for i, board in enumerate(("front", "rear")):
        if not data[10 + i]:
            faults.append(f"{board} controller offline")
    for i, wheel in enumerate(("FL", "FR", "RL", "RR")):
        if data[6 + i]:
            faults.append(f"{wheel} motor fault")
    return {
        "status": "fault" if faults else "ok",
        "faults": faults,
        "armed": bool(data[22]),
        "stationary": not any(data[:4]) if not faults else None,
    }


def feedback_state(spec, publishers, sample, now):
    """Only credit fresh feedback from a single expected ROS endpoint."""
    if not publishers:
        return {"status": "offline"}
    if publishers != [(spec["client"], spec["type"])]:
        return {"status": "unexpected_publishers"}
    if sample is None:
        return {"status": "waiting"}
    stamp, fields = sample
    if now - stamp > spec["timeout_s"]:
        return {"status": "stale"}
    return fields


class SourcePreview:
    """Simulation-only selection. A switch discards previous input from both sources."""

    def __init__(self):
        self.selected = "manual"
        self.sample = None

    def select(self, source):
        if source not in ("manual", "autonomous"):
            raise ValueError("Unknown control source")
        if source != self.selected:
            self.selected = source
            self.sample = None

    def receive(self, source, components, now):
        if source != self.selected:
            return
        x, y, z, roll, pitch, yaw = components
        if not all(map(math.isfinite, components)) or any((y, z, roll, pitch)):
            status = "invalid"
        else:
            status = "nonzero" if x or yaw else "neutral"
        self.sample = (now, status)

    def status(self, now, publisher_count):
        if publisher_count != 1:
            self.sample = None
            return "conflict" if publisher_count else "offline"
        if self.sample is None:
            return "waiting"
        stamp, status = self.sample
        return "stale" if now - stamp > 0.30 else status
