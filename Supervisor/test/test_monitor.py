"""Offline checks. These do not import ROS or open hardware."""

from pathlib import Path
import unittest

from rover_supervisor.monitor import SourcePreview, drive_feedback, feedback_state, load_boards


class MonitorTests(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).parents[1] / "rover_supervisor" / "boards.json"
        self.spec = load_boards(path)["drive"]
        self.publisher = [(self.spec["client"], self.spec["type"])]
        self.data = [0.0] * 23
        self.data[10:12] = [1, 1]

    def test_arm_ack_is_unknown_when_stale_or_conflicted(self):
        self.data[22] = 1
        sample = (1.0, drive_feedback(self.data))
        self.assertTrue(feedback_state(self.spec, self.publisher, sample, 1.1)["armed"])
        for peers, now, expected in (
            ([], 1.1, "offline"),
            (self.publisher * 2, 1.1, "unexpected_publishers"),
            ([("/other", self.spec["type"])], 1.1, "unexpected_publishers"),
            (self.publisher, 1.31, "stale"),
        ):
            state = feedback_state(self.spec, peers, sample, now)
            self.assertEqual(state["status"], expected)
            self.assertIsNone(state.get("armed"))

    def test_drive_faults_and_malformed_data(self):
        self.assertTrue(drive_feedback(self.data)["stationary"])
        self.data[11] = 0
        self.data[7] = 4
        report = drive_feedback(self.data)
        self.assertEqual(report["status"], "fault")
        self.assertEqual(report["faults"], ["rear controller offline", "FR motor fault"])
        for data in (self.data[:-1], [float("nan")] + self.data[1:], self.data[:-1] + [2]):
            self.assertEqual(drive_feedback(data)["status"], "invalid")

    def test_switch_needs_new_selected_input_and_never_falls_back(self):
        preview = SourcePreview()
        moving = (0.1, 0, 0, 0, 0, 0)
        preview.receive("manual", moving, 1.0)
        self.assertEqual(preview.status(1.1, 1), "nonzero")
        preview.receive("autonomous", moving, 1.1)
        preview.select("autonomous")
        self.assertEqual(preview.status(1.2, 1), "waiting")
        preview.receive("autonomous", (0,) * 6, 1.3)
        self.assertEqual(preview.status(1.4, 1), "neutral")
        preview.receive("manual", moving, 1.61)
        self.assertEqual(preview.status(1.62, 1), "stale")
        preview.receive("autonomous", (0, 1, 0, 0, 0, 0), 1.7)
        self.assertEqual(preview.status(1.71, 1), "invalid")
        self.assertEqual(preview.status(1.72, 2), "conflict")
        self.assertEqual(preview.status(1.73, 1), "waiting")
