from importlib.util import module_from_spec, spec_from_file_location
import json
from pathlib import Path
import signal
import subprocess
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import _bootstrap

SPEC = spec_from_file_location("calibrate_physical", _bootstrap.REPO_ROOT / "scripts/calibrate_physical.py")
CAL = module_from_spec(SPEC)
SPEC.loader.exec_module(CAL)


class CalibrationUtilitiesTests(unittest.TestCase):
    def test_pulse_validation_rejects_a_327_ms_command_gap(self):
        active = [(stamp, stamp, 0.05, 0) for stamp in range(0, 401_000_000, 50_000_000)]
        delayed = [(stamp, stamp, 0.05, 0) for stamp in range(727_000_000, 978_000_000, 50_000_000)]
        with self.assertRaisesRegex(ValueError, "150 ms"):
            CAL.verify_upstream_pulse(active + delayed + [(1_000_000_000,) * 2 + (0, 0)],
                                      "forward", 0.05, 1.0)

    def test_pulse_validation_accepts_a_complete_pulse(self):
        active = [(stamp, stamp, 0, -0.08) for stamp in range(0, 1_000_000_000, 50_000_000)]
        CAL.verify_upstream_pulse(active + [(1_000_000_000,) * 2 + (0, 0)], "right", 0.08, 1.0)
        with self.assertRaisesRegex(ValueError, "incomplete"):
            CAL.verify_upstream_pulse(active, "right", 0.08, 1.0)

    def test_assist_must_give_way_to_sustained_paired_motion(self):
        drive = [
            {"trace_stamp_ns": 130_000_000, "startup_assist_applied": True,
             "acknowledged_wire_duty": [104, -104]},
            {"trace_stamp_ns": 360_000_000, "startup_assist_applied": False,
             "acknowledged_wire_duty": [43, -48]},
        ]
        rows = [
            {"encoder_stamp_ns": t * 1_000_000,
             "odometry": {"left_mps": 0.014, "right_mps": -0.013,
                          "linear_mps": 0.0005, "angular_rps": -0.15 if t < 360 else -0.077}}
            for t in range(140, 991, 30)
        ]

        def paired(row):
            return row["odometry"]["right_mps"] < -0.003

        result = CAL.verify_post_assist(drive, rows, 1_000_000_000, paired)
        self.assertEqual(result["ordinary_wire_duties"], [(43, -48)])
        self.assertEqual(result["assist_peak_abs_angular_rad_s"], 0.15)
        self.assertEqual(result["peak_abs_angular_rad_s_on_ordinary_duty"], 0.077)
        self.assertEqual(result["paired_samples"], result["late_samples"])
        for row in rows[16:22]:
            row["odometry"]["right_mps"] = 0
        with self.assertRaisesRegex(ValueError, "did not sustain motion"):
            CAL.verify_post_assist(drive, rows, 1_000_000_000, paired)
        for row in rows[16:22]:
            row["odometry"]["right_mps"] = -0.013
        for row in rows[-4:]:
            row["odometry"]["right_mps"] = 0
        with self.assertRaisesRegex(ValueError, "did not sustain motion"):
            CAL.verify_post_assist(drive, rows, 1_000_000_000, paired)

    def test_draft_retains_pure_axis_receipts_and_requires_new_curves(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            files = []
            trials = [(axis, speed, "wheel-feedback-v4") for axis, speed in CAL.TOP_SPEED.items()]
            trials.extend((axis, speed, "wheel-feedback-v3" if axis in ("left", "right")
                           else "wheel-feedback-v4") for _, axis, speed in CAL.LOW_SPEED_TRIALS)
            for i, (axis, speed, control) in enumerate(trials):
                path = root / f"trial-{i}.json"
                path.write_text(json.dumps({"direction": axis, "requested_speed": speed,
                                            "drive_control": control, "stop_confirmed": True,
                                            "stopping_distance_m": 0.003, "stopping_yaw_rad": 0.004}))
                files.append(path)
            output = root / "draft.json"
            with self.assertRaisesRegex(ValueError, "two governed forward-curve receipts"):
                CAL.draft_profile(output, files)
            for sign in (-1, 1):
                path = root / f"curve-{sign}.json"
                path.write_text(json.dumps({"direction": "forward", "requested_speed": CAL.CURVE_SPEED,
                                            "drive_control": "wheel-feedback-v5", "stop_confirmed": True,
                                            "requested_yaw_rad_s": sign * CAL.CURVE_YAW,
                                            "routed_yaw_rad_s": sign * 0.086,
                                            "stopping_distance_m": 0.003, "stopping_yaw_rad": 0.004}))
                files.append(path)
            with patch("builtins.input", side_effect=["-0.06", "0.26", "-0.19", "0.19", "0.02", *["0.01"] * 4]):
                CAL.draft_profile(output, files)
            draft = json.loads(output.read_text())
            self.assertEqual(draft["drive_control"], "wheel-feedback-v5")
            self.assertFalse(draft["deployment_approved"])
            self.assertIn("trial-4.json", draft["evidence"])
            bad = json.loads(files[-1].read_text())
            bad["drive_control"] = "wheel-feedback-v4"
            files[-1].write_text(json.dumps(bad))
            with self.assertRaisesRegex(ValueError, "retained v4 pure axes"):
                CAL.draft_profile(root / "invalid.json", files)

    def test_curve_requires_observable_projection_before_collision_monitor(self):
        for yaw in (-0.164, 0.164):
            governed = 0.086 if yaw > 0 else -0.086
            upstream = [(t, t, 0.035, yaw) for t in range(0, 1_000_000_000, 50_000_000)]
            CAL.verify_upstream_pulse(upstream + [(1_000_000_000,) * 2 + (0, 0)],
                                      "forward", 0.035, 1.0, yaw=yaw)
            rows = [(t, s, x, governed) for t, s, x, _ in upstream]
            topics = {CAL.RAW_SMOOTHER: upstream, "/cmd_vel_smoothed": rows, "/cmd_vel": rows}
            self.assertEqual(CAL.verify_curve(topics, 0.035, yaw), governed)
            topics["/cmd_vel"] = upstream
            with self.assertRaisesRegex(ValueError, "final command unchanged"):
                CAL.verify_curve(topics, 0.035, yaw)

    def test_recorder_sends_term_and_requires_metadata(self):
        with TemporaryDirectory() as directory, patch.object(CAL.os, "killpg") as send:
            recorder = CAL.Recorder(Path(directory))
            recorder.process = Mock(pid=456)
            recorder.process.poll.return_value = None
            recorder.process.wait.return_value = 0
            with self.assertRaisesRegex(RuntimeError, "did not seal"):
                recorder.finish()
            recorder.bag.mkdir()
            (recorder.bag / "metadata.yaml").touch()
            send.reset_mock()
            recorder.finish()
            send.assert_called_once_with(456, signal.SIGTERM)
            recorder.process.wait.assert_called_with(timeout=8)

    def test_recorder_escalates_and_rejects_if_term_does_not_finish(self):
        with TemporaryDirectory() as directory, patch.object(CAL.os, "killpg") as send:
            recorder = CAL.Recorder(Path(directory))
            recorder.process = Mock(pid=456)
            recorder.process.poll.return_value = None
            recorder.process.wait.side_effect = [subprocess.TimeoutExpired("ros2", 8), -9]
            with self.assertRaisesRegex(RuntimeError, "shutdown deadline"):
                recorder.finish()
            self.assertEqual([entry.args[1] for entry in send.call_args_list], [signal.SIGTERM, signal.SIGKILL])

    def test_canceled_runs_never_get_a_receipt_used_for_resume(self):
        with TemporaryDirectory() as directory, patch.object(CAL, "command_pulse", side_effect=KeyboardInterrupt):
            path = Path(directory)
            with self.assertRaises(KeyboardInterrupt):
                CAL.batch(path, ["turn:right:0.08"], 1.0, "wheel-feedback-v5", False)
            self.assertEqual(len(list(path.glob("*/failure.json"))), 1)
            self.assertEqual(len(list(path.glob("*/result.json"))), 0)
