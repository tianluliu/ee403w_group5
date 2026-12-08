from dataclasses import replace
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch
import zipfile
import zlib

from lidar_robot.config import load_config
from lidar_robot.kinematics import Twist, WheelSpeeds
from lidar_robot.manual_control import ManualSession
from lidar_robot.manual_speed import CHECKS, ManualSpeed
from lidar_robot.map_export import download_map, png_from_pgm, store_map, validate_name
from lidar_robot.recovery_geometry import AxleEnvelope
from lidar_robot.validated_geometry import ValidatedGeometry
from lidar_robot.wheel_feedback import WheelFeedback


ROOT = Path(__file__).resolve().parents[2]
PGM = b"P5\n# resolution in YAML\n3 2\n255\n\x00\xfe\xcd\x05\x0a\xff"
YAML = b"image: demo.pgm\nresolution: 0.05\norigin: [-1.0, 2.0, 0.0]\n"


class ManualSpeedTests(unittest.TestCase):
    def test_draft_gate_and_v5_fallback(self):
        candidate = ROOT / "config/manual_speed_commissioning.json"
        with self.assertRaisesRegex(ValueError, "physical evidence"):
            ManualSpeed.load(candidate)
        with self.assertRaises(ValueError):
            ManualSpeed.load("", commissioning=True)
        speeds = ManualSpeed.load(candidate, commissioning=True)
        self.assertEqual((speeds.forward, speeds.reverse, speeds.angular), (0.075, 0.06, 0.5))
        self.assertEqual(ManualSession().directions["w"], (0.05, 0.0))
        self.assertEqual(ManualSession(speeds).directions["s"], (-0.06, 0.0))
        self.assertGreaterEqual(ManualSession(speeds).neutral_s, 0.55)

    def test_approved_limits_preserve_profile_and_controller_caps(self):
        cfg = load_config(ROOT / "config/robot.toml")
        cfg = replace(cfg, limits=replace(
            cfg.limits, max_linear_mps=0.14, max_angular_rps=0.75))
        old = ValidatedGeometry(AxleEnvelope(-0.06, 0.26, -0.19, 0.19, 0.02), .1, .1, .8, .8)
        approved = dict(drive_control="wheel-feedback-v5", deployment_approved=True, evidence="fixture",
                        forward_mps=.14, reverse_mps=.12, angular_rps=.75, forward_stop_m=.3,
                        reverse_stop_m=.25, left_stop_rad=1.1, right_stop_rad=1.2)
        approved.update({key: True for key in CHECKS})
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "speed.json"
            path.write_text(json.dumps(approved))
            speed = ManualSpeed.load(path)
            with self.assertRaises(ValueError):
                ManualSpeed.load(path, commissioning=True)
            new = speed.apply_stops(old)
            self.assertEqual(old.envelope, new.envelope)
            self.assertEqual(old.forward_stop_m, .1)
            self.assertEqual(new.forward_stop_m, .3)
            approved["reverse_stop_m"] = .01
            path.write_text(json.dumps(approved))
            with self.assertRaises(ValueError):
                ManualSpeed.load(path).apply_stops(old)
        for command, expected in ((Twist(.3, 0), Twist(.14, 0)), (Twist(-.3, 0), Twist(-.12, 0)),
                                  (Twist(0, 1.2), Twist(0, .75))):
            drive = WheelFeedback(cfg, speed=speed).compute(command, WheelSpeeds(0, 0), 0,
                                                            allow_startup_assist=False)
            self.assertEqual(drive.effective, expected)
            self.assertLessEqual(max(abs(drive.left_permille), abs(drive.right_permille)), 500)
        self.assertEqual(WheelFeedback(cfg).forward, .05)

    def test_approved_directional_sweeps_remove_legacy_only_outside_clearance(self):
        geom = ValidatedGeometry(AxleEnvelope(-.06, .26, -.19, .19, .02), .3, .25, 1.1, 1.2)
        directions = ("forward", "backward", "rotate_left", "rotate_right", "stopped", "fallback")
        legacy = {key: {"points": "[[0.6,0.5],[0.6,-0.5],[-0.6,-0.5],[-0.6,0.5]]"}
                  for key in directions}
        padded = geom.hard_stop_polygons(legacy)
        approved = geom.hard_stop_polygons(legacy, retain_legacy=False)
        self.assertEqual(padded["fallback"], approved["fallback"])
        self.assertEqual(padded["stopped"], approved["stopped"])
        forward = json.loads(approved["forward"])
        reverse = json.loads(approved["backward"])
        self.assertAlmostEqual(max(x for x, _ in forward), .58)
        self.assertAlmostEqual(min(x for x, _ in forward), -.08)
        self.assertAlmostEqual(min(x for x, _ in reverse), -.33)
        self.assertAlmostEqual(max(x for x, _ in reverse), .28)
        self.assertAlmostEqual(max(y for _, y in forward), .21)
        self.assertNotEqual(padded["forward"], approved["forward"])



class MapExportTests(unittest.TestCase):
    def test_export_preserves_pixels_metadata_and_unique_folders(self):
        archive = io.BytesIO()
        with zipfile.ZipFile(archive, "w") as package:
            package.writestr("demo.pgm", PGM)
            package.writestr("demo.yaml", YAML)
        with tempfile.TemporaryDirectory() as tmp:
            first = store_map(archive.getvalue(), tmp, "demo")
            second = store_map(archive.getvalue(), tmp, "demo")
            self.assertNotEqual(first, second)
            self.assertEqual((second / "demo.pgm").read_bytes(), PGM)
            self.assertEqual((second / "demo.yaml").read_bytes(), YAML)
            png = (second / "demo.png").read_bytes()
            self.assertEqual(struct.unpack_from(">II", png, 16), (3, 2))
            size = struct.unpack_from(">I", png, 33)[0]
            self.assertEqual(zlib.decompress(png[41:41 + size]), b"\0\x00\xfe\xcd\0\x05\x0a\xff")

    def test_failed_export_leaves_no_destination_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                store_map(b"ssh error", tmp, "demo")
            self.assertEqual(list(Path(tmp).iterdir()), [])
        for name in ("../map", "map name", "$(uname)"):
            with self.assertRaises(ValueError):
                validate_name(name)
        with self.assertRaises(ValueError):
            png_from_pgm(PGM[:-1])

    def test_ssh_export_refusal_never_creates_download_folder(self):
        from subprocess import CompletedProcess

        with tempfile.TemporaryDirectory() as tmp, patch(
            "lidar_robot.map_export.subprocess.run",
            return_value=CompletedProcess([], 1, b"", b"STOP/DISARM was not confirmed"),
        ) as ssh:
            with self.assertRaisesRegex(RuntimeError, "DISARM was not confirmed"):
                download_map("lidarbot.local", tmp, "demo")
            command = ssh.call_args.args[0]
            self.assertIn("robot@lidarbot.local", command)
            self.assertIn("-S", command)
            self.assertEqual(list(Path(tmp).iterdir()), [])
