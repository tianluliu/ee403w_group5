import importlib.util
from pathlib import Path
import unittest

from lidar_robot.manual_control import DEADMAN_S, ManualSession, velocity


def gui_module():
    path = Path(__file__).resolve().parents[2] / "scripts/manual_rover.py"
    spec = importlib.util.spec_from_file_location("manual_rover", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ManualControlTests(unittest.TestCase):
    def setUp(self):
        self.session = ManualSession()

    def send(self, now, key="", level=0, arm=False):
        token = self.session.challenge(now)
        return self.session.receive(dict(token=token, key=key, level=level, arm=arm, gui_age_ms=0), now)

    def test_directions_and_validated_speed_choices(self):
        self.assertEqual([velocity(key, 0) for key in "wsad"],
                         [(0.025, 0), (-0.020, 0), (0, 0.08), (0, -0.08)])
        self.assertEqual([velocity(key, 1) for key in "wsad"],
                         [(0.05, 0), (-0.04, 0), (0, 0.4), (0, -0.4)])
        for key, speed in [("w", 2), ("x", 0), ("w", False), ("w", float("nan"))]:
            with self.assertRaises(ValueError):
                velocity(key, speed)

    def test_fresh_intent_and_deliberate_authorization(self):
        self.send(1.0, "w")
        self.assertEqual(self.session.command(1.0), (0, 0))
        self.assertEqual(self.send(1.1, arm=True), "prepare")
        self.session.state = "enabled"
        self.send(1.11, "w")
        self.assertEqual(self.session.command(1.12), (0.025, 0))
        self.assertEqual(self.session.command(1.11 + DEADMAN_S + 0.001), (0, 0))
        self.session.stop()
        self.send(1.3, "w")
        self.assertEqual(self.session.command(1.3), (0, 0))

    def test_idle_and_stop_invalidate_buffered_intents(self):
        self.session.state = "enabled"
        self.send(1, "w")
        token = self.session.challenge(1.01)
        self.session.receive({"event": "idle"}, 1.02)
        self.session.receive(dict(token=token, key="w", level=1, arm=False, gui_age_ms=0), 1.03)
        self.assertEqual(self.session.command(1.03), (0, 0))
        token = self.session.challenge(1.04)
        self.session.stop()
        self.assertIsNone(self.session.receive(dict(token=token, key="", level=0, arm=True, gui_age_ms=0), 1.05))
        self.assertEqual(self.session.state, "disarmed")
        token = self.session.challenge(1.1)
        self.assertIsNone(self.session.receive(dict(token=token, key="", level=0, arm=True, gui_age_ms=0), 1.26))

    def test_aged_reply_cannot_renew_motion_or_preparation(self):
        token = self.session.challenge(10.0)
        self.session.state = "enabled"
        msg = dict(token=token, key="w", level=1, arm=False, gui_age_ms=50)
        self.session.receive(msg, 10.03)
        self.assertEqual(self.session.command(10.09), (0.05, 0))
        self.assertEqual(self.session.command(10.105), (0, 0))
        self.session.receive(msg, 10.11)
        self.assertIn("out-of-order", self.session.rejection)
        self.session.stop()
        token = self.session.challenge(10.12)
        late = dict(token=token, key="", level=1, arm=True, gui_age_ms=50)
        self.assertIsNone(self.session.receive(late, 10.225))
        self.assertIn("expired challenge", self.session.rejection)
        self.assertEqual(self.session.state, "disarmed")

    def test_rotation_and_translation_wait_for_neutral(self):
        self.session.state = "enabled"
        self.send(1.0, "a", 1)
        self.assertEqual(self.session.command(1), (0, 0.4))
        self.send(1.05, "w")
        self.assertEqual(self.session.command(1.05), (0, 0))
        self.send(1.46, "w")
        self.assertEqual(self.session.command(1.46), (0.025, 0))

    def test_gui_held_direction_release_and_focus_loss(self):
        module = gui_module()
        controller = module.Controller.__new__(module.Controller)
        controller.keys = module.HeldDirection()
        controller.held = set()
        controller.release_jobs = {}
        controller.connected = True
        controller.arm = False
        controller.state = "enabled"
        controller.window = type("Window", (), {"focus_displayof": lambda _: None})()
        messages = []
        controller._write = messages.append
        controller.press("w")
        self.assertEqual(controller.keys.key, "w")
        controller.release("w", immediate=True)
        self.assertEqual(controller.keys.key, "")
        self.assertEqual(messages[-1], {"event": "idle"})
        controller.press("s")
        controller.press("a")
        self.assertEqual(controller.keys.key, "")
        controller.release("a", immediate=True)
        self.assertEqual(controller.keys.key, "s")
        controller.check_focus()
        self.assertEqual(controller.keys.key, "")
        self.assertEqual(controller.state, "disarmed")
        self.assertEqual(messages[-1], {"event": "focus_loss"})
