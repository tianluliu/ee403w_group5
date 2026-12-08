import importlib.util
from pathlib import Path
import unittest

from lidar_robot.manual_control import DEADMAN_S, LINK_DEADMAN_S, ManualSession, velocity


def gui_module():
    path = Path(__file__).resolve().parents[2] / "scripts/manual_rover.py"
    spec = importlib.util.spec_from_file_location("manual_rover", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ManualControlTests(unittest.TestCase):
    def setUp(self):
        self.session = ManualSession()

    def send(self, now, key="", arm=False):
        token = self.session.challenge(now)
        return self.session.receive(dict(token=token, key=key, arm=arm, gui_age_ms=0), now)

    def test_directions_use_validated_maximums(self):
        self.assertEqual([velocity(key) for key in "wsad"],
                         [(0.05, 0), (-0.04, 0), (0, 0.4), (0, -0.4)])
        for key in ["x", False, float("nan")]:
            with self.assertRaises(ValueError):
                velocity(key)

    def test_fresh_intent_and_deliberate_authorization(self):
        self.send(1.0, "w")
        self.assertEqual(self.session.command(1.0), (0, 0))
        self.assertEqual(self.send(1.1, arm=True), "prepare")
        self.session.state = "enabled"
        self.send(1.11, "w")
        self.assertEqual(self.session.command(1.12), (0.05, 0))
        self.assertEqual(self.session.command(1.11 + DEADMAN_S + 0.001), (0, 0))
        self.session.stop()
        self.send(1.3, "w")
        self.assertEqual(self.session.command(1.3), (0, 0))

    def test_idle_and_stop_invalidate_buffered_intents(self):
        self.session.state = "enabled"
        self.send(1, "w")
        already_sent = self.session.used
        outstanding = self.session.challenge(1.01)
        idle = {"event": "idle", "token": already_sent}
        self.session.receive(idle, 1.02)
        self.session.receive(dict(token=already_sent, key="w", arm=False, gui_age_ms=0), 1.025)
        self.assertEqual(self.session.command(1.025), (0, 0))
        self.session.receive(dict(token=outstanding, key="w", arm=False, gui_age_ms=0), 1.03)
        self.session.receive(idle, 1.035)
        self.assertEqual(self.session.command(1.035), (0.05, 0))
        token = self.session.challenge(1.04)
        self.session.stop()
        self.assertIsNone(self.session.receive(dict(token=token, key="", arm=True, gui_age_ms=0), 1.05))
        self.assertEqual(self.session.state, "disarmed")
        token = self.session.challenge(1.1)
        self.assertIsNone(self.session.receive(dict(token=token, key="", arm=True, gui_age_ms=0), 1.26))

    def test_aged_reply_cannot_renew_motion_or_preparation(self):
        token = self.session.challenge(10.0)
        self.session.state = "enabled"
        msg = dict(token=token, key="w", arm=False, gui_age_ms=50)
        self.session.receive(msg, 10.03)
        self.assertEqual(self.session.command(10.09), (0.05, 0))
        self.assertEqual(self.session.command(10.105), (0, 0))
        deadline = self.session.deadline
        self.session.receive(msg, 10.11)
        self.assertEqual(self.session.deadline, deadline)
        self.assertFalse(self.session.rejection)
        self.session.stop()
        token = self.session.challenge(10.12)
        late = dict(token=token, key="", arm=True, gui_age_ms=50)
        self.assertIsNone(self.session.receive(late, 10.225))
        self.assertEqual(self.session.state, "disarmed")
        self.assertFalse(self.session.expired(10.225))  # Link only; no authorization.
        aged = self.session.challenge(10.24)
        self.session.receive(dict(token=aged, key="", arm=True, gui_age_ms=0), 10.24 + LINK_DEADMAN_S + .01)
        self.assertIn("expired link challenge", self.session.rejection)

    def test_delayed_reply_holds_stale_motion_without_disarming_session(self):
        self.session.state = "enabled"
        token = self.session.challenge(2.0)
        self.session.receive(dict(token=token, key="w", arm=False, gui_age_ms=0), 2.075)
        self.assertEqual(self.session.command(2.149), (0.05, 0))
        self.assertEqual(self.session.command(2.151), (0, 0))
        self.assertFalse(self.session.expired(2.224))
        old = self.session.challenge(2.14)
        self.session.receive(dict(token=old, key="w", arm=False, gui_age_ms=0), 2.18)
        self.assertEqual(self.session.command(2.18), (0, 0))
        delayed = self.session.challenge(2.19)
        self.session.receive(dict(token=delayed, key="w", arm=False, gui_age_ms=0), 2.38)
        self.assertEqual(self.session.command(2.38), (0, 0))
        self.assertFalse(self.session.expired(2.38))
        self.send(2.40, "w")
        self.assertEqual(self.session.command(2.41), (0.05, 0))
        self.assertTrue(self.session.expired(2.751))

    def test_rotation_and_translation_wait_for_neutral(self):
        self.session.state = "enabled"
        self.send(1.0, "a")
        self.assertEqual(self.session.command(1), (0, 0.4))
        self.send(1.05, "w")
        self.assertEqual(self.session.command(1.05), (0, 0))
        self.send(1.46, "w")
        self.assertEqual(self.session.command(1.46), (0.05, 0))

    def test_gui_held_direction_release_and_focus_loss(self):
        module = gui_module()
        controller = module.Controller.__new__(module.Controller)
        controller.keys = module.HeldDirection()
        controller.held = set()
        controller.release_jobs = {}
        controller.connected = True
        controller.arm = False
        controller.exporting = False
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
