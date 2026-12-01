"""Exercise the production sketch with fake Uno I/O and the protocol-v1 mock."""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

import _bootstrap
from lidar_robot import protocol
from lidar_robot.clock import FakeClock
from lidar_robot.mock_mcu import MockMotorController


@unittest.skipUnless(shutil.which("c++"), "host C++ compiler unavailable")
class UnoFirmwareTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        scratch = tempfile.TemporaryDirectory()
        cls.addClassCleanup(scratch.cleanup)
        cls.harness = Path(scratch.name) / "uno_harness"
        fixtures = _bootstrap.REPO_ROOT / "tests" / "firmware"
        subprocess.run(
            ["c++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-I", str(fixtures),
             str(fixtures / "uno_harness.cpp"), "-o", str(cls.harness)],
            check=True, capture_output=True, text=True,
        )

    def run_sketch(self, cases):
        result = subprocess.run(
            [str(self.harness)],
            input="".join(f"{now} {capacity} {data.hex()}\n" for now, capacity, data in cases),
            capture_output=True, text=True, check=True, timeout=5,
        )
        return [line.split(" ") for line in result.stdout.splitlines()]

    def test_protocol_and_deadlines_match_mock(self):
        encode = protocol.encode

        def frame(body):
            return b"$%s*%02X\n" % (body, protocol.checksum(body))

        drive = encode("DRV", 42, 500, -500, 250)
        cases = [
            (0, encode("HELLO", 1) + encode("STAT", 2) + drive),
            (1, encode("ARM", 3)),
            (2, drive[:10]),
            (3, drive[10:] + encode("STAT", 4)),
            (252, encode("STAT", 5)),
            (253, encode("STAT", 6)),
            (254, drive + encode("DRV", 7, -501, 1, 250)),
            (255, drive + encode("DRV", "bogus", 1, 1, 250)),
            (256, drive + encode("DRV", 8, 1, 1, 1001)),
            (257, drive + encode("DRV", 9, "+1", 1, 250)),
            (258, encode("DRV", 10, -500, 500, 1000)),
            (300, b"$DRV,12,500,500,100*00\n"),
            (301, b"$" + b"X" * 63 + b"\n"),
            (302, frame(b"ARM,\0" + b"1") + frame(b"DRV,1,,500,250")),
            (757, b""),
            (758, encode("PING", 11) + drive + encode("STAT", 12)),
            (759, encode("DISARM", 13) + encode("STAT", 14)),
            (760, encode("ARM", 15) + drive + encode("STOP", 16)),
            (761, drive + encode("ARM", 17) + encode("STAT", 18)),
            (762, encode("PING", 19, "x" * 51)),
            (763, encode("PING", 20).replace(b"\n", b"\r\n")),
            (764, b"$unfinished" + encode("BOGUS", 65535)),
            (765, encode("ENC", 21) + encode("ENC", 22)),
            (766, encode("ENC", 23, "unexpected")),
        ]
        clock = FakeClock()
        mock = MockMotorController(clock, caps=3, fw_id="uno-1.1", max_duty_permille=500)
        mock.encoder_counts = (4, -4)  # injected phase sequence in the C++ harness
        rows = self.run_sketch([(now, 7, data) for now, data in cases])
        self.assertEqual(len(rows), len(cases))
        previous = 0
        for (now, data), (reply, left_pwm, right_pwm, left_dir, right_dir) in zip(cases, rows):
            with self.subTest(now=now, data=data):
                clock.advance(now - previous)
                previous = now
                self.assertEqual(bytes.fromhex(reply), mock.feed(data))
                for duty, pwm, direction in zip(mock.outputs, (left_pwm, right_pwm),
                                                (left_dir, right_dir)):
                    self.assertEqual(int(pwm), max(0, abs(duty) * 256 // 1000 - 1))
                    if duty:
                        self.assertEqual(int(direction), int(duty < 0))

    def test_watchdog_runs_when_transmit_buffer_is_full(self):
        encode = protocol.encode
        rows = self.run_sketch([
            (0, 63, encode("ARM", 1)),
            (1, 0, encode("DRV", 2, 500, -500, 1000)),
            (501, 0, b""),
            (502, 63, encode("STAT", 3)),
        ])
        self.assertEqual(rows[1][1:3], ["127", "127"])
        self.assertEqual(rows[2][1:3], ["0", "0"])
        self.assertEqual(bytes.fromhex(rows[3][0]), encode("ACK", 2, "ARMED") +
                         encode("STAT", 3, "DISARMED", 0, 0, 0, "LINK_TIMEOUT", 502))
