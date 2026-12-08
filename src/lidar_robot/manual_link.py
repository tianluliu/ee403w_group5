"""Background SSH transport for the manual controller. Tk stays on its own thread."""

import json
import math
import os
from pathlib import Path
import queue
import select
import subprocess
import threading
import time

from .manual_control import GUI_PROOF_S, LINK_DEADMAN_S


REMOTE_RELAY = "python3 ~/ee403w_hardware_feedback/scripts/manual_rover.py --relay"


class ManualLink:
    def __init__(self, host):
        self.host = host
        self.status = None
        self.connected = False
        self.closed = False
        self.reason = ""
        self.notice = ""
        self.proof = (0.0, "")
        self.events = queue.SimpleQueue()
        self.arm = False
        threading.Thread(target=self._run, daemon=True).start()

    def update(self, now, key):
        self.proof = now, key

    def request(self, event):
        if not self.closed:
            self.events.put(event)

    def _run(self):
        process = None
        try:
            process = subprocess.Popen(
                ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                 "-o", "ClearAllForwardings=yes", "-o", "ServerAliveInterval=2",
                 "-o", "ServerAliveCountMax=1", "-S", str(Path.home() / ".ssh/ee403w-%C"),
                 f"robot@{self.host}", REMOTE_RELAY],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self._stream(process)
        except (OSError, ValueError, KeyError) as exc:
            self.reason = f"SSH transport or relay error: {exc}"
        finally:
            self.connected = False
            self.closed = True
            if process:
                process.stdin.close()
                try:
                    process.wait(timeout=0.3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
                process.stdout.close()
                process.stderr.close()

    def _stream(self, process):
        stream, errors, output = (pipe.fileno() for pipe in (process.stdout, process.stderr, process.stdin))
        for fd in (stream, errors, output):
            os.set_blocking(fd, False)
        began = time.monotonic()
        challenge_at = began
        buffer = b""
        error = ""
        fault_sent = False
        last_challenge = last_reply = 0
        sinks = [stream, errors]

        def send(frame):
            line = (json.dumps(frame, separators=(",", ":")) + "\n").encode()
            if os.write(output, line) != len(line):
                raise OSError("SSH command pipe partial write")

        while True:
            readable, _, _ = select.select(sinks, [], [], 0.008)
            now = time.monotonic()
            event = None
            while not self.events.empty():
                event = self.events.get()
                if event in ("operator_disconnect", "gui_closed"):
                    self.reason = "Operator disconnected" if event == "operator_disconnect" else "GUI closed"
                    if self.connected:
                        send({"event": event})
                    return
                if event == "arm":
                    self.arm = True
                    fault_sent = False
                elif event == "idle":
                    send({"event": "idle", "token": last_reply})
                elif event != "gui_deadline" or not fault_sent:
                    if event == "gui_deadline":
                        fault_sent = True
                    self.arm = False
                    send({"event": event})
            proof_at, _ = self.proof
            proof_age = now - proof_at
            active = self.arm or (self.status or {}).get("state") in ("enabled", "preparing")
            if active and self.connected and not fault_sent:
                if proof_age >= GUI_PROOF_S:
                    self.arm = False
                    fault_sent = True
                    self.notice = f"Mac GUI event-loop delay ({proof_age * 1000:.0f} ms). Enable again."
                    send({"event": "gui_deadline"})
                elif stream not in readable and now - challenge_at >= LINK_DEADMAN_S:
                    self.arm = False
                    fault_sent = True
                    self.notice = "No challenge from Pi for 350 ms. Enable again once the link is responsive."
                    send({"event": "ssh_deadline"})
            if not self.connected and now - began > 8:
                self.reason = f"SSH startup timed out. {error}"
                return

            if errors in readable:
                data = os.read(errors, 4096)
                if data:
                    error = (error + data.decode(errors="replace"))[-1024:].strip()
                else:
                    sinks.remove(errors)
            if stream not in readable:
                continue
            data = os.read(stream, 8192)
            if not data:
                code = process.poll()
                self.reason = f"SSH stream ended (exit {code}): {error}" if error else "SSH stream ended (remote EOF)"
                return
            buffer += data
            if len(buffer) > 16384:
                raise ValueError("telemetry framing buffer overflow")

            token = None
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                packet = json.loads(line)
                if "status" in packet:
                    self.status = packet["status"]
                if "token" in packet:
                    token = max(token or 0, packet["token"])
            if token is None or token <= last_challenge:
                continue

            last_challenge = token
            self.connected = True
            challenge_at = time.monotonic()
            proof_at, key = self.proof
            age_ms = math.ceil((time.monotonic() - proof_at) * 1000)
            if 0 <= age_ms < GUI_PROOF_S * 1000:
                status = self.status or {}
                send({"token": token, "key": key if status.get("state") == "enabled" and not fault_sent else "",
                      "arm": self.arm and status.get("state") == "disarmed", "gui_age_ms": age_ms})
                last_reply = token
                self.arm = False
