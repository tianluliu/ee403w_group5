#!/usr/bin/env python3
"""Mac Tk controller and a stdio relay for the authenticated Pi SSH session."""

import argparse
import os
from pathlib import Path
import re
import queue
import select
import socket
import subprocess
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from lidar_robot.manual_control import GUI_PROOF_S, KEYS, SOCKET_PATH  # noqa: E402
from lidar_robot.manual_link import ManualLink  # noqa: E402
from lidar_robot.map_export import (  # noqa: E402
    DEFAULT_DESTINATION, default_name, download_map, save_remote, validate_name,
)


def relay():
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as peer:
        peer.connect(str(SOCKET_PATH))
        local = peer.fileno()
        for fd in (0, 1, local):
            os.set_blocking(fd, False)
        destinations = {0: local, local: 1}
        buffers = {1: b"", local: b""}
        eof = False
        # One stalled output cannot block the opposite direction. Keep
        # only bounded queues and drop the local connection on SSH EOF.
        while True:
            if eof and not buffers[local]:
                return
            sources = [fd for fd, dest in destinations.items()
                       if len(buffers[dest]) < 4096 and (fd != 0 or not eof)]
            readable, writable, _ = select.select(sources, [fd for fd in buffers if buffers[fd]], [])
            for fd in readable:
                data = os.read(fd, 1024)
                if not data:
                    if fd == local:
                        return
                    eof = True
                else:
                    buffers[destinations[fd]] += data
            for fd in writable:
                buffers[fd] = buffers[fd][os.write(fd, buffers[fd]):]


class HeldDirection:
    """Latch one held direction; losing focus always discards the hold."""

    def __init__(self):
        self.active = set()

    def press(self, key):
        if key in KEYS:
            self.active.add(key)

    def release(self, key):
        self.active.discard(key)

    def clear(self):
        self.active.clear()

    @property
    def key(self):
        return next(iter(self.active)) if len(self.active) == 1 else ""


class Controller:
    def __init__(self, window, tk, ttk):
        self.window = window
        self.tk = tk
        self.transport = None
        self.last_ui = time.monotonic()
        self.last_status = None
        self.last_notice = ""
        self.arm = False
        self.state = "disarmed"
        self.keys = HeldDirection()
        self.release_jobs = {}
        self.held = set()
        self.connected = False
        self.last_note = ""
        self.note = tk.StringVar()
        self.host = tk.StringVar(value="lidarbot.local")
        self.link = tk.StringVar(value="Disconnected")
        self.mode = tk.StringVar(value="Rover mode unknown")
        self.telemetry = tk.StringVar(value="Motor status unknown")
        self.warning = tk.StringVar()
        self.map_name = tk.StringVar(value=default_name())
        self.destination = tk.StringVar(value=str(DEFAULT_DESTINATION))
        self.export_status = tk.StringVar()
        self.export_result = queue.SimpleQueue()
        self.exporting = False
        self.saved_folder = None
        window.title("EE403W Rover Controller")
        window.minsize(510, 410)
        panel = ttk.Frame(window, padding=14)
        panel.pack(fill="both", expand=True)
        panel.columnconfigure(1, weight=1)
        ttk.Label(panel, text="Rover").grid(row=0, column=0, sticky="w", padx=(0, 8))
        self.address = ttk.Entry(panel, textvariable=self.host)
        self.address.grid(row=0, column=1, sticky="ew")
        ttk.Button(panel, text="Connect", command=self.connect).grid(row=0, column=2)
        ttk.Button(panel, text="Disconnect", command=self.disconnect).grid(row=0, column=3)
        ttk.Label(panel, textvariable=self.link).grid(row=1, column=0, columnspan=4, sticky="w", pady=5)
        ttk.Button(panel, text="Enable motors", command=self.enable).grid(row=2, column=0, columnspan=2, sticky="w")
        self.mode_label = ttk.Label(panel, textvariable=self.mode)
        self.mode_label.grid(row=2, column=2, columnspan=2, sticky="e")
        keypad = ttk.Frame(panel, padding=(0, 10))
        keypad.grid(row=3, column=0, columnspan=4)
        for key, label, row, col in (("w", "W  Forward", 0, 1), ("s", "S  Reverse", 1, 1),
                                     ("a", "A  Left", 1, 0), ("d", "D  Right", 1, 2)):
            button = ttk.Button(keypad, text=label, width=13, takefocus=False)
            button.grid(row=row, column=col, padx=3, pady=2)
            button.bind("<ButtonPress-1>", lambda event, k=key: self.press(k))
            button.bind("<ButtonRelease-1>", lambda event, k=key: self.release(k, immediate=True))
            button.bind("<Leave>", lambda event, k=key: self.release(k, immediate=True))
        stop = tk.Button(panel, text="STOP / DISARM   [Space]", command=self.emergency,
                         foreground="#991b1b", font=("TkDefaultFont", 16, "bold"))
        stop.grid(row=4, column=0, columnspan=4, sticky="ew")
        ttk.Label(panel, textvariable=self.telemetry, justify="left").grid(
            row=5, column=0, columnspan=4, sticky="w", pady=(8, 2))
        ttk.Label(panel, textvariable=self.warning, foreground="#991b1b", wraplength=470).grid(
            row=6, column=0, columnspan=4, sticky="w")
        ttk.Label(panel, textvariable=self.note, wraplength=470).grid(
            row=7, column=0, columnspan=4, sticky="w", pady=(8, 0))
        ttk.Separator(panel).grid(row=8, column=0, columnspan=4, sticky="ew", pady=10)
        ttk.Label(panel, text="Map filename").grid(row=9, column=0, sticky="w")
        self.map_field = ttk.Entry(panel, textvariable=self.map_name)
        self.map_field.grid(row=9, column=1, sticky="ew", padx=5)
        ttk.Button(panel, text="Save & Download Map", command=self.save_map).grid(row=9, column=2, columnspan=2)
        ttk.Label(panel, text="Destination").grid(row=10, column=0, sticky="w")
        self.destination_field = ttk.Entry(panel, textvariable=self.destination)
        self.destination_field.grid(row=10, column=1, sticky="ew", padx=5)
        ttk.Button(panel, text="Choose…", command=self.choose_folder).grid(row=10, column=2)
        self.open_folder_button = ttk.Button(panel, text="Open Map Folder", command=self.open_folder, state="disabled")
        self.open_folder_button.grid(row=10, column=3)
        ttk.Label(panel, textvariable=self.export_status, wraplength=480).grid(
            row=11, column=0, columnspan=4, sticky="w", pady=5)
        window.bind("<KeyPress>", self.key_press)
        window.bind("<KeyRelease>", self.key_release)
        window.bind("<FocusOut>", lambda _: window.after_idle(self.check_focus))
        window.bind("<Deactivate>", lambda event: self.emergency("focus_loss") if event.widget is window else None)
        window.bind("<Unmap>", lambda event: self.emergency("focus_loss") if event.widget is window else None)
        window.protocol("WM_DELETE_WINDOW", self.close)
        window.after(20, self.poll)

    def add_log(self, message):
        if not message or message == self.last_note:
            return
        self.last_note = message
        self.note.set(message)

    def connect(self):
        if self.transport and not self.transport.closed:
            return
        host = self.host.get().strip()
        if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9.-]{0,252}", host):
            self.add_log("Enter a hostname or an IPv4 address.")
            return
        self.transport = ManualLink(host)
        self.last_status = None
        self.last_notice = ""
        self.link.set("Connecting over SSH…")
        self.mode.set("Rover mode unknown")
        self.window.focus_set()

    def _write(self, data):
        if self.transport:
            self.transport.update(time.monotonic(), "")
            self.transport.request(data["event"])

    def _clear_control(self):
        self.keys.clear()
        self.arm = False
        self.state = "disarmed"

    def disconnect(self):
        self._clear_control()
        self.connected = False
        if self.transport:
            self._write({"event": "operator_disconnect"})
        self.link.set("Disconnecting…")

    def enable(self):
        self.window.focus_set()
        if self.exporting:
            self.add_log("Map export in progress. Enable motors after it finishes.")
            return
        if self.connected and self.state == "disarmed" and not self.held and not self.arm:
            self.arm = True
            self._write({"event": "arm"})
        else:
            self.add_log("Connect and release all directions before enabling.")

    def emergency(self, reason="stop"):
        self._clear_control()
        if self.connected:
            self._write({"event": reason})

    def close(self):
        self._clear_control()
        if self.transport:
            self._write({"event": "gui_closed"})
        self.window.after(150, self.window.destroy)

    def check_focus(self):
        if self.window.focus_displayof() is None:
            self.held.clear()
            if self.keys.active or self.arm or self.state != "disarmed":
                self.emergency("focus_loss")

    def press(self, key):
        if key in self.release_jobs:
            self.window.after_cancel(self.release_jobs.pop(key))
        if key not in self.held and self.connected and self.state == "enabled" and not self.exporting:
            self.keys.press(key)
        self.held.add(key)

    def release(self, key, *, immediate=False):
        if key in self.release_jobs:
            self.window.after_cancel(self.release_jobs.pop(key))

        def released():
            self.release_jobs.pop(key, None)
            self.held.discard(key)
            if key in self.keys.active:
                self.keys.release(key)
                self._write({"event": "idle"})

        if immediate:
            released()
        else:
            # Some Tk backends deliver a release/press pair for autorepeat.
            self.release_jobs[key] = self.window.after(15, released)

    def key_press(self, event):
        key = event.keysym.lower()
        if key == "space":
            typing = self.state == "disarmed" and event.widget in (self.map_field, self.destination_field)
            self.emergency()
            return None if typing else "break"
        if key == "escape":
            self.close()
            return "break"
        if key in KEYS and event.widget not in (self.address, self.map_field, self.destination_field):
            self.press(key)
            return "break"
        return None

    def key_release(self, event):
        key = event.keysym.lower()
        if key in KEYS:
            self.release(key)
            return None if event.widget in (self.address, self.map_field, self.destination_field) else "break"
        return None

    def choose_folder(self):
        from tkinter import filedialog
        folder = filedialog.askdirectory(parent=self.window)
        if folder:
            self.destination.set(folder)

    def save_map(self):
        if self.exporting:
            return
        try:
            name = validate_name(self.map_name.get().strip())
            host = self.host.get().strip()
            directory = self.destination.get().strip()
            if not directory:
                raise ValueError("Choose a map destination.")
        except ValueError as exc:
            self.export_status.set(str(exc))
            return
        self.exporting = True
        self.emergency()
        self.export_status.set("Confirming DISARM and saving the live map…")

        def work():
            try:
                self.export_result.put((True, download_map(host, directory, name)))
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
                self.export_result.put((False, str(exc)))

        threading.Thread(target=work, daemon=True).start()

    def open_folder(self):
        if self.saved_folder is not None:
            subprocess.Popen(["open", str(self.saved_folder)])

    def _poll_export(self):
        try:
            success, result = self.export_result.get_nowait()
        except queue.Empty:
            return
        self.exporting = False
        if success:
            self.saved_folder = result
            self.open_folder_button.configure(state="normal")
            self.export_status.set(f"Saved PGM, YAML and PNG to {result}")
            self.map_name.set(default_name())
        else:
            self.export_status.set(f"Export failed: {result}")

    def _update_status(self, status):
        if status["state"] != "enabled":
            self.keys.clear()
        self.state = status["state"]
        self.arm = False
        linear, angular = status["command"]
        safe_v, safe_w = status["safe_command"]
        self.telemetry.set(f"Uno {status['mcu']}  |  Session {self.state}\n"
                           f"Command {linear:+.3f} m/s  {angular:+.2f} rad/s\n"
                           f"Collision output {safe_v:+.3f} m/s  {safe_w:+.2f} rad/s  |  {status['collision']}")
        mode = status.get("manual_mode")
        self.mode.set({
            "supervised": "SUPERVISED · OBSTACLE WARNINGS ONLY",
            "protected": "COLLISION PROTECTED",
        }.get(mode, "Rover mode unknown"))
        self.mode_label.configure(foreground="#991b1b" if mode == "supervised" else "")
        warnings = (status["fault"], status["blocker"], status["power"], status.get("advisory", ""))
        self.warning.set("  ".join(dict.fromkeys(item for item in warnings if item and item != "OK")))
        self.add_log(status["note"])

    def poll(self):
        now = time.monotonic()
        link = self.transport
        if link:
            if now - self.last_ui >= GUI_PROOF_S and (self.state != "disarmed" or self.arm):
                self.emergency("gui_deadline")
            if link.closed:
                self.add_log(link.reason)
                self._clear_control()
                self.connected = False
                self.transport = None
                self.link.set("Disconnected · click Connect")
                self.mode.set("Rover mode unknown")
                self.telemetry.set("Motor status unknown. Check Pi STOP/DISARM confirmation.")
            elif link.connected:
                self.connected = True
                self.link.set("Connected over SSH")
                if link.notice != self.last_notice:
                    self.last_notice = link.notice
                    self.add_log(link.notice)
                    self._clear_control()
                status = link.status
                if status is not None and status is not self.last_status:
                    self.last_status = status
                    self._update_status(status)
                self.check_focus()
            if not link.closed:
                link.update(now, self.keys.key if self.connected else "")
        self.last_ui = now
        self._poll_export()
        self.window.after(20, self.poll)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--relay", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--export-map", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.relay:
        relay()
        return
    if args.export_map:
        try:
            save_remote(args.export_map)
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
            parser.exit(1, f"{exc}\n")
        return
    import tkinter as tk
    from tkinter import ttk
    window = tk.Tk()
    Controller(window, tk, ttk)
    window.mainloop()


if __name__ == "__main__":
    main()
