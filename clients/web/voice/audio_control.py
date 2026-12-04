"""Bounded PipeWire output control, run as the audio-session user, never root.

Only the TLS proxy calls this adapter; nothing runs in a motor/control thread.
Selecting a sink changes the system default, not explicitly pinned ALSA streams.
"""

import json
import math
import os
import re
import subprocess
import threading


class PipeWireAudio:
    def __init__(self):
        self.lock = threading.Lock()

    def _run(self, *args):
        env = dict(os.environ, LC_ALL="C", XDG_RUNTIME_DIR=f"/run/user/{os.geteuid()}")
        try:
            return subprocess.run(list(args), check=True, capture_output=True, text=True, timeout=2, env=env).stdout
        except (OSError, subprocess.SubprocessError, UnicodeError) as error:
            raise RuntimeError("audio_unavailable") from error

    def _snapshot(self):
        try:
            objects = json.loads(self._run("/usr/bin/pw-dump"))
            devices, default = [], None
            for obj in objects:
                if (
                    obj.get("type") == "PipeWire:Interface:Metadata"
                    and obj.get("props", {}).get("metadata.name") == "default"
                ):
                    for entry in obj.get("metadata", []):
                        if entry.get("key") == "default.audio.sink":
                            value = entry.get("value", {})
                            if isinstance(value, str):
                                value = json.loads(value)
                            default = value.get("name")
                props = obj.get("info", {}).get("props", {})
                if obj.get("type") != "PipeWire:Interface:Node" or props.get("media.class") != "Audio/Sink":
                    continue
                name, serial, node_id = props.get("node.name"), str(props.get("object.serial", "")), obj.get("id")
                if (
                    not isinstance(name, str)
                    or not name
                    or not serial.isascii()
                    or not serial.isdigit()
                    or type(node_id) is not int
                    or node_id <= 0
                ):
                    continue
                devices.append(
                    {
                        "name": name,
                        "serial": serial,
                        "id": node_id,
                        "label": props.get("node.description") or props.get("node.nick") or name,
                    }
                )
            current = next((d for d in devices if d["name"] == default), None)
            if not current:
                raise RuntimeError("no_default_output")
            return devices, current
        except (ValueError, TypeError, AttributeError) as error:
            raise RuntimeError("audio_unavailable") from error

    def _status(self):
        devices, current = self._snapshot()
        output = self._run("/usr/bin/wpctl", "get-volume", str(current["id"]))
        match = re.fullmatch(r"Volume:\s+([0-9]+(?:\.[0-9]+)?)\s*(\[MUTED\])?\s*", output)
        if not match or not math.isfinite(float(match[1])):
            raise RuntimeError("audio_unavailable")
        return {
            "devices": [{k: v for k, v in d.items() if k != "id"} for d in devices],
            "default": current["name"],
            "volume_percent": round(float(match[1]) * 100),
            "muted": bool(match[2]),
        }

    def handle(self, request):
        if not isinstance(request, dict):
            raise ValueError("invalid_request")
        action = request.get("action")
        keys = {
            "status": {"action"},
            "set_default": {"action", "device", "serial"},
            "set_volume": {"action", "device", "serial", "volume_percent"},
        }
        if not isinstance(action, str) or action not in keys or set(request) != keys[action]:
            raise ValueError("invalid_request")
        if action != "status":
            if (
                not isinstance(request["device"], str)
                or not 1 <= len(request["device"]) <= 512
                or not isinstance(request["serial"], str)
                or not re.fullmatch(r"[0-9]{1,20}", request["serial"])
            ):
                raise ValueError("invalid_device")
        if action == "set_volume" and (
            type(request["volume_percent"]) is not int or not 0 <= request["volume_percent"] <= 100
        ):
            raise ValueError("invalid_volume")
        if not self.lock.acquire(blocking=False):
            raise BlockingIOError("audio_busy")
        try:
            if action != "status":
                devices, current = self._snapshot()
                selected = next(
                    (d for d in devices if d["name"] == request["device"] and d["serial"] == request["serial"]), None
                )
                if not selected or (action == "set_volume" and selected != current):
                    raise ValueError("device_changed_refresh")
                if action == "set_volume":
                    self._run(
                        "/usr/bin/wpctl",
                        "set-volume",
                        str(selected["id"]),
                        f"{request['volume_percent']}%",
                        "--limit",
                        "1.0",
                    )
                else:
                    self._run("/usr/bin/wpctl", "set-default", str(selected["id"]))
            return self._status()
        finally:
            self.lock.release()
