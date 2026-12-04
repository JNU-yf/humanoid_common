"""System audio tests; all subprocesses stop at the OS boundary."""

import importlib.util
import json
from pathlib import Path
import subprocess
import unittest
from unittest.mock import patch


class AudioTests(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[2] / "clients/web/voice/audio_control.py"
        self.assertTrue(path.exists(), "robot system audio adapter is not implemented")
        spec = importlib.util.spec_from_file_location("audio_control", path)
        self.module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(self.module)
        self.nodes = [
            {
                "id": 49,
                "type": "PipeWire:Interface:Node",
                "info": {
                    "props": {
                        "media.class": "Audio/Sink",
                        "node.name": "usb-speaker",
                        "node.description": "USB 扬声器",
                        "object.serial": 149,
                    }
                },
            },
            {
                "id": 50,
                "type": "PipeWire:Interface:Node",
                "info": {"props": {"media.class": "Audio/Source", "node.name": "microphone"}},
            },
            {
                "id": 60,
                "type": "PipeWire:Interface:Node",
                "info": {"props": {"media.class": "Audio/Sink", "node.name": "hdmi", "object.serial": 160}},
            },
            {
                "type": "PipeWire:Interface:Metadata",
                "props": {"metadata.name": "default"},
                "metadata": [{"key": "default.audio.sink", "value": {"name": "usb-speaker"}}],
            },
        ]
        self.commands = []
        self.volume = "Volume: 0.41 [MUTED]\n"
        self.mock = patch.object(self.module.subprocess, "run", side_effect=self.run_command).start()
        self.addCleanup(patch.stopall)
        self.audio = self.module.PipeWireAudio()

    def run_command(self, args, **kwargs):
        self.commands.append(args)
        self.assertNotIn("shell", kwargs)
        self.assertLessEqual(kwargs["timeout"], 2)
        if args[0].endswith("pw-dump"):
            return subprocess.CompletedProcess(args, 0, json.dumps(self.nodes), "")
        if args[1] == "get-volume":
            return subprocess.CompletedProcess(args, 0, self.volume, "")
        if args[1] == "set-volume":
            self.volume = "Volume: 0.20 [MUTED]\n"
        if args[1] == "set-default":
            self.nodes[-1]["metadata"][0]["value"]["name"] = "hdmi"
        return subprocess.CompletedProcess(args, 0, "", "")

    def test_status_enumerates_only_outputs_and_reads_real_default_volume(self):
        state = self.audio.handle({"action": "status"})
        self.assertEqual([d["name"] for d in state["devices"]], ["usb-speaker", "hdmi"])
        self.assertEqual(state["default"], "usb-speaker")
        self.assertEqual(state["volume_percent"], 41)
        self.assertTrue(state["muted"])
        self.assertEqual([c[1] for c in self.commands if c[0].endswith("wpctl")], ["get-volume"])

    def test_volume_is_absolute_capped_and_read_back_without_unmuting(self):
        state = self.audio.handle(
            {"action": "set_volume", "device": "usb-speaker", "serial": "149", "volume_percent": 20}
        )
        self.assertIn(["/usr/bin/wpctl", "set-volume", "49", "20%", "--limit", "1.0"], self.commands)
        self.assertEqual(state["volume_percent"], 20)
        self.assertTrue(state["muted"])
        self.assertFalse(any("set-mute" in c for c in self.commands))

    def test_default_output_switch_does_not_change_volume(self):
        state = self.audio.handle({"action": "set_default", "device": "hdmi", "serial": "160"})
        self.assertEqual(state["default"], "hdmi")
        self.assertIn(["/usr/bin/wpctl", "set-default", "60"], self.commands)
        self.assertFalse(any("set-volume" in c for c in self.commands))

    def test_untrusted_requests_never_reach_audio_tools(self):
        for req in (
            {"action": "shell"},
            {"action": "status", "extra": 1},
            *(
                {"action": "set_volume", "device": "usb-speaker", "serial": "149", "volume_percent": v}
                for v in [-1, 101, True, 0.5, "20;reboot", None]
            ),
        ):
            with self.subTest(req=req):
                self.commands.clear()
                with self.assertRaises(ValueError):
                    self.audio.handle(req)
                self.assertEqual(self.commands, [])

    def test_removed_or_replaced_device_rejected_before_any_write(self):
        for device, serial in [("usb-speaker", "999"), ("microphone", "150"), ("gone;reboot", "149")]:
            with self.assertRaises(ValueError):
                self.audio.handle({"action": "set_default", "device": device, "serial": serial})
        self.assertFalse(any("set-default" in c for c in self.commands))

    def test_stale_default_cannot_set_volume_on_another_output(self):
        with self.assertRaises(ValueError):
            self.audio.handle({"action": "set_volume", "device": "hdmi", "serial": "160", "volume_percent": 20})
        self.assertFalse(any("set-volume" in c for c in self.commands))

    def test_timeout_and_missing_default_are_unavailable_not_success(self):
        self.nodes[-1]["metadata"] = []
        with self.assertRaises(RuntimeError):
            self.audio.handle({"action": "status"})
        self.mock.side_effect = subprocess.TimeoutExpired("pw-dump", 2)
        with self.assertRaises(RuntimeError):
            self.audio.handle({"action": "status"})


if __name__ == "__main__":
    unittest.main()
