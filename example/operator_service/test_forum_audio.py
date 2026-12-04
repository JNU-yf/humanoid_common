"""Exercise the observer against the public status contract without connecting to a motor or audio server."""

import hashlib
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch
import wave

SPEC = importlib.util.spec_from_file_location(
    "forum_audio", Path(__file__).resolve().parents[2] / "clients/web/voice/forum_audio.py"
)
forum = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(forum)


def snapshot(seq, phase, owner="console#1"):
    return {
        "trajectory_enabled": False,
        "online": True,
        "hmi_connected": True,
        "state": "RL",
        "policy": "demo",
        "owner": owner,
        "lease_remaining_ms": 800,
        "age_ms": 10,
        "request": {"sequence": seq, "operation": "interaction", "phase": "completed"},
        "interaction": {"action": "welcome", "phase": phase, "progress": 0.1},
        "fault": {"active": False, "latched": False},
    }


class ProgramTest(unittest.TestCase):
    def test_player_uses_verified_wav_after_profile_update(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            clip = root / "intro.wav"
            with wave.open(str(clip), "wb") as wav:
                wav.setparams((1, 2, 8000, 0, "NONE", ""))
                wav.writeframes(b"\0\0" * 800)
            verified = clip.read_bytes()
            profile = root / "program.json"
            step = {"action": "welcome", "label": "Welcome", "file": clip.name,
                    "sha256": hashlib.sha256(verified).hexdigest()}
            profile.write_text(json.dumps({"title": "Forum", "policy": "demo", "interval_s": 5, "steps": [step]}))
            with patch.dict(sys.modules, {"websocket": Mock(WebSocketException=OSError)}):
                program = forum.Program(profile, root / "connection.json", ("127.0.0.1", 1))
                clip.write_bytes(verified[:-2] + b"\x01\x00")
                with self.assertRaisesRegex(ValueError, "checksum"):
                    forum.Program(profile, root / "connection.json", ("127.0.0.1", 1))
            try:
                with patch.object(forum.subprocess, "Popen") as popen:
                    program.player.start("welcome", 0)
                    playback = Path(popen.call_args.args[0][-1])
                    self.assertEqual(playback.read_bytes(), verified)
                    program.player.stop("test")
            finally:
                # No credential file, so the observer never opens a connection.
                program.thread.start()
                program.stop()
            self.assertFalse(playback.exists())
            self.assertTrue(clip.exists())

    def test_delayed_cue_and_matching_completion(self):
        player = Mock(phase="playing")
        follower = forum.Follower(snapshot(5, "PLAYING"), player, 0, "demo", {"welcome": 2.0})
        follower.update(snapshot(5, "PLAYING"), 0.1)
        player.start.assert_not_called()
        follower.update(snapshot(6, "PLAYING"), 0.2)
        follower.update(snapshot(6, "PLAYING"), 2.1)
        follower.tick(2.21)
        player.start.assert_called_once_with("welcome", 2.21)
        follower.update(snapshot(6, "FINISHED"), 2.3)
        self.assertEqual(follower.playback_status()["phase"], "playing")
        player.phase = "finished"
        self.assertEqual(follower.playback_status(), {"sequence": 6, "phase": "finished", "action": "welcome"})
        follower.update(snapshot(7, "PLAYING"), 3)
        follower.update(snapshot(7, "PLAYING", owner="other"), 3.1)
        follower.tick(5.1)
        self.assertEqual(player.start.call_count, 1)
        self.assertEqual(follower.playback_status()["phase"], "stopped")


if __name__ == "__main__":
    unittest.main()
