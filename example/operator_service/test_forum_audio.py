"""Exercise the observer against the public status contract without connecting to a motor or audio server."""

import importlib.util
from pathlib import Path
import unittest
from unittest.mock import Mock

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
