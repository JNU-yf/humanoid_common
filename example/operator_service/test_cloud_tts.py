import importlib.util
import json
import subprocess
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

MODULE = Path(__file__).resolve().parents[2] / "clients/web/voice/cloud_tts.py"


def load_module():
    spec = importlib.util.spec_from_file_location("full_console_cloud_tts", MODULE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class CloudTtsTest(unittest.TestCase):
    def setUp(self):
        self.m = load_module()

    def test_deepseek_rest_uses_tide_voice_and_wav(self):
        captured = {}
        wav = b"RIFF\x04\x00\x00\x00WAVE"

        class Response:
            def __enter__(self):
                return self

            def __exit__(self, *_):
                pass

            def geturl(self):
                return captured["url"]

            def read(self, limit):
                self.assert_limit = limit
                return wav

        def opener(request, timeout):
            captured["url"] = request.full_url
            captured["headers"] = {k.lower(): v for k, v in request.header_items()}
            captured["body"] = request.data.decode()
            captured["timeout"] = timeout
            return Response()

        service = self.m.DeepSeekSpeech("secret-test-key", opener=opener)
        self.assertEqual(service.synthesize("欢迎 <领导>"), wav)
        self.assertEqual(captured["url"], "https://api.deepseek.com/v1/tools/tts")
        self.assertEqual(captured["headers"]["authorization"], "Bearer secret-test-key")
        self.assertEqual(captured["headers"]["content-type"], "application/json")
        self.assertEqual(
            json.loads(captured["body"]),
            {
                "text": "欢迎 <领导>",
                "voice_id": "tide",
                "format": "wav",
                "filter_markdown": True,
            },
        )
        self.assertEqual(captured["timeout"], 90)

    def test_invalid_text_and_missing_credentials_fail_before_cloud_request(self):
        opener = Mock(side_effect=AssertionError("must not call cloud API"))
        with self.assertRaises(ValueError):
            self.m.DeepSeekSpeech("secret-test-key", opener=opener).synthesize("line1\nline2")
        with self.assertRaises(RuntimeError):
            self.m.DeepSeekSpeech("", opener=opener).synthesize("你好")
        opener.assert_not_called()

    def test_handler_plays_only_valid_cloud_wave_and_rejects_overlap(self):
        wav = b"RIFF\x04\x00\x00\x00WAVE"
        played = []

        class Provider:
            def synthesize(self, text):
                self.text = text
                return wav

        service = self.m.CloudTTS(Provider(), player=played.append)
        self.assertEqual(service.handle({"text": "欢迎"}), {"played": True, "voice": "tide"})
        self.assertEqual(played, [wav])
        service.lock.acquire()
        try:
            with self.assertRaises(BlockingIOError):
                service.handle({"text": "稍等"})
        finally:
            service.lock.release()

    def test_synthesis_deadline_releases_lock_without_starting_playback(self):
        wav = b"RIFF\x04\x00\x00\x00WAVE"
        child = Mock(side_effect=[subprocess.TimeoutExpired("synth", 45), subprocess.CompletedProcess([], 0, wav, b"")])
        player = Mock()
        service = self.m.CloudTTS(self.m.DeepSeekSpeech("test-key"), player)
        with patch.object(self.m.subprocess, "run", child):
            with self.assertRaisesRegex(RuntimeError, "^cloud_tts_timeout$"):
                service.handle({"text": "欢迎"})
            player.assert_not_called()
            self.assertTrue(service.handle({"text": "重试"})["played"])
        player.assert_called_once_with(wav)
        self.assertNotIn("test-key", " ".join(child.call_args.args[0]))
        self.assertLess(child.call_args.kwargs["timeout"], 90)

    def test_playback_timeout_cleans_wav_and_allows_retry(self):
        wav = b"RIFF\x04\x00\x00\x00WAVE"
        service = self.m.CloudTTS(Mock(synthesize=Mock(return_value=wav)))
        paths = []

        def run(command, **kwargs):
            paths.append(Path(command[-1]))
            self.assertEqual(paths[-1].read_bytes(), wav)
            self.assertLess(kwargs["timeout"], 210)
            if len(paths) == 1:
                raise subprocess.TimeoutExpired(command, kwargs["timeout"])

        with patch.object(self.m.subprocess, "run", run):
            with self.assertRaisesRegex(RuntimeError, "^audio_timeout$"):
                service.handle({"text": "欢迎"})
            self.assertFalse(paths[0].exists())
            self.assertTrue(service.handle({"text": "重试"})["played"])
        self.assertFalse(paths[-1].exists())

    def test_switched_mode_during_synthesis_does_not_play(self):
        provider = Mock()
        provider.synthesize.return_value = b"RIFF0000WAVE"
        player = Mock()
        service = self.m.CloudTTS(provider, player)
        with self.assertRaises(RuntimeError):
            service.handle({"text": "欢迎"}, still_current=lambda: False)
        player.assert_not_called()

    def test_handler_rejects_bad_payload_or_non_wave_response(self):
        played = []

        class Provider:
            def synthesize(self, text):
                return b"not a wave"

        service = self.m.CloudTTS(Provider(), player=played.append)
        for request in ({}, {"text": "a", "unexpected": 1}, {"text": "\n"}):
            with self.assertRaises(ValueError):
                service.handle(request)
        with self.assertRaises(RuntimeError):
            service.handle({"text": "hello"})
        self.assertEqual(played, [])


if __name__ == "__main__":
    unittest.main()
