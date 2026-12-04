"""DeepSeek cloud TTS for the FULL and STATIC consoles; never called from control loops."""
import json
import os
import subprocess
import sys
import tempfile
import threading
from pathlib import Path
from urllib.request import HTTPRedirectHandler, Request, build_opener


VOICE_ID = 'tide'
MAX_TEXT = 4000
MAX_AUDIO_BYTES = 32 * 1024 * 1024
SYNTHESIS_TIMEOUT = 60
PLAYBACK_TIMEOUT = 180


def validate_text(text):
    if (not isinstance(text, str) or not text.strip() or len(text) > MAX_TEXT or
            any(ch in text for ch in '\r\n\0')):
        raise ValueError('invalid_text')
    return text.strip()


class DeepSeekSpeech:
    """Call DeepSeek's speech synthesis endpoint and return a WAV byte stream."""

    endpoint = 'https://api.deepseek.com/v1/tools/tts'

    def __init__(self, key=None, opener=None):
        self.key = (os.environ.get('DEEPSEEK_API_KEY', '')
                    if key is None else key)
        self.opener = opener

    def synthesize(self, text):
        text = validate_text(text)
        if (not isinstance(self.key, str) or not self.key or len(self.key) > 512 or
                any(ord(ch) < 33 or ord(ch) > 126 for ch in self.key)):
            raise RuntimeError('tts_not_configured')
        if self.opener is not None:
            return self._request(text, self.opener)
        # A socket timeout only bounds idle I/O. Isolate DNS, headers and the
        # entire response in a child that run() kills and reaps on timeout.
        try:
            result = subprocess.run(
                [sys.executable, str(Path(__file__).resolve()), '--synthesize'],
                env={**os.environ, 'DEEPSEEK_API_KEY': self.key},
                input=text.encode('utf-8'), stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                timeout=SYNTHESIS_TIMEOUT,
            )
        except subprocess.TimeoutExpired as error:
            raise RuntimeError('cloud_tts_timeout') from error
        except OSError as error:
            raise RuntimeError('cloud_tts_failed') from error
        if result.returncode == 2:
            raise RuntimeError('invalid_cloud_audio')
        if result.returncode:
            raise RuntimeError('cloud_tts_failed')
        return result.stdout

    def _request(self, text, opener):
        payload = json.dumps({
            'text': text,
            'voice_id': VOICE_ID,
            'format': 'wav',
            'filter_markdown': True,
        }, ensure_ascii=False).encode('utf-8')
        request = Request(
            self.endpoint,
            data=payload,
            headers={
                'Authorization': f'Bearer {self.key}',
                'Content-Type': 'application/json',
                'Accept': 'audio/wav',
                'User-Agent': 'LingLongHost',
            }, method='POST')
        try:
            with opener(request, timeout=90) as response:
                if response.geturl() != self.endpoint:
                    raise RuntimeError('unexpected_cloud_redirect')
                audio = response.read(MAX_AUDIO_BYTES + 1)
        except Exception as error:
            raise RuntimeError('cloud_tts_failed') from error
        if (len(audio) > MAX_AUDIO_BYTES or len(audio) < 12 or
                audio[:4] != b'RIFF' or audio[8:12] != b'WAVE'):
            raise RuntimeError('invalid_cloud_audio')
        return audio


def play_wav(audio):
    name = None
    try:
        with tempfile.NamedTemporaryFile(prefix='linglong-cloud-tts-', suffix='.wav', delete=False) as stream:
            name = stream.name
            stream.write(audio)
        subprocess.run(['/usr/bin/pw-play', '--media-role', 'Speech', name],
                       check=True, timeout=PLAYBACK_TIMEOUT, stdin=subprocess.DEVNULL,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except subprocess.TimeoutExpired as error:
        raise RuntimeError('audio_timeout') from error
    except (OSError, subprocess.SubprocessError) as error:
        raise RuntimeError('audio_unavailable') from error
    finally:
        if name:
            try:
                os.unlink(name)
            except FileNotFoundError:
                pass


class CloudTTS:
    def __init__(self, provider=None, player=None):
        self.provider = provider or DeepSeekSpeech()
        self.player = player or play_wav
        self.lock = threading.Lock()

    def handle(self, request, still_current=None):
        if not isinstance(request, dict) or set(request) != {'text'}:
            raise ValueError('invalid_request')
        text = validate_text(request['text'])
        if not self.lock.acquire(blocking=False):
            raise BlockingIOError('tts_busy')
        try:
            audio = self.provider.synthesize(text)
            if (not isinstance(audio, bytes) or len(audio) < 12 or
                    len(audio) > MAX_AUDIO_BYTES or audio[:4] != b'RIFF' or audio[8:12] != b'WAVE'):
                raise RuntimeError('invalid_cloud_audio')
            if still_current is not None and not still_current():
                raise RuntimeError("pairing_changed")
            self.player(audio)
            return {'played': True, 'voice': VOICE_ID}
        finally:
            self.lock.release()


class NoRedirect(HTTPRedirectHandler):
    # Do not send the provider credential to a redirect destination.
    def redirect_request(self, *args, **kwargs):
        return None


def synth_worker():
    try:
        text = sys.stdin.buffer.read(MAX_TEXT * 4 + 1).decode('utf-8')
        wav = DeepSeekSpeech(opener=build_opener(NoRedirect()).open).synthesize(text)
        sys.stdout.buffer.write(wav)
        return 0
    except RuntimeError as error:
        return 2 if str(error) == 'invalid_cloud_audio' else 1
    except (OSError, ValueError):
        return 1


if __name__ == '__main__':
    raise SystemExit(synth_worker() if sys.argv[1:] == ['--synthesize'] else 1)
