# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Standalone, opt-in local file transcription. This module has no action or chat client."""
import io
import os
import re
import subprocess
import tempfile
import threading
import wave


class BoothAsr:
    def __init__(self, binary):
        self.binary = binary
        self.lock = threading.Lock()

    def transcribe(self, robot, client, body):
        with robot.cond:
            if robot._holder_active() != client:
                return 409, {"ok": False, "error": "请重新按住展台录音键"}
        if not self.lock.acquire(blocking=False):
            robot.release(client)
            return 409, {"ok": False, "error": "正在识别上一段录音"}
        try:
            with wave.open(io.BytesIO(body), "rb") as wav:
                frames = wav.getnframes()
                if (wav.getframerate(), wav.getnchannels(), wav.getsampwidth()) != (16000, 1, 2) or not (
                    1 <= frames <= robot.max_hold_s * 16000 and len(wav.readframes(frames)) == frames * 2
                ):
                    raise ValueError("invalid PCM")
            with tempfile.NamedTemporaryFile(dir=robot.upload_dir, suffix=".wav") as tmp:
                tmp.write(body)
                tmp.flush()
                result = subprocess.run([str(self.binary), tmp.name, "--provider", "cpu"],
                                        env={**os.environ, "OMP_NUM_THREADS": "2"},
                                        stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, timeout=30, check=True)
            match = re.search(r"^文本:[ \t]*(.+)$", result.stdout.decode("utf-8"), re.MULTILINE)
            text = match[1].strip() if match else ""
            if not text or len(text) > 128:
                raise ValueError("no usable transcript")
            return 200, {"ok": True, "text": text}
        except (OSError, EOFError, ValueError, wave.Error, subprocess.SubprocessError):
            return 422, {"ok": False, "error": "未识别到展台口令，请重试或输入文字"}
        finally:
            self.lock.release()
            robot.release(client)
