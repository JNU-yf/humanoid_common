# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Optional booth and FULL endpoints, isolated from ordinary PTT requests."""
import hashlib
import hmac
import json
import os
import re
import stat
from http.client import HTTPConnection, HTTPException

from audio_control import PipeWireAudio
from cloud_tts import CloudTTS


def private_file(path):
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    with os.fdopen(fd) as stream:
        st = os.fstat(fd)
        if not stat.S_ISREG(st.st_mode) or st.st_uid != os.getuid() or st.st_mode & 0o077 or st.st_size > 4096:
            raise ValueError("invalid private file")
        return stream.read(4097)


class Options:
    def __init__(self, console, connection, digest=None, audio=False, tts=False, forum=None):
        self.console, self.connection, self.digest = console, connection, digest
        self.devices = PipeWireAudio() if audio else None
        self.tts = CloudTTS() if tts else None
        self.forum = forum

    def pair(self, body):
        if not self.digest or not self.console:
            return 404, {"ok": False}
        if not re.fullmatch(rb"[a-zA-Z0-9_-]{32,128}", body):
            return 401, {"ok": False}
        try:
            digest = private_file(self.digest).strip()
            if not hmac.compare_digest(digest, hashlib.sha256(body).hexdigest()):
                return 401, {"ok": False}
            current = json.loads(private_file(self.connection))
            public = current["public_token"]
            if (current["v"] != 1 or not isinstance(public, str) or not 16 <= len(public) <= 512 or
                    public == current["token"] or current["endpoint"] != f"ws://{self.console[0]}:{self.console[1]}"):
                raise ValueError("invalid connection file")
            return 200, {"public_token": public}
        except (OSError, ValueError, KeyError, TypeError):
            return 503, {"ok": False}

    def full_audio(self, body, still_current):
        try:
            command = json.loads(body)
            kind, ticket = command["kind"], command["ticket"]
            if kind not in ("device", "tts") or not re.fullmatch(r"[0-9a-f]{48}", ticket):
                raise ValueError("invalid ticket")
            backend = self.devices if kind == "device" else self.tts
            if not self.console or backend is None:
                return 503, {"error": "本机未启用该音频功能"}
            upstream = HTTPConnection(*self.console, timeout=2)
            try:
                upstream.request("POST", "/api/v1/audio-ticket/" + kind, body=ticket)
                if upstream.getresponse().status != 200:
                    return 403, {"error": "请重新登录并接管当前模式"}
            finally:
                upstream.close()
            if kind == "tts":
                return 200, backend.handle(command["payload"], still_current)
            return 200, backend.handle(command["payload"])
        except (KeyError, ValueError, TypeError):
            return 400, {"error": "无效的音频请求"}
        except BlockingIOError:
            return 409, {"error": "音频正在使用中"}
        except (OSError, RuntimeError, HTTPException):
            return 503, {"error": "音频服务暂不可用，请检查设备或云端配置"}
