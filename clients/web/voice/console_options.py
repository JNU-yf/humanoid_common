# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Optional booth and FULL endpoints, isolated from ordinary PTT requests."""
import hashlib
import hmac
import json
import os
import re
import stat
from collections import OrderedDict
from http.client import HTTPConnection, HTTPException
from threading import Lock
from time import monotonic

from audio_control import PipeWireAudio
from cloud_tts import CloudTTS


def private_file(path):
    fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
    with os.fdopen(fd) as stream:
        st = os.fstat(fd)
        if not stat.S_ISREG(st.st_mode) or st.st_uid != os.getuid() or st.st_mode & 0o077 or st.st_size > 4096:
            raise ValueError("invalid private file")
        return stream.read(4097)


PAIR_FAILURE_LIMIT = 10
PAIR_WINDOW_S = 60
PAIR_MAX_PEERS = 256


class Options:
    def __init__(self, console, connection, digest=None, audio=False, tts=False, forum=None):
        self.console, self.connection, self.digest = console, connection, digest
        self.devices = PipeWireAudio() if audio else None
        self.tts = CloudTTS() if tts else None
        self.forum = forum
        self.pair_failures = OrderedDict()
        self.pair_lock = Lock()

    def pair(self, body, peer):
        if not self.digest or not self.console:
            return 404, {"ok": False}
        try:
            with self.pair_lock:
                now = monotonic()
                while self.pair_failures and next(iter(self.pair_failures.values()))[0] <= now:
                    self.pair_failures.popitem(last=False)
                # At capacity, new peers share one overflow bucket; active limits
                # cannot be evicted and ordinary scans do not allocate a slot.
                if peer not in self.pair_failures and len(self.pair_failures) >= PAIR_MAX_PEERS:
                    peer = None
                expires, failures = self.pair_failures.get(peer, (now + PAIR_WINDOW_S, 0))
                if failures >= PAIR_FAILURE_LIMIT:
                    return 429, {"ok": False}
                if (not re.fullmatch(rb"[a-zA-Z0-9_-]{32,128}", body) or
                        not hmac.compare_digest(private_file(self.digest).strip(), hashlib.sha256(body).hexdigest())):
                    self.pair_failures[peer] = expires, failures + 1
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
