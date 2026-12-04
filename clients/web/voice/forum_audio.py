# Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
# SPDX-License-Identifier: Apache-2.0
"""Read-only program follower. Program order, audio and policy come from the robot profile."""
import hashlib
import io
import json
import logging
import math
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import threading
import time
import wave

LOG = logging.getLogger("forum-audio")
def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def load_program(file, snapshots):
    file = Path(file).resolve(strict=True)
    program = json.loads(file.read_text())
    steps, assets = {}, {}
    if not program["steps"] or not 1 <= program["interval_s"] <= 120 or not program["policy"]:
        raise ValueError("invalid forum program")
    for item in program["steps"]:
        key = item["action"]
        path = (file.parent / item["file"]).resolve(strict=True)
        if key in steps or not key or path.parent != file.parent:
            raise ValueError("invalid forum audio entry")
        with path.open("rb") as source:
            data = source.read(16 * 1024 * 1024 + 1)
        if len(data) > 16 * 1024 * 1024:
            raise ValueError("invalid forum audio entry")
        if hashlib.sha256(data).hexdigest() != item["sha256"]:
            raise ValueError("forum WAV checksum mismatch")
        with wave.open(io.BytesIO(data), "rb") as wav:
            duration = wav.getnframes() / wav.getframerate()
            if wav.getcomptype() != "NONE" or wav.getsampwidth() != 2 or not 0 < duration <= 120:
                raise ValueError("unsupported forum WAV")
        delay = item.get("delay_s", 0)
        if not number(delay) or not 0 <= delay <= 10:
            raise ValueError("invalid audio delay")
        steps[key] = delay
        # pw-play opens its argument later; pass it the exact bytes checked above.
        snapshot = snapshots / f"{len(assets)}.wav"
        snapshot.write_bytes(data)
        assets[key] = str(snapshot), duration
    public = {**{k: program[k] for k in ("title", "policy", "interval_s")},
              "steps": [{"action": i["action"], "label": i["label"]} for i in program["steps"]]}
    return public, steps, assets


class Player:
    def __init__(self, assets):
        self.assets = assets
        self.child = None
        self.deadline = 0
        self.phase = 'idle'

    def start(self, name, now):
        self.stop('replaced')
        self.phase = 'failed'
        path, duration = self.assets[name]
        env = dict(os.environ, XDG_RUNTIME_DIR=f'/run/user/{os.geteuid()}')
        try:
            self.child = subprocess.Popen(
                ['/usr/bin/pw-play', '--media-role', 'Speech', path], env=env,
                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL)
        except OSError:
            LOG.error('audio player could not start; cue will not be retried')
            return
        self.deadline = now + duration + 2
        self.phase = 'playing'
        LOG.info('audio started: %s', name)

    def stop(self, reason):
        child, self.child = self.child, None
        if child is None:
            return
        self.phase = 'stopped'
        if child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=.25)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=.25)
        else:
            child.wait(timeout=.25)
        LOG.info('audio stopped: %s', reason)

    def tick(self, now):
        if self.child is not None:
            code = self.child.poll()
            if code is not None:
                LOG.info('audio exited: code=%d', code)
                self.stop('player exited')
                self.phase = 'finished' if code == 0 else 'failed'
            elif now >= self.deadline:
                self.stop('playback watchdog')
                self.phase = 'failed'


def view(status, policy):
    """Reject incomplete public snapshots rather than inventing healthy values."""
    if not isinstance(status, dict):
        return None
    request, interaction, fault = (status.get(key) for key in ('request', 'interaction', 'fault'))
    if not all(isinstance(value, dict) for value in (request, interaction, fault)):
        return None
    if (type(request.get('sequence')) is not int or request['sequence'] < 0
            or not isinstance(request.get('operation'), str)
            or not isinstance(request.get('phase'), str)
            or not isinstance(interaction.get('action'), str)
            or not isinstance(interaction.get('phase'), str)
            or not number(interaction.get('progress'))
            or not 0 <= interaction['progress'] <= 1
            or not isinstance(status.get('owner'), str)
            or not number(status.get('lease_remaining_ms'))
            or not number(status.get('age_ms'))):
        return None
    healthy = (status.get('trajectory_enabled') is False and status.get('online') is True
               and status.get('hmi_connected') is True and status.get('state') == 'RL'
               and status.get('policy') == policy and 0 <= status['age_ms'] <= 250
               and bool(status['owner']) and status['lease_remaining_ms'] > 0
               and fault.get('active') is False and fault.get('latched') is False)
    return request, interaction, healthy, status['owner']


class Follower:
    def __init__(self, initial_status, player, now, policy, steps):
        self.policy, self.steps = policy, steps
        initial = view(initial_status, policy)
        if initial is None:
            raise ValueError('invalid initial FULL status')
        self.sequence = initial[0]['sequence']
        self.owner = initial[3]
        self.player = player
        self.last_status = now
        self.pending_since = None
        self.action = None
        self.phase = 'idle'
        self.audio_due = None

    def playback_status(self):
        phase = self.player.phase if self.phase == 'playing' else self.phase
        return dict(sequence=self.sequence, action=self.action or '', phase=phase)

    def disarm(self, reason):
        self.pending_since = None
        self.action = None
        self.phase = 'stopped'
        self.audio_due = None
        self.player.stop(reason)

    def update(self, status, now):
        self.last_status = now
        self.player.tick(now)
        snapshot = view(status, self.policy)
        if snapshot is None:
            self.disarm('invalid status')
            return
        request, interaction, healthy, owner = snapshot
        seq = request['sequence']
        if seq < self.sequence:
            self.disarm('old request sequence')
            return
        if seq > self.sequence:
            self.disarm('new request')
            self.sequence, self.owner = seq, owner
            if request['operation'] == 'interaction':
                self.pending_since = now
                self.phase = 'waiting'
        if (not healthy or owner != self.owner or request['operation'] != 'interaction'
                or request['phase'] not in ('accepted', 'completed')):
            self.disarm('control no longer healthy or request rejected')
            return
        phase, action = interaction['phase'], interaction['action']
        if self.action is not None:
            if action != self.action or phase not in ('PLAYING', 'BLEND_OUT', 'FINISHED'):
                self.disarm('motion interrupted')
            return
        if self.pending_since is None:
            return
        # Until control confirms this request, interaction can describe the old cue.
        if ((request['phase'] == 'completed' and phase in ('REJECTED', 'FINISHED'))
                or now - self.pending_since > 5):
            self.disarm('missed action start')
            return
        if request['phase'] == 'completed' and phase == 'PLAYING':
            self.pending_since = None  # consume even a silent cue or player failure
            self.action = action
            self.phase = 'silent'
            if action in self.steps and interaction['progress'] <= .15:
                LOG.info('cue confirmed: action=%s request=%d', action, seq)
                delay = self.steps[action]
                if delay:
                    self.phase = 'waiting'
                    self.audio_due = now + delay
                else:
                    self.phase = 'playing'
                    self.player.start(action, now)
            elif action in self.steps:
                self.phase = 'failed'  # missed start is not a successful silent cue

    def tick(self, now):
        self.player.tick(now)
        if now - self.last_status > 1:
            self.disarm('status watchdog')
        elif self.pending_since is not None and now - self.pending_since > 5:
            self.disarm('action start watchdog')
        elif self.audio_due is not None and now >= self.audio_due:
            self.audio_due = None
            self.phase = 'playing'
            self.player.start(self.action, now)


def run_session(ws, public_token, player, stop_event=None,
                timeout_errors=(TimeoutError, socket.timeout), *, publisher, policy, steps):
    stop_event = stop_event or threading.Event()
    follower = None
    hello_deadline = time.monotonic() + 4
    try:
        ws.send(json.dumps(dict(v=1, id=1, op='hello',
                               args=dict(token=public_token, name='full-scene-audio'))))
        while not stop_event.is_set():
            try:
                raw = ws.recv()
            except timeout_errors:
                raw = None
            now = time.monotonic()
            if follower is not None:
                follower.tick(now)
                if publisher is not None:
                    publisher.publish(follower.playback_status(), True, now)
            elif now > hello_deadline:
                raise ValueError('FULL hello timed out')
            if raw is None:
                continue
            if not raw:
                return
            if len(raw) > 262144:
                raise ValueError('oversized status')
            message = json.loads(raw)
            if not isinstance(message, dict) or message.get('v') != 1:
                raise ValueError('invalid public protocol')
            if follower is None:
                data = message.get('data', {})
                if (message.get('id') != 1 or message.get('ok') is not True
                        or not isinstance(data, dict)
                        or data.get('catalog', {}).get('trajectory_enabled') is not False):
                    raise ValueError('FULL public hello rejected')
                follower = Follower(data.get('status'), player, now, policy, steps)
                LOG.info('FULL observer ready; current request ignored')
            elif message.get('event') == 'status':
                follower.update(message.get('data'), now)
            if publisher is not None and follower is not None:
                publisher.publish(follower.playback_status(), True, now)
    finally:
        player.stop('observer disconnected or stopped')
        if publisher is not None:
            cue = follower.playback_status() if follower else dict(sequence=0, action='', phase='idle')
            publisher.publish(cue, False)


class Program:
    def __init__(self, file, connection, console):
        import websocket
        self.websocket = websocket
        self.snapshots = tempfile.TemporaryDirectory(prefix="forum-audio-")
        try:
            self.public, self.steps, assets = load_program(file, Path(self.snapshots.name))
        except Exception:
            self.snapshots.cleanup()
            raise
        self.player = Player(assets)
        self.connection = Path(connection)
        self.endpoint = f"ws://{console[0]}:{console[1]}"
        self.lock = threading.Lock()
        self.stopped = threading.Event()
        self.value = {"connected": False}
        self.at = 0
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _run(self):
        with self.snapshots:
            self.follow()

    def publish(self, cue, connected, now=None):
        with self.lock:
            self.value = dict(cue, connected=connected)
            self.at = now if now is not None else time.monotonic()

    def status(self):
        with self.lock:
            return dict(program=self.public, playback={**self.value,
                        "connected": self.value["connected"] and time.monotonic() - self.at < 1})

    def follow(self):
        while not self.stopped.is_set():
            ws = None
            try:
                cred = json.loads(self.connection.read_text())
                if (cred.get("endpoint", "").rstrip("/") != self.endpoint or not cred.get("public_token")
                        or cred["public_token"] == cred.get("token")):
                    raise ValueError("public observer credential unavailable")
                ws = self.websocket.create_connection(self.endpoint + "/api/v1/ws", timeout=2,
                                                      origin=self.endpoint.replace("ws:", "http:", 1))
                ws.settimeout(.1)
                run_session(ws, cred["public_token"], self.player, self.stopped,
                            (TimeoutError, self.websocket.WebSocketTimeoutException),
                            publisher=self, policy=self.public["policy"], steps=self.steps)
            except (OSError, ValueError, KeyError, self.websocket.WebSocketException):
                self.publish({}, False)
            finally:
                self.player.stop("connection ended")
                if ws is not None:
                    ws.close(timeout=.1)
            self.stopped.wait(.5)

    def stop(self):
        self.stopped.set()
        self.thread.join(5)
