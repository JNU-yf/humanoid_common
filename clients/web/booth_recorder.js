// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
"use strict";
// One pointer hold is one recording. A delayed permission prompt, transcription,
// mode switch or reconnect must never turn an old hold into a new command.
window.OperatorBoothRecorder = (button, note, booth, getToken) => {
  let current;
  button.hidden = false;
  const api = async (run, path, body) => {
    const r = await fetch("/voice/api/" + path + "?client=" + run.client, {method:"POST",
      cache:"no-store", headers:{"X-Operator-Token":run.token}, body});
    const data = await r.json();
    if (!r.ok || !data.ok) throw new Error(data.error || "语音服务不可用");
    return data;
  };
  const fresh = run => current === run && run.grant === booth.grant() && run.token === getToken();
  function stop(run) {
    clearTimeout(run.limit);
    run.proc?.disconnect();
    run.source?.disconnect();
    run.stream?.getTracks().forEach(t => t.stop());
    if (run.ctx && run.ctx.state !== "closed") run.ctx.close().catch(() => {});
  }
  async function finish(send) {
    const run = current;
    if (!run || run.ended) return;
    run.ended = true;
    const wav = send && fresh(run) && run.chunks.length && run.ctx ?
      window.OperatorWav({chunks:run.chunks, rate:run.ctx.sampleRate}) : null;
    stop(run);
    try {
      if (run.pressed) await run.pressed;
      if (!wav || !fresh(run)) {
        if (fresh(run)) note.textContent = "本次录音已取消。";
        return;
      }
      note.textContent = "正在识别展台口令…";
      const {text} = await api(run, "booth-transcribe", wav);
      if (fresh(run)) booth.route(text, run.grant);
    } catch (e) { if (fresh(run)) note.textContent = e.message; }
    finally {
      if (run.pressed) api(run, "release").catch(() => {});
      if (current === run) current = null;
    }
  }
  button.onpointerdown = async e => {
    if (current || !e.isPrimary || e.button !== 0 || booth.grant() === null) return;
    e.preventDefault(); button.setPointerCapture(e.pointerId);
    const run = current = {grant:booth.grant(), token:getToken(), chunks:[], pointer:e.pointerId,
      client:Array.from(crypto.getRandomValues(new Uint8Array(12)), x => x.toString(16).padStart(2, "0")).join("")};
    try {
      run.limit = setTimeout(() => finish(false), 15000);
      const stream = await navigator.mediaDevices.getUserMedia({audio:true});
      if (run.ended || !fresh(run)) { stream.getTracks().forEach(t => t.stop()); return; }
      run.stream = stream;
      run.ctx = new (window.AudioContext || window.webkitAudioContext)();
      await run.ctx.resume();
      if (run.ended || !fresh(run)) return;
      run.source = run.ctx.createMediaStreamSource(stream);
      run.proc = run.ctx.createScriptProcessor(4096, 1, 1);
      run.proc.onaudioprocess = ev => {
        if (!fresh(run)) { finish(false); return; }
        run.chunks.push(new Float32Array(ev.inputBuffer.getChannelData(0)));
      };
      run.source.connect(run.proc); run.proc.connect(run.ctx.destination);
      run.pressed = api(run, "press");
      await run.pressed;
      if (!run.ended && fresh(run)) note.textContent = "说出展台口令，松开识别。";
    } catch (e) {
      if (fresh(run)) note.textContent = e.message;
      run.ended = true; stop(run);
      if (current === run) current = null;
    }
  };
  button.onpointerup = e => { if (current?.pointer === e.pointerId) finish(true); };
  button.onpointercancel = button.onlostpointercapture = e => {
    if (current?.pointer === e.pointerId) finish(false);
  };
  button.oncontextmenu = e => e.preventDefault();
  document.addEventListener("visibilitychange", () => { if (document.hidden) finish(false); });
};
