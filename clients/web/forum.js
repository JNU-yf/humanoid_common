// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
"use strict";
(() => {
function finished(sequence, action, request, interaction, playback) {
  return !!(playback?.connected && sequence === playback.sequence && action === playback.action &&
    playback.phase === "finished" && sequence === request?.sequence && request.phase === "completed" &&
    interaction?.action === action && interaction.phase === "FINISHED");
}
function mount(get, read, submit, cancel) {
  const panel = get("forum"), note = get("forum-note"), select = get("forum-step");
  let state, program, playback, allowed = false, busy = false, session, epoch = 0, polling = false;
  function reset(message) {
    epoch++; session = null; note.textContent = message;
  }
  async function play(index, loop) {
    if (session || !allowed || !program || !playback?.connected || busy) return;
    const s = session = {index, loop, action:program.steps[index].action, born:Date.now()};
    note.textContent = "等待动作和节目音频：" + program.steps[index].label;
    try {
      const reply = await submit(s.action);
      if (session !== s) return;
      s.sequence = reply?.data?.request?.sequence;
      if (!s.sequence) reset("动作未受理，轮播已停止。");
    } catch (_) { if (session === s) reset("动作未受理，轮播已停止。"); }
  }
  async function poll() {
    if (!allowed || polling) return;
    polling = true;
    const ticket = epoch;
    try {
      const data = await read();
      if (ticket !== epoch || !allowed) return;
      const next = data.program;
      if (!next || next.policy !== state.policy || !next.steps.every(step => state.actions.includes(step.action))) {
        panel.hidden = true; if (session) reset("节目与当前策略不符。"); return;
      }
      if (JSON.stringify(next) !== JSON.stringify(program)) {
        if (session) reset("节目已更换，轮播已停止。");
        select.replaceChildren(...next.steps.map((s,i) => new Option(s.label, i)));
      }
      program = next; playback = data.playback; panel.hidden = false;
      const s = session, r = state.request, i = state.interaction;
      if (!playback.connected || (s && (Date.now() - s.born > 180000 || (s.sequence &&
        (r.sequence > s.sequence || (r.sequence === s.sequence && ["rejected","expired","cancelled"].includes(r.phase)) ||
        (playback.sequence === s.sequence && ["stopped","failed","silent"].includes(playback.phase))))))) {
        reset("节目状态不可用，轮播已停止。"); return;
      }
      get("forum-once").disabled = get("forum-loop").disabled = busy || !!s;
      if (!s?.sequence || !finished(s.sequence, s.action, r, i, playback)) return;
      if (!s.loop) { reset("本段动作和音频均已结束。"); return; }
      if (!s.next) { s.next = Date.now() + program.interval_s * 1000; note.textContent = "本段结束，等待下一段。"; }
      if (Date.now() >= s.next && !busy) { session = null; play((s.index + 1) % program.steps.length, true); }
    } catch (_) { if (ticket === epoch) { panel.hidden = true; playback = null; reset("节目服务未连接。"); } }
    finally { polling = false; }
  }
  get("forum-once").onclick = () => play(select.selectedIndex, false);
  get("forum-loop").onclick = () => play(select.selectedIndex, true);
  get("forum-stop").onclick = () => { const was = session; reset("已停止轮播。"); if (was && allowed) cancel(); };
  setInterval(poll, 350);
  return (ok, next, occupied) => {
    if (allowed && !ok) { reset("已退出论坛控制。"); playback = null; }
    allowed = ok; state = next; busy = occupied;
    if (!ok) panel.hidden = true;
  };
}
if (typeof module !== "undefined" && module.exports) module.exports = {finished, mount};
else window.OperatorForum = {mount};
})();
