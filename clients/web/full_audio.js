// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
"use strict";
window.OperatorFullAudio = {mount(get, send) {
  let enabled = false, busy = false, epoch = 0, failed = null, devices = [];
  const note = get("audio-note"), select = get("audio-device");
  async function run(kind, payload) {
    if (!enabled || busy) return;
    busy = true;
    const turn = epoch;
    try {
      const r = await send(kind, payload);
      if (turn !== epoch) return;
      if (kind === "device") {
        devices = r.devices;
        select.replaceChildren(...devices.map((d,i) => new Option(d.description || d.name,i,false,d.name === r.default)));
        get("audio-volume").value = r.volume_percent;
      } else { failed = null; get("audio-retry").hidden = true; }
      note.textContent = kind === "device" ? "输出设备状态已更新。" : "朗读已结束。";
    } catch (e) {
      if (turn !== epoch) return;
      note.textContent = e.message;
      if (kind === "tts") { failed = payload.text; get("audio-retry").hidden = false; }
    } finally { busy = false; }
  }
  function device(action) {
    const d = devices[select.selectedIndex];
    if (!d) return;
    const data = {action, device:d.name, serial:d.serial};
    if (action === "set_volume") data.volume_percent = Number(get("audio-volume").value);
    run("device", data);
  }
  get("audio-refresh").onclick = () => run("device", {action:"status"});
  get("audio-select").onclick = () => device("set_default");
  get("audio-set").onclick = () => device("set_volume");
  get("audio-speak").onclick = () => run("tts", {text:get("audio-text").value});
  get("audio-retry").onclick = () => { if (failed) run("tts", {text:failed}); };
  return ok => {
    if (enabled && !ok) {
      epoch++; devices = []; failed = null; get("audio-retry").hidden = true;
      select.replaceChildren(); note.textContent = ""; get("audio-text").value = "";
    }
    enabled = !!ok; get("full-audio").hidden = !enabled;
  };
}};
