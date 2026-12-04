// Copyright (C) 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
// SPDX-License-Identifier: Apache-2.0
"use strict";
(() => {
  function downsample(parts, from, to) {
    let length = 0;
    parts.forEach((p) => { length += p.length; });
    const input = new Float32Array(length);
    let offset = 0;
    parts.forEach((p) => { input.set(p, offset); offset += p.length; });
    if (from === to) return input;
    const ratio = from / to, out = new Float32Array(Math.floor(length / ratio));
    for (let i = 0; i < out.length; i++) {
      const begin = Math.floor(i * ratio), end = Math.min(Math.floor((i + 1) * ratio), length);
      let sum = 0;
      for (let j = begin; j < end; j++) sum += input[j];
      out[i] = sum / Math.max(1, end - begin);
    }
    return out;
  }

  function encodeWav(samples, rate) {
    const buffer = new ArrayBuffer(44 + samples.length * 2), view = new DataView(buffer);
    const text = (o, s) => { for (let i = 0; i < s.length; i++) view.setUint8(o + i, s.charCodeAt(i)); };
    text(0, 'RIFF'); view.setUint32(4, 36 + samples.length * 2, true); text(8, 'WAVEfmt ');
    view.setUint32(16, 16, true); view.setUint16(20, 1, true); view.setUint16(22, 1, true);
    view.setUint32(24, rate, true); view.setUint32(28, rate * 2, true); view.setUint16(32, 2, true);
    view.setUint16(34, 16, true); text(36, 'data'); view.setUint32(40, samples.length * 2, true);
    for (let i = 0; i < samples.length; i++) {
      const s = Math.max(-1, Math.min(1, samples[i]));
      view.setInt16(44 + i * 2, s < 0 ? s * 0x8000 : s * 0x7fff, true);
    }
    return new Blob([view], {type: 'audio/wav'});
  }
  window.OperatorWav = parts => encodeWav(downsample(parts.chunks, parts.rate, 16000), 16000);
})();
