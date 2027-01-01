// Turns a clip into movement for the 3D body. Tracking is MediaPipe Pose (Apache 2.0), run entirely on this device.
const Copy = (() => {
  const IDS = [11, 12, 13, 14, 15, 16, 19, 20, 17, 18, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32]; // L/R: shoulder elbow wrist index pinky hip knee ankle heel toe
  const sub = (a, b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]], len = a => Math.hypot(...a);
  /* raw: per frame, 33 landmarks [x, y, z, visibility] in metres, or null */
  function process(raw, fps) {
    const n = raw.length, ok = raw.map((f, i) => f && i).filter(i => i !== null && i !== false); if (ok.length < Math.max(5, n * .6)) return null;
    const seen = ks => { let t = 0; for (const i of ok) for (const k of ks) t += raw[i][k][3]; return t / ok.length / ks.length; }; if (Math.min(seen([11, 12, 23, 24]), seen([25, 26, 27, 28]), seen([13, 14, 15, 16])) < Copy.need) return null;
    if (ok.filter(i => raw[i][11][1] + raw[i][12][1] > raw[i][23][1] + raw[i][24][1] + .25).length > ok.length * .12) return null;
    // to y up, facing the viewer; fill gaps from the nearest good frames
    let F = raw.map((f, i) => { let a = f, b = f, w = 0; if (!f) { const p = ok.filter(k => k < i).at(-1) ?? ok[0], q = ok.find(k => k > i) ?? ok.at(-1); a = raw[p]; b = raw[q]; w = q > p ? (i - p) / (q - p) : 0; } return IDS.map(k => { const A = a[k], B = b[k], m = j => A[j] + (B[j] - A[j]) * w; return [m(0), -m(1), -m(2), m(3)]; }); });
    // smooth over time, trusting clearly seen joints more
    const s = Math.max(.7, fps * .13), R = Math.ceil(s * 2.5);
    F = F.map((_, i) => IDS.map((_, k) => { const o = [0, 0, 0]; let W = 0; for (let d = -R; d <= R; d++) { const q = F[Math.max(0, Math.min(n-1, i+d))][k], w = Math.exp(-d*d / (2*s*s)) * (.08 + q[3]); W += w; for (let j = 0; j < 3; j++) o[j] += q[j] * w; } return o.map(x => x / W); }));
    // one camera underestimates depth: limbs don't change length, so a limb that looks short must be pointing towards or away from us
    const M = (f, a, b) => [0, 1, 2].map(j => (f[a][j] + f[b][j]) / 2), L95 = g => { const q = F.flatMap(g).sort((a, b) => a - b); return q[q.length * .93 | 0]; }, torso = L95(f => [len(sub(M(f, 0, 1), M(f, 10, 11)))]);
    const ln = Object.fromEntries([['ua', 0, 2, .56], ['fa', 2, 4, .5], ['th', 10, 12, .9], ['sh', 12, 14, .88]].map(([k, a, b, q]) => [k, Math.max(torso * q * .97, Math.min(torso * q * 1.12, L95(f => [len(sub(f[a], f[b])), len(sub(f[a+1], f[b+1]))])))]));
    const fix = (v, L, w) => { const xy = Math.hypot(v[0], v[1]), z = Math.sqrt(Math.max(0, L*L - xy*xy)), sg = Math.tanh(v[2] / (L * .12)); return [v[0], v[1], v[2] + (z * sg - v[2]) * w]; }, put = (f, ks, a, L, w) => { const [k, ...rest] = ks, v = sub(f[k], f[a]), q = fix(v, L, w), d = sub(q, v); for (const i of ks) f[i] = f[i].map((x, j) => x + d[j]); };
    for (const f of F) { const h = M(f, 10, 11), t = sub(M(f, 0, 1), h), q = sub(fix(t, torso, .7), t); for (let i = 0; i < 10; i++) f[i] = f[i].map((x, j) => x + q[j]);
      for (const o of [0, 1]) { put(f, [12+o, 14+o, 16+o, 18+o], 10+o, ln.th, .9); put(f, [14+o, 16+o, 18+o], 12+o, ln.sh, .8); put(f, [2+o, 4+o, 6+o, 8+o], 0+o, ln.ua, .5); put(f, [4+o, 6+o, 8+o], 2+o, ln.fa, .5); } }
    // turn to face forwards, and remember where the camera was
    let fx = 0, fz = 0; for (const f of F) for (const [l, r] of [[0, 1], [10, 11]]) { const d = sub(f[l], f[r]); fx += -d[2]; fz += d[0]; }
    const th = Math.atan2(fx, fz), c = Math.cos(-th), sn = Math.sin(-th); F = F.map(f => f.map(p => [p[0]*c + p[2]*sn, p[1], -p[0]*sn + p[2]*c]));
    // find where the movement comes back round
    const D = (i, j) => { let d = 0; for (let k = 0; k < 16; k++) d += len(sub(F[i][k], F[j][k])); return d / 16; }, V = (i, j) => { let d = 0; const i2 = Math.min(n-1, i+1), j2 = Math.min(n-1, j+1), i1 = i2 - 1, j1 = j2 - 1; for (let k = 0; k < 16; k++) d += len(sub(sub(F[i2][k], F[i1][k]), sub(F[j2][k], F[j1][k]))); return d / 16; };
    const span = (a, b) => { let m = 0; for (let i = a; i <= b; i += 2) for (let j = i + 1; j <= b; j += 2) m = Math.max(m, D(i, j)); return m; }, full = span(0, n - 1);
    let best = null; for (let i = 0; i < n * .6; i++) for (let j = i + Math.ceil(fps * .9); j < n; j++) { const e = D(i, j) + V(i, j) * 1.2; if ((!best || e < best.e) && span(i, j) > full * .82) best = { i, j, e }; }
    let wrap = !!best && best.e < Math.max(.05, full * .38), G = wrap ? F.slice(best.i, best.j) : F;
    if (wrap) { const m = Math.min(3, G.length >> 2); for (let q = 0; q < m; q++) { const w = (q + 1) / (m + 1), i = G.length - m + q, t = F[Math.max(0, best.i - m + q)]; G[i] = G[i].map((p, k) => p.map((x, j) => x + (F[best.i][k][j] - F[best.j][k][j]) * w)); } }
    // who holds the bell
    const gap = G.map(f => len(sub(f[4], f[5]))).sort((a, b) => a - b)[G.length * .6 | 0], travel = k => { const q = G.map(f => sub(f[k], f[k - 4])); let m = 0; for (let i = 0; i < q.length; i += 2) for (let j = i + 1; j < q.length; j += 2) m = Math.max(m, len(sub(q[i], q[j]))); return m; };
    return { fps, wrap, i0: wrap ? best.i : 0, yaw: Math.round(-th * 180 / Math.PI), hold: gap < .33 ? 'both' : travel(4) >= travel(5) ? 'left' : 'right', move: +full.toFixed(3), f: G.map(f => f.flat().map(x => Math.round(x * 1000))) };
  }
  let pose, got, base = 'track/';
  const ready = () => pose ??= (async () => {
    if (!window.Pose) await new Promise((ok, no) => { const s = document.createElement('script'); s.src = base + 'pose.js'; s.onload = ok; s.onerror = no; document.head.append(s); });
    const p = new window.Pose({ locateFile: f => base + f }); p.setOptions({ modelComplexity: 1, smoothLandmarks: false, minDetectionConfidence: .5, minTrackingConfidence: .5 }); p.onResults(r => got = r); await p.initialize(); return p;
  })().catch(e => { pose = null; throw e; });
  /* url: a flipbook picture, 6 frames across; q: { n, fps } */
  async function run(url, q, tick = () => {}) {
    const p = await ready(), im = new Image; im.src = url; await im.decode(); const w = im.naturalWidth / 6, h = im.naturalHeight / Math.ceil(q.n / 6), z = Math.min(2.2, 640 / Math.max(w, h)), c = document.createElement('canvas'); c.width = Math.round(w * z); c.height = Math.round(h * z); const x = c.getContext('2d'), raw = []; p.reset();
    for (let i = 0; i < q.n; i++) { x.drawImage(im, i % 6 * w, (i / 6 | 0) * h, w, h, 0, 0, c.width, c.height); got = null; await p.send({ image: c }); raw.push(got?.poseWorldLandmarks?.map(l => [l.x, l.y, l.z, l.visibility ?? 1]) || null); tick((i + 1) / q.n); await new Promise(r => setTimeout(r)); }
    return process(raw, q.fps);
  }
  const done = () => { pose?.then(p => p.close?.()).catch(() => {}); pose = null; };
  return { run, process, done };
})();
Copy.need = .6;
