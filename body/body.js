// 3D body: one skinned mesh drawn with WebGL2, posed by simple two-bone IK. No libraries.
// Body shape derived from MakeHuman (CC0). Muscles are painted from their real origins and insertions.
const Body3D = (() => {
const D2R = Math.PI / 180, add = (a, b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]], sub = (a, b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]],
  mul = (a, s) => [a[0]*s, a[1]*s, a[2]*s], dot = (a, b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2], len = a => Math.hypot(a[0], a[1], a[2]),
  norm = a => mul(a, 1 / (len(a) || 1)), cross = (a, b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]],
  lerp = (a, b, t) => a + (b - a) * t, mixv = (a, b, t) => a.map((x, i) => lerp(x, b[i], t)), perp = (v, d) => norm(sub(v, mul(d, dot(v, d))));
// 3x3 rotations as three column vectors
const ap = (R, v) => add(add(mul(R[0], v[0]), mul(R[1], v[1])), mul(R[2], v[2])), mm = (A, B) => B.map(c => ap(A, c)), tr = R => [0, 1, 2].map(i => [R[0][i], R[1][i], R[2][i]]);
const Rx = d => { const c = Math.cos(d*D2R), s = Math.sin(d*D2R); return [[1,0,0],[0,c,s],[0,-s,c]]; }, Ry = d => { const c = Math.cos(d*D2R), s = Math.sin(d*D2R); return [[c,0,-s],[0,1,0],[s,0,c]]; }, Rz = d => { const c = Math.cos(d*D2R), s = Math.sin(d*D2R); return [[c,s,0],[-s,c,0],[0,0,1]]; };
const frame = (d, s) => { d = norm(d); s = perp(s, d); return [d, s, cross(d, s)]; };
const align = (d0, s0, d1, s1) => mm(frame(d1, s1), tr(frame(d0, s0)));
const blend = (A, B, t) => { const a = norm(mixv(A[0], B[0], t)), b = perp(mixv(A[1], B[1], t), a); return [a, b, cross(a, b)]; };

let G, rig, bi, rest;
const R0 = n => rest[n];
function ik(A, T, l1, l2, pole) {
  let d = sub(T, A), L = Math.min(len(d), (l1 + l2) * .9995); d = norm(d); const x = (l1*l1 - l2*l2 + L*L) / (2*L), h = Math.sqrt(Math.max(0, l1*l1 - x*x)), q = perp(pole, d);
  return { mid: add(add(A, mul(d, x)), mul(q, h)), end: add(A, mul(d, L)), q };
}
/* p: drop, back, lean, a (arm angle), l (reach), b (bell angle), g (0 on the handle, 1 on its sides), v (which way up the bell is held) */
function solve(p, m) {
  const M = {}, set = (n, R, pos) => M[n] = { R, p: pos }, F = rig.floor, H0 = [0, R0('thigh.L')[1], R0('thigh.L')[2]];
  let Hp, lean = p.lean, feet, G0;
  const toes = d => 1.9 * Math.sin(d*D2R) + .99 * Math.cos(d*D2R) - .99; // ankle height that keeps the toes down when the heel lifts
  const own = s => { const q = s > 0 ? 'L' : 'R', f = p['f' + q]; if (!f) return null; const h = p['p' + q] || 0, y = (p['y' + q] ?? 8) * s; return { at: [f[0], R0('foot.L')[1] + f[1] + Math.max(0, toes(h)), f[2]], R: mm(Ry(y), Rx(h)), pole: p['n' + q] || [Math.sin(y*D2R) + s * .08, 0, 1] }; };
  if (m.push) {
    const A = [0, F + 2.0, -7.6], dir = [0, Math.cos(lean*D2R), Math.sin(lean*D2R)]; Hp = add(A, mul(dir, 8.72));
    feet = s => own(s) || { at: [s * (m.wide || .75), A[1], A[2]], R: Rx(66), pole: [0, -.6, .8] };
    G0 = [0, F + (m.nobell ? .45 : 2.85), m.gz];
  } else {
    const w = m.stance || 2.15; Hp = p.hip || [p.sx || 0, H0[1] - p.drop - .06, H0[2] + p.back];
    feet = s => own(s) || { at: [s * w, R0('foot.L')[1], 0], R: Ry(s * (m.toe ?? 20)), pole: [s * (m.toe ?? 20) / 60, 0, 1] };
  }
  const Rp = mm(Ry(p.hy || 0), mm(Rx(lean), Rz(p.roll || 0))); set('root', Rp, add(Hp, ap(Rp, sub(R0('root'), H0))));
  let prev = 'root', i5 = 0;
  for (const n of ['spine05', 'spine04', 'spine03', 'spine02', 'spine01']) { const k = ++i5 / 5; set(n, mm(Rp, mm(Ry((p.tw || 0) * k), mm(Rz((p.sb || 0) * k), Rx((p.curl || 0) * k)))), add(M[prev].p, ap(M[prev].R, sub(R0(n), R0(prev))))); prev = n; }
  const look = p.look ?? (m.push ? .22 : .62), Sp = M.spine01, Up = mm(Ry((p.hy || 0) + (p.tw || 0) * .5 + (p.face || 0)), Rx(p.nod || 0));
  set('neck', blend(Sp.R, Up, look * .5), add(Sp.p, ap(Sp.R, sub(R0('neck'), R0('spine01'))))); set('head', blend(Sp.R, Up, look), add(M.neck.p, ap(M.neck.R, sub(R0('head'), R0('neck')))));
  // shoulder blades rise as the arms go up
  const up = m.push || p.flat ? 0 : Math.max(0, Math.min(1, (p.a - 70) / 110)), sh = {}, one = m.one;
  for (const s of 'LR') {
    const g = s == 'L' ? 1 : -1, cl = 'clavicle.' + s, sd = 'shoulder.' + s, ua = 'upper.' + s;
    const Rc = mm(Sp.R, mm(Rz(g * ((one && s == 'R' ? 0 : up) * 24 - 3)), Ry(-g * (p.prot ?? 10)))), cp = add(Sp.p, ap(Sp.R, sub(R0(cl), R0('spine01'))));
    set(cl, Rc, cp); sh[s] = add(cp, ap(Rc, sub(R0(ua), R0(cl))));
  }
  const mid = mul(add(sh.L, sh.R), .5), sa = Math.sin(p.a*D2R), ca = Math.cos(p.a*D2R), reach = 5.62;
  const Yw = Ry(p.ay || 0), C = p.at || (one ? add(sh.L, [p.x ?? .1, -ca * p.l * 5.55, sa * p.l * 5.55]) : G0 || add(mid, ap(Yw, [0, -ca * p.l * reach, sa * p.l * reach])));          // middle of the handle
  const bd = p.bv ? norm(p.bv) : ap(Yw, [0, -Math.cos(p.b*D2R), Math.sin(p.b*D2R)]), hx = one ? norm(p.th || [-1, 0, 0]) : ap(Yw, [-1, 0, 0]);                                // from the handle to the ball
  for (const s of 'LR') {
    const g = s == 'L' ? 1 : -1, ua = 'upper.' + s, f1 = 'fore1.' + s, f2 = 'fore2.' + s, hd = 'hand.' + s, sd = 'shoulder.' + s, gr = rig.grip[s];
    const l1 = len(sub(R0(f1), R0(ua))), l2 = len(sub(R0(hd), R0(f1))), free = one && s == 'R', k1 = one ? (free ? norm(p.ftH || [.5, 0, .85]) : hx) : norm(mixv(mul(hx, g), mul(bd, p.v ?? 1), p.g));
    const fa = (p.fa ?? 4) * D2R, gp = free ? p.ft || add(sh.R, [-(p.fo ?? .9), -Math.cos(fa) * (p.fl ?? .93) * 5.5, Math.sin(fa) * (p.fl ?? .93) * 5.5]) : one ? C : add(C, add(mul(hx, -g * (m.apart || lerp(.44, .68, p.g))), mul(bd, .62 * p.g)));
    const pref = free ? p.fp || [-.5, .1, -1] : p.pole ? [g * p.pole[0], p.pole[1], p.pole[2]] : m.push ? [g * .55, .25, -1] : ap(Yw, [g * (p.out ?? .35), -sa, -ca]);
    let W = gp, r, Rh, fd = norm(sub(gp, sh[s]));
    for (let i = 0; i < 5; i++) { Rh = align(gr.k, gr.f, k1, fd); W = sub(gp, ap(Rh, sub(gr.o, R0(hd)))); r = ik(sh[s], W, l1, l2, pref); fd = norm(sub(r.end, r.mid)); }
    const u0 = sub(R0(f1), R0(ua)), v0 = sub(R0(hd), R0(f1)), u1 = norm(sub(r.mid, sh[s])), side = mul(r.q, -1);
    const Ru = align(u0, v0, u1, side), Rf = align(v0, mul(u0, -1), fd, side), Rc = M['clavicle.' + s].R;
    const Rs = blend(Rc, Ru, .42); set(sd, Rs, sub(sh[s], ap(Rs, sub(R0(ua), R0(sd))))); set(ua, Ru, sh[s]); set(f1, blend(Rf, Rh, .12), r.mid);
    const Rt = blend(Rf, Rh, .55); set(f2, Rt, sub(r.end, ap(Rt, sub(R0(hd), R0(f2))))); set(hd, Rh, r.end);
    const th = 'thigh.' + s, sn = 'shin.' + s, ft = 'foot.' + s, f = feet(g), hp = add(M.root.p, ap(Rp, sub(R0(th), R0('root'))));
    const q = ik(hp, f.at, len(sub(R0(sn), R0(th))), len(sub(R0(ft), R0(sn))), f.pole);
    set(th, align(sub(R0(sn), R0(th)), [0, 0, 1], sub(q.mid, hp), q.q), hp); set(sn, align(sub(R0(ft), R0(sn)), [0, 0, 1], sub(q.end, q.mid), q.q), q.mid); set(ft, f.R, q.end);
  }
  const ax = perp(hx, bd), ups = mul(bd, -1); return { M, bells: m.nobell ? [] : [{ C: m.apart ? add(C, mul(hx, -m.apart)) : C, K: [ax, ups, cross(ax, ups)] }, ...(m.two ? [{ C: p.ft, K: [ax, ups, cross(ax, ups)] }] : [])] };
}

/* Movement copied from a video: joint positions per frame, turned into bone directions on this body */
const sm = (a, b, x) => { const t = Math.max(0, Math.min(1, (x - a) / (b - a))); return t*t*(3 - 2*t); };
function pick(c, t) {
  const n = c.f.length; let u; if (c.wrap) u = t * n; else { u = t < .5 ? t * 2 : 2 - t * 2; u *= n - 1; }
  const at = i => c.f[c.wrap ? ((i % n) + n) % n : Math.max(0, Math.min(n - 1, i))], i = Math.floor(u), f = u - i, A = at(i-1), B = at(i), C = at(i+1), D = at(i+2), o = [];
  for (let k = 0; k < 60; k += 3) o.push([0, 1, 2].map(j => { const a = A[k+j], b = B[k+j], c = C[k+j], d = D[k+j]; return .0005*(2*b + (c-a)*f + (2*a-5*b+4*c-d)*f*f + (3*b-a-3*c+d)*f*f*f); })); return o;
}
function solveCap(c, t) {
  const J = pick(c, t), M = {}, set = (n, R, p) => M[n] = { R, p }, dir = (a, b) => norm(sub(J[b], J[a])), F = rig.floor, mid = (a, b) => mul(add(J[a], J[b]), .5);
  const hipM = mid(10, 11), upv = norm(sub(mid(0, 1), hipM)), body = l => { const x = perp(l, upv); return [x, upv, cross(x, upv)]; }, Rp = body(add(mul(norm(sub(J[10], J[11])), 1), mul(norm(sub(J[0], J[1])), .35))), Rc = body(add(norm(sub(J[0], J[1])), mul(norm(sub(J[10], J[11])), .25)));
  const H0 = [0, R0('thigh.L')[1], R0('thigh.L')[2]]; set('root', Rp, ap(Rp, sub(R0('root'), H0))); let prev = 'root', i = 0;
  for (const n of ['spine05', 'spine04', 'spine03', 'spine02', 'spine01']) { set(n, blend(Rp, Rc, ++i / 5), add(M[prev].p, ap(M[prev].R, sub(R0(n), R0(prev))))); prev = n; }
  const Sp = M.spine01, flatF = norm([Rc[2][0], 0, Rc[2][2] + .001]), lying = sm(.55, .2, Math.abs(upv[1])), Up = [norm(cross([0, 1, 0], flatF)), [0, 1, 0], flatF], lk = .6 * (1 - lying);
  set('neck', blend(Sp.R, Up, lk * .5), add(Sp.p, ap(Sp.R, sub(R0('neck'), R0('spine01'))))); set('head', blend(Sp.R, Up, lk), add(M.neck.p, ap(M.neck.R, sub(R0('head'), R0('neck')))));
  const both = c.hold == 'both', holders = { left: 'L', right: 'R', two: 'LR' }[c.hold] || '', arm = {}, mineB = {};
  for (const s of 'LR') {
    const o = s == 'L' ? 0 : 1, g = o ? -1 : 1, u = dir(o, 2+o), f = dir(2+o, 4+o), cl = 'clavicle.' + s, ua = 'upper.' + s, rise = sm(-.1, .95, dot(u, upv)) * 24 - 3, Rk = mm(Sp.R, mm(Rz(g * rise), Ry(-g * 10 * sm(-.3, .6, dot(u, Rc[2]))))), cp = add(Sp.p, ap(Sp.R, sub(R0(cl), R0('spine01')))), S = add(cp, ap(Rk, sub(R0(ua), R0(cl))));
    set(cl, Rk, cp); const l1 = len(sub(R0('fore1.' + s), R0(ua))), l2 = len(sub(R0('hand.' + s), R0('fore1.' + s))), E = add(S, mul(u, l1)), W = add(E, mul(f, l2)), bend = Math.acos(Math.max(-1, Math.min(1, dot(u, f)))) / D2R;
    const def = add(mul(u, -dot(u, [0, 1, 0])), [g * .25, 0, 0]), pole = add(mul(norm(sub(E, mul(add(S, W), .5))), sm(4, 30, bend) * 1.0), add(mul(perp(add(mul(Rc[2], -1), mul(Rc[0], g * .4)), u), .25), mul(def, .02)));
    arm[s] = { g, S, E, W, u, f, l1, l2, bend, pole, thumb: norm(sub(J[6+o], J[8+o])) };
  }
  // where the bell hangs: in line with straight arms, below bent ones, on the back of the forearm when held up in one hand
  const str = a => sm(45, 20, a.bend); let C, bd, hx, grip = 0; const bells = [];
  if (both) {
    const a = arm.L, b = arm.R, f = norm(add(a.f, b.f)), w = mul(add(a.W, b.W), .5), high = sm(.2, 1.6, dot(sub(w, mul(add(a.S, b.S), .5)), [0, 1, 0]));
    C = add(w, mul(f, .75)); bd = norm(mixv(c.up ? [0, 1, 0.001] : [0, -1, 0.001], f, c.up ? high : Math.max(str(a) * .5 + str(b) * .5, high))); hx = norm(add(mul(norm(sub(b.W, a.W)), .4), mul(Rc[0], -1)));
    grip = sm(35, 65, (a.bend + b.bend) / 2) * sm(.6, 1.6, dot(sub(w, mul(add(a.S, b.S), .5)), Rc[2])); grip = Math.max(c.up ? 1 : grip, high * sm(.5, .9, Math.abs(bd[1])) * .999);
    bells.push({ C, bd, hx });
  } else for (const m of holders) {
    const a = arm[m], g = a.g, upn = sm(.1, .65, a.f[1]), b = { C: add(a.W, mul(a.f, .78)), bd: norm(mixv(mixv([0, -1, 0], a.f, str(a)), add(add(mul(Rc[0], g * .55), [0, -.62, 0]), mul(flatF, -.3)), upn)), hx: norm(mixv(a.thumb, mul(Rc[0], -g), .45)) };
    bells.push(b); mineB[m] = b;
  }
  for (const s of 'LR') {
    const a = arm[s], o = s == 'L' ? 0 : 1, gr = rig.grip[s], ua = 'upper.' + s, f1 = 'fore1.' + s, f2 = 'fore2.' + s, hd = 'hand.' + s, sd = 'shoulder.' + s, holds = mineB[s];
    const k1 = both ? norm(mixv(mul(hx, a.g), add([0, 1, 0], mul(Rc[2], .25)), grip)) : holds ? holds.hx : norm(add(a.thumb, mul(Rc[2], .6)));
    let fd = a.f, r, Rh; const gp = both ? add(C, add(mul(hx, -a.g * lerp(.44, .68, grip)), mul(bd, .62 * grip))) : add(a.W, mul(a.f, .78));
    for (let i = 0; i < 5; i++) { Rh = align(gr.k, gr.f, k1, fd); const W = sub(gp, ap(Rh, sub(gr.o, R0(hd)))); r = ik(a.S, W, a.l1, a.l2, a.pole); fd = norm(sub(r.end, r.mid)); }
    const u0 = sub(R0(f1), R0(ua)), v0 = sub(R0(hd), R0(f1)), side = mul(r.q, -1), Ru = align(u0, v0, norm(sub(r.mid, a.S)), side), Rf = align(v0, mul(u0, -1), fd, side), Rk = M['clavicle.' + s].R, Rs = blend(Rk, Ru, .42), Rt = blend(Rf, Rh, .55);
    set(sd, Rs, sub(a.S, ap(Rs, sub(R0(ua), R0(sd))))); set(ua, Ru, a.S); set(f1, blend(Rf, Rh, .12), r.mid); set(f2, Rt, sub(r.end, ap(Rt, sub(R0(hd), R0(f2))))); set(hd, Rh, r.end);
    // legs from the video's thigh and shin directions
    const th = 'thigh.' + s, sn = 'shin.' + s, ft = 'foot.' + s, u = dir(10+o, 12+o), v = dir(12+o, 14+o), hp = add(M.root.p, ap(Rp, sub(R0(th), R0('root')))), L1 = len(sub(R0(sn), R0(th))), L2 = len(sub(R0(ft), R0(sn))), K = add(hp, mul(u, L1)), A = add(K, mul(v, L2)), bend = Math.acos(Math.max(-1, Math.min(1, dot(u, v)))) / D2R;
    let toe = dir(16+o, 18+o); const pitch = Math.asin(Math.max(-1, Math.min(1, -toe[1]))) / D2R; a.leg = { hp, A, L1, L2, th, sn, ft, pole: add(mul(norm(sub(K, mul(add(hp, A), .5))), sm(5, 30, bend)), mul(add(Rp[2], [toe[0], 0, toe[2]]), .3)), toe: norm([toe[0], 0, toe[2]]), pitch: pitch > 42 ? pitch : 0, v };
  }
  // stand it on the floor
  const L = [arm.L.leg, arm.R.leg], sole = q => q.A[1] - Math.max(.99, 1.9 * Math.sin(q.pitch * D2R) + .99 * Math.cos(q.pitch * D2R)), low = [sole(L[0]), sole(L[1])], flat = Math.abs(upv[1]) < .6;
  let lo = Math.min(...low); if (flat) { lo = Math.min(lo, M.root.p[1] - 1.1, Sp.p[1] - 1.2); for (const s of 'LR') lo = Math.min(lo, M['hand.' + s].p[1] - .5); if (C && both) lo = Math.min(lo, C[1] + bd[1] * 1.95 - 1.08); }
  const wt = low.map(y => Math.exp(-(y - lo) * 1.6)), ws = wt[0] + wt[1], off = [-(L[0].A[0]*wt[0] + L[1].A[0]*wt[1]) / ws, F - lo, -(L[0].A[2]*wt[0] + L[1].A[2]*wt[1]) / ws]; if (flat) { off[0] = -M.root.p[0]; off[2] = -M.root.p[2]; }
  for (const k in M) M[k].p = add(M[k].p, off); for (const b of bells) b.C = add(b.C, off);
  for (const q of L) {
    const hp = add(q.hp, off), A = add(q.A, off), gap = A[1] - (F + .99), pl = flat && !q.pitch ? 0 : sm(3.4, 1.7, gap), R = blend(align([0, -1, 0], [0, 0, 1], q.v, add(q.toe, mul(q.v, -.2))), align([0, 0, 1], [0, 1, 0], ap(align([0, 0, 1], [0, 1, 0], q.toe, [0, 1, 0]), [0, -Math.sin(q.pitch * D2R), Math.cos(q.pitch * D2R)]), [0, 1, .0001]), q.pitch || !flat ? Math.max(pl, .5) : .4);
    A[1] = lerp(A[1], F + Math.max(.99, 1.9 * Math.sin(q.pitch * D2R) + .99 * Math.cos(q.pitch * D2R)), pl); const k = ik(hp, A, q.L1, q.L2, q.pole); set(q.th, align(sub(R0(q.sn), R0(q.th)), [0, 0, 1], sub(k.mid, hp), k.q), hp); set(q.sn, align(sub(R0(q.ft), R0(q.sn)), [0, 0, 1], sub(k.end, k.mid), k.q), k.mid); set(q.ft, R, k.end);
  }
  return { M, bells: bells.map(b => { const ax = perp(b.hx, b.bd), ups = mul(b.bd, -1); return { C: b.C, K: [ax, ups, cross(ax, ups)] }; }) };
}
/* Frame the whole copied movement once */
const caps = new WeakMap;
function capMove(c) {
  let m = caps.get(c); if (m) return m; let hi = -99, w = 0; for (let i = 0; i < 16; i++) { const s = solveCap(c, i / 16); for (const k in s.M) { const p = s.M[k].p; hi = Math.max(hi, p[1] + (k == 'head' ? 2.3 : .6)); w = Math.max(w, Math.hypot(p[0], p[2])); } for (const b of s.bells) { const q = add(b.C, mul(b.K[1], -1.95)); hi = Math.max(hi, q[1] + 1.1); w = Math.max(w, Math.hypot(q[0], q[2]) + 1); } }
  m = { cap: c, yaw: c.yaw, d: c.f.length / c.fps * (c.wrap ? 1 : 2), hi: Math.max(hi + .3, 1), w: w + .7, cz: 0, hot: c.hot || [], warm: c.warm || [] }; caps.set(c, m); return m;
}

const ez = f => f*f*(3 - 2*f);
function at(m, t) {
  if (m.path) return m.path(t);
  let i = m.k.findIndex(k => k[0] > t); if (i < 1) i = m.k.length - 1; const [a, A] = m.k[i-1], [b, B] = m.k[i], f = ez(Math.min(1, (t - a) / (b - a || 1))), o = {};
  for (const q of new Set([...Object.keys(A), ...Object.keys(B)])) { const x = A[q] ?? B[q], y = B[q] ?? A[q]; o[q] = Array.isArray(x) ? mixv(x, y, f) : lerp(x, y, f); } return o;
}

/* Moves */
const st = { drop: 0, back: 0, lean: 0, curl: 0, a: 4, l: .98, b: 0, g: 0, v: 1, sx: 0, tw: 0 }, P = o => ({ ...st, ...o });
const rack = P({ a: 74, l: .46, g: 1, v: -1, out: .15 }), low = P({ drop: 2.1, back: -1.9, lean: 48, a: 0, l: .99, v: -1 }), hinge = { drop: 1.15, back: -2.2, lean: 58 };
const top = P({ a: 177, l: .97, b: 180, g: 1, out: .1 }), behind = P({ a: 217, l: .5, b: 318, g: 1, out: .25 }), waist = P({ a: 24, l: .9, b: 180, g: 1 }), deep = P({ drop: 4.9, back: -1.8, lean: 30, curl: -6, a: 72, l: .46, g: 1, v: -1, out: .1 });
const lock = P({ a: 176, l: .97, b: 180, g: 1, out: .1 }), hike = P({ drop: 1.35, back: -2.3, lean: 64, a: -33, l: .99, b: -40 }), B = (...k) => k;
const MV = {
  row: { yaw: 122, hi: 7.6, d: 2.2, hot: ['lats', 'upperback', 'biceps'], warm: ['traps', 'rdelt', 'forearms', 'lowback', 'hams'], k: B([0, P({ ...hinge, a: 2, l: .97 })], [.4, P({ ...hinge, a: -12, l: .46, out: .45 })], [.55, P({ ...hinge, a: -12, l: .46, out: .45 })], [1, P({ ...hinge, a: 2, l: .97 })]) },
  clean: { yaw: 52, d: 2.4, hot: ['glutes', 'hams', 'quads'], warm: ['traps', 'lowback', 'biceps', 'forearms'], k: B([0, low], [.26, P({ drop: .3, back: -.4, lean: 12, a: 16, l: .93, b: 8, v: -1, g: .15 })], [.45, rack], [.6, rack], [1, low]) },
  swing: { yaw: 128, d: 1.7, hot: ['glutes', 'hams'], warm: ['lowback', 'quads', 'abs', 'forearms', 'lats'], k: B([0, hike], [.42, P({ lean: -3, a: 88, l: .97, b: 88 })], [.52, P({ lean: -3, a: 88, l: .97, b: 86 })], [1, hike]) },
  squat: { yaw: 38, d: 2.8, toe: 28, stance: 2.3, hot: ['quads', 'glutes'], warm: ['adductors', 'abs', 'lowback', 'hams'], k: B([0, rack], [.42, deep], [.55, deep], [.95, rack], [1, rack]) },
  curl: { yaw: 34, d: 2.6, hot: ['biceps'], warm: ['forearms', 'fdelt', 'abs'], k: B([0, waist], [.42, P({ a: 62, l: .56, b: 182, g: 1 })], [.52, P({ a: 62, l: .56, b: 182, g: 1 })], [1, waist]) },
  tricep: { yaw: 58, d: 3, tall: 1, hot: ['triceps'], warm: ['sdelt', 'rdelt', 'abs', 'forearms'], k: B([0, top], [.45, behind], [.55, behind], [1, top]) },
  pullover: { yaw: 62, d: 3.4, tall: 1, hot: ['lats', 'triceps'], warm: ['chest', 'fdelt', 'abs', 'forearms'], k: B([0, waist], [.25, P({ a: 112, l: .78, b: 182, g: 1 })], [.45, behind], [.55, behind], [.75, P({ a: 112, l: .78, b: 182, g: 1 })], [1, waist]) },
  halo: { yaw: 28, d: 5.6, tall: 1, hot: ['sdelt', 'fdelt', 'triceps'], warm: ['traps', 'abs', 'obliques', 'forearms', 'upperback'], path: t => {
      const back = t >= .5, q = (t * 2) % 1, K = [[0, 0, 2.5, 3.0], [.2, -1.9, 6.3, 2.2], [.35, -2.0, 7.9, .2], [.5, 0, 8.2, -1.75], [.65, 2.0, 7.9, .2], [.8, 1.9, 6.3, 2.2], [1, 0, 2.5, 3.0]];
      let i = K.findIndex(k => k[0] > q); if (i < 1) i = 6; const c = j => K[Math.max(0, Math.min(6, j))], f = (q - c(i-1)[0]) / (c(i)[0] - c(i-1)[0]);
      const v = [1, 2, 3].map(n => { const a = c(i-2)[n], b = c(i-1)[n], d = c(i)[n], e = c(i+1)[n]; return .5*(2*b + (d-a)*f + (2*a-5*b+4*d-e)*f*f + (3*b-a-3*d+e)*f*f*f); }); if (back) v[0] *= -1;
      const h = Math.max(0, Math.min(1, (v[1] - 3) / 4.5)); return P({ a: 70 + h * 100, b: 180, g: 1, at: v, pole: [.9, lerp(-.9, .35, h), .5] }); } },
  pushup: { yaw: 52, pitch: 1, d: 2.4, push: 1, gz: 3.95, hot: ['chest', 'triceps'], warm: ['fdelt', 'abs', 'quads'], k: B([0, P({ lean: 62.5 })], [.42, P({ lean: 80 })], [.52, P({ lean: 80 })], [1, P({ lean: 62.5 })]) },
  deadlift: { yaw: 128, d: 2.6, hot: ['glutes', 'hams', 'lowback'], warm: ['quads', 'traps', 'forearms', 'lats'], k: B([0, low], [.4, P({ a: 12, l: .97 })], [.55, P({ a: 12, l: .97 })], [1, low]) },
  press: { yaw: 30, d: 2.8, tall: 1, hot: ['fdelt', 'sdelt', 'triceps'], warm: ['chest', 'traps', 'abs'], k: B([0, P({ ...rack, b: 180, v: 1 })], [.4, lock], [.55, lock], [1, P({ ...rack, b: 180, v: 1 })]) },
  pushpress: { yaw: 30, d: 2.4, tall: 1, hot: ['fdelt', 'sdelt', 'triceps'], warm: ['quads', 'glutes', 'traps', 'abs'], k: B([0, P({ ...rack, b: 180, v: 1 })], [.18, P({ ...rack, b: 180, v: 1, drop: 1.2, back: -.5, lean: 6 })], [.42, lock], [.56, lock], [1, P({ ...rack, b: 180, v: 1 })]) },
  thruster: { yaw: 34, d: 3.2, tall: 1, toe: 28, stance: 2.3, hot: ['quads', 'glutes', 'fdelt', 'sdelt'], warm: ['triceps', 'abs', 'adductors'], k: B([0, P({ ...rack, b: 180, v: 1 })], [.3, P({ ...deep, b: 180, v: 1 })], [.58, lock], [.7, lock], [1, P({ ...rack, b: 180, v: 1 })]) },
  snatch: { yaw: 60, d: 2.4, tall: 1, hot: ['glutes', 'hams', 'sdelt'], warm: ['traps', 'lowback', 'triceps', 'forearms'], k: B([0, hike], [.3, P({ a: 85, l: .85, b: 100 })], [.48, P({ a: 176, l: .98, b: 215 })], [.62, P({ a: 176, l: .98, b: 215 })], [1, hike]) },
  highpull: { yaw: 40, d: 2, hot: ['traps', 'sdelt', 'glutes'], warm: ['hams', 'biceps', 'forearms', 'upperback'], k: B([0, low], [.4, P({ a: 58, l: .36, b: 12, pole: [1, .55, .1] })], [.5, P({ a: 58, l: .36, b: 12, pole: [1, .55, .1] })], [1, low]) },
  plank: { yaw: 62, d: 3, push: 1, nobell: 1, gz: 4.5, hot: ['abs', 'obliques'], warm: ['fdelt', 'quads', 'glutes'], k: B([0, P({ lean: 74 })], [.5, P({ lean: 74.6 })], [1, P({ lean: 74 })]) }
};
/* One-arm moves: the left arm holds the bell, the right is free */
const fwd = [-.25, 0, 1], Q = o => P({ x: .1, th: [-1, 0, 0], bv: [0, -1, 0], fa: 4, fl: .93, fo: .9, ...o });
const rack1 = Q({ a: 92, l: .25, x: -.25, th: [-.72, .1, .7], bv: [.72, -.62, .12], pole: [.35, -1, .1] }), lock1 = Q({ a: 178, l: .99, x: 0, bv: [.25, -.62, -.72], pole: [.6, -.1, .6] }),
  low1 = Q({ drop: 2.1, back: -1.9, lean: 48, a: 2, l: .98, x: -1.1, fa: 30, fl: .8 }), hike1 = Q({ drop: 1.35, back: -2.3, lean: 62, a: -32, l: .98, x: -1.6, bv: [0, -.78, -.62], fa: -25, fo: 1.2 }), float1 = Q({ lean: -3, a: 88, l: .97, x: -1.3, bv: [0, 0, 1], fa: -12, fo: 1.3 });
const hangs = Q({ a: 2, l: .98, x: .55, th: fwd }), lie = { hip: [0, -7.25, -.6], lean: -90, look: .06, flat: 1, fL: [1.3, 0, 3.6], fR: [-1.3, 0, 3.6], nL: [.14, 1, .2], nR: [-.14, 1, .2] }, shut = (L, o) => P({ a: 90 - L, l: .46, g: 1, v: -1, b: -L, out: .15, ...o });
const push1 = o => P({ lean: 66, a: 0, th: [-1, 0, 0], bv: [0, -1, 0], at: [1.9, -5.6, 3.9], ft: [-1.9, -5.6, 3.9], ftH: [1, 0, 0], pole: [.5, .5, -1], fp: [-.5, .2, -1], ...o });
Object.assign(MV, {
  row1: { one: 1, yaw: 118, hi: 7.6, d: 2.2, hot: ['lats', 'upperback', 'biceps'], warm: ['traps', 'rdelt', 'forearms', 'lowback', 'hams', 'obliques'], k: B([0, Q({ ...hinge, a: 4, l: .96, th: fwd, ft: [-2.0, -3.2, 1.2] })], [.4, Q({ ...hinge, a: -24, l: .5, x: .3, th: fwd, ft: [-2.0, -3.2, 1.2], tw: 8 })], [.55, Q({ ...hinge, a: -24, l: .5, x: .3, th: fwd, ft: [-2.0, -3.2, 1.2], tw: 8 })], [1, Q({ ...hinge, a: 4, l: .96, th: fwd, ft: [-2.0, -3.2, 1.2] })]) },
  swing1: { ...MV.swing, one: 1, warm: ['lowback', 'quads', 'abs', 'obliques', 'forearms', 'lats'], k: B([0, hike1], [.42, float1], [.52, float1], [1, hike1]) },
  clean1: { ...MV.clean, one: 1, k: B([0, hike1], [.28, Q({ drop: .1, lean: 2, a: 24, l: .74, x: -.4, th: [-.8, 0, .6], bv: [.1, -1, .2] })], [.45, rack1], [.62, rack1], [1, hike1]) },
  press1: { ...MV.press, one: 1, warm: ['chest', 'traps', 'abs', 'obliques'], k: B([0, rack1], [.4, lock1], [.55, lock1], [1, rack1]) },
  pushpress1: { ...MV.pushpress, one: 1, k: B([0, rack1], [.18, { ...rack1, drop: 1.2, back: -.5, lean: 6 }], [.42, lock1], [.56, lock1], [1, rack1]) },
  thruster1: { ...MV.thruster, one: 1, k: B([0, rack1], [.3, { ...rack1, drop: 4.7, back: -1.8, lean: 26, fa: 75, fl: .9 }], [.58, lock1], [.7, lock1], [1, rack1]) },
  snatch1: { ...MV.snatch, one: 1, yaw: 48, k: B([0, hike1], [.28, Q({ a: 70, l: .72, x: -.3, bv: [0, -.3, 1] })], [.46, lock1], [.62, lock1], [1, hike1]) },
  highpull1: { ...MV.highpull, one: 1, k: B([0, hike1], [.4, Q({ a: 80, l: .42, x: .5, bv: [0, -.45, .9], pole: [1, .6, -.3] })], [.5, Q({ a: 80, l: .42, x: .5, bv: [0, -.45, .9], pole: [1, .6, -.3] })], [1, hike1]) },
  deadlift1: { ...MV.deadlift, one: 1, warm: ['quads', 'traps', 'forearms', 'obliques'], stance: 1.3, toe: 8, k: B([0, { ...hangs, drop: 2.6, back: -2, lean: 44, x: .9 }], [.4, hangs], [.55, hangs], [1, { ...hangs, drop: 2.6, back: -2, lean: 44, x: .9 }]) },
  lunge: { yaw: 62, d: 3, cz: -2.4, hot: ['quads', 'glutes'], warm: ['hams', 'adductors', 'calves', 'abs'], k: B([0, { ...rack, fL: [1.1, 0, 0], fR: [-1.1, 0, 0], pR: 0 }], [.42, { ...rack, drop: 3.9, back: -3.3, lean: 6, fL: [1.1, 0, 0], fR: [-1.1, 0, -7.4], pR: 58 }], [.55, { ...rack, drop: 3.9, back: -3.3, lean: 6, fL: [1.1, 0, 0], fR: [-1.1, 0, -7.4], pR: 58 }], [1, { ...rack, fL: [1.1, 0, 0], fR: [-1.1, 0, 0], pR: 0 }]) },
  sidelunge: { yaw: 18, d: 3, w: 7.4, hot: ['quads', 'glutes', 'adductors'], warm: ['hams', 'abs'], k: B([0, { ...rack, drop: .8, fL: [4.6, 0, 0], fR: [-4.6, 0, 0], yL: 14, yR: 14 }], [.42, { ...rack, drop: 3.1, back: -1.6, lean: 26, sx: 2.9, fL: [4.6, 0, 0], fR: [-4.6, 0, 0], yL: 14, yR: 14 }], [.55, { ...rack, drop: 3.1, back: -1.6, lean: 26, sx: 2.9, fL: [4.6, 0, 0], fR: [-4.6, 0, 0], yL: 14, yR: 14 }], [1, { ...rack, drop: .8, fL: [4.6, 0, 0], fR: [-4.6, 0, 0], yL: 14, yR: 14 }]) },
  sldl: { yaw: 112, d: 3.2, cz: -1.5, w: 8, hot: ['hams', 'glutes'], warm: ['lowback', 'abs', 'calves', 'forearms'], k: B([0, P({ a: 6, sx: .5, fL: [.9, 0, 0], fR: [-1, 0, -.6], pR: 25 })], [.45, P({ drop: .7, back: -1, lean: 76, a: 4, sx: .5, fL: [.9, 0, 0], fR: [-1, 6.2, -9], pR: 80, yR: 0, nR: [0, -1, .2] })], [.56, P({ drop: .7, back: -1, lean: 76, a: 4, sx: .5, fL: [.9, 0, 0], fR: [-1, 6.2, -9], pR: 80, yR: 0, nR: [0, -1, .2] })], [1, P({ a: 6, sx: .5, fL: [.9, 0, 0], fR: [-1, 0, -.6], pR: 25 })]) },
  windmill: { one: 1, tall: 1, yaw: 12, d: 4.4, hot: ['obliques', 'sdelt'], warm: ['hams', 'glutes', 'abs', 'triceps'], k: B([0, { ...lock1, tw: 0, hy: 0, sx: 0, drop: .35, back: 0, ft: [-3.0, .4, .6], fL: [2.6, 0, 0], fR: [-2.6, 0, 0], yL: -18, yR: 40 }], [.45, { ...lock1, lean: 72, hy: -62, tw: 62, sx: 1.0, drop: 1.0, back: -.7, face: 40, look: .25, ft: [-3.1, -6.3, 1.6], fL: [2.6, 0, 0], fR: [-2.6, 0, 0], yL: -18, yR: 40 }], [.58, { ...lock1, lean: 72, hy: -62, tw: 62, sx: 1.0, drop: 1.0, back: -.7, face: 40, look: .25, ft: [-3.1, -6.3, 1.6], fL: [2.6, 0, 0], fR: [-2.6, 0, 0], yL: -18, yR: 40 }], [1, { ...lock1, tw: 0, hy: 0, sx: 0, drop: .35, back: 0, ft: [-3.0, .4, .6], fL: [2.6, 0, 0], fR: [-2.6, 0, 0], yL: -18, yR: 40 }]) },
  situp: { yaw: 68, d: 3, hi: 2, w: 8.6, cz: -1, hot: ['abs'], warm: ['obliques', 'quads'], k: B([0, shut(-90, lie)], [.45, shut(-14, { ...lie, lean: -32, curl: 18, look: .5 })], [.55, shut(-14, { ...lie, lean: -32, curl: 18, look: .5 })], [1, shut(-90, lie)]) },
  twist: { yaw: 32, d: 3, hi: 1.4, w: 7, cz: 1, hot: ['obliques', 'abs'], warm: ['fdelt', 'quads', 'lowback'], k: B(...[[0, 1], [.1, 1], [.45, -1], [.6, -1], [.95, 1], [1, 1]].map(([t, q]) => [t, P({ hip: [0, -7.25, -.8], lean: -36, curl: 14, tw: 42 * q, ay: 58 * q, a: 42, l: .66, b: 10, g: 1, v: -1, look: .5, fL: [.9, 1, 4.6], fR: [-.9, 1, 4.6], nL: [.12, 1, .2], nR: [-.12, 1, .2] })])) },
  bridge: { yaw: 70, d: 2.8, hi: .5, w: 8.6, cz: -1, hot: ['glutes', 'hams'], warm: ['lowback', 'abs', 'quads'], k: B(...[[0, 0], [.4, 1], [.58, 1], [1, 0]].map(([t, q]) => { const L = -90 - 27 * q, y = -7.25 + 2.07 * q, z = -.9 - .5 * q; return [t, P({ ...lie, hip: [0, y, z], lean: L, at: [0, y + 1.75 - .2 * q, z - .9], b: 88 + 24 * q, pole: [1, -.1, -.2], fL: [1.4, 0, 3.4], fR: [-1.4, 0, 3.4] })]; })) },
  floorpress: { one: 1, yaw: 58, d: 2.8, hi: 2.5, w: 8.6, cz: -1, hot: ['chest', 'triceps'], warm: ['fdelt', 'forearms', 'abs'], k: B(...[[0, 0], [.42, 1], [.56, 1], [1, 0]].map(([t, q]) => [t, Q({ ...lie, a: 180, l: .42 + .55 * q, x: 1.0 - .9 * q, bv: [.7 - .3 * q, -.55, -.45], pole: [1, -.5, .35], ft: [-5.2, -7.9, -3.6], ftH: [0, 0, -1] })])) },
  goodmorning: { yaw: 118, d: 2.8, hot: ['hams', 'glutes', 'lowback'], warm: ['abs', 'upperback'], k: B([0, rack], [.45, shut(62, { drop: 1, back: -2.2, lean: 62 })], [.56, shut(62, { drop: 1, back: -2.2, lean: 62 })], [1, rack]) },
  calfraise: { yaw: 128, d: 2.2, hot: ['calves'], warm: ['quads', 'abs', 'forearms'], k: B(...[[0, 0], [.4, 1], [.58, 1], [1, 0]].map(([t, q]) => [t, P({ drop: -.92 * q, a: 8, fL: [1.2, 0, 0], fR: [-1.2, 0, 0], pL: 36 * q, pR: 36 * q })])) },
  jumpsquat: { yaw: 40, d: 2, tall: 0, hi: 11.5, hot: ['quads', 'glutes', 'calves'], warm: ['hams', 'abs'], k: B([0, { ...deep, fL: [2.2, 0, 0], fR: [-2.2, 0, 0], yL: 24, yR: 24, pL: 0, pR: 0 }], [.3, { ...rack, drop: -1, fL: [2, 0, 0], fR: [-2, 0, 0], yL: 24, yR: 24, pL: 38, pR: 38 }], [.45, { ...rack, drop: -2.4, fL: [2, 1.4, 0], fR: [-2, 1.4, 0], yL: 24, yR: 24, pL: 48, pR: 48 }], [.62, { ...rack, drop: -.5, fL: [2, 0, 0], fR: [-2, 0, 0], yL: 24, yR: 24, pL: 20, pR: 20 }], [1, { ...deep, fL: [2.2, 0, 0], fR: [-2.2, 0, 0], yL: 24, yR: 24, pL: 0, pR: 0 }]) },
  carry: { one: 1, yaw: 40, d: 2.4, hot: ['forearms', 'obliques', 'traps'], warm: ['abs', 'glutes', 'quads', 'calves'], k: B(...[[0, 0, 0], [.25, 1, 0], [.5, 0, 0], [.75, 0, 1], [1, 0, 0]].map(([t, l, q]) => [t, { ...hangs, fL: [1, 2.6 * l, 2.4 * l], fR: [-1, 2.6 * q, 2.4 * q], pL: 18 * l, pR: 18 * q, fa: -14 + 30 * l, x: .75 }])) },
  climber: { push: 1, nobell: 1, gz: 4.5, yaw: 60, d: 1.3, hot: ['abs', 'obliques'], warm: ['quads', 'fdelt', 'chest'], k: B(...[[0, 1, 0], [.5, 0, 1], [1, 1, 0]].map(([t, l, q]) => { const f = (x, v) => [x, .1 * v, -7.6 + 6.2 * v]; return [t, P({ lean: 72, fL: f(.8, l), fR: f(-.8, q), pL: 62, pR: 62, yL: 0, yR: 0, nL: [.15, -.5, 1], nR: [-.15, -.5, 1] })]; })) },
  renegade: { push: 1, one: 1, two: 1, wide: 2, yaw: 62, d: 2.6, hot: ['lats', 'upperback', 'abs'], warm: ['obliques', 'biceps', 'triceps', 'chest'], k: B([0, push1({})], [.42, push1({ at: [2.1, -2.9, 2.2], tw: 8 })], [.55, push1({ at: [2.1, -2.9, 2.2], tw: 8 })], [1, push1({})]) }
});
const NAMES = { chest: 'chest', fdelt: 'front shoulders', sdelt: 'side shoulders', rdelt: 'rear shoulders', biceps: 'biceps', triceps: 'triceps', forearms: 'forearms', abs: 'abs', obliques: 'sides of the waist', lats: 'lats', traps: 'traps', lowback: 'lower back', glutes: 'glutes', quads: 'quads', hams: 'hamstrings', calves: 'calves', adductors: 'inner thighs', upperback: 'upper back' };

/* Drawing */
const VS = `#version 300 es
precision highp float;layout(location=0)in vec4 p;layout(location=1)in vec4 n;layout(location=2)in vec2 uv;layout(location=3)in uvec4 bi;layout(location=4)in vec4 bw;
uniform vec4 B[78];uniform mat4 VP;uniform float S;uniform bool sk;uniform vec3 O;uniform mat3 K;out vec3 N,W;out vec2 U;
void main(){vec3 P=p.xyz*S;vec3 q=vec3(0),m=vec3(0);
if(sk){for(int i=0;i<4;i++){int b=int(bi[i])*3;float w=bw[i];vec4 v=vec4(P,1);q+=w*vec3(dot(B[b],v),dot(B[b+1],v),dot(B[b+2],v));m+=w*vec3(dot(B[b].xyz,n.xyz),dot(B[b+1].xyz,n.xyz),dot(B[b+2].xyz,n.xyz));}}
else{q=K*p.xyz+O;m=K*n.xyz;}
N=m;W=q;U=uv;gl_Position=VP*vec4(q,1);}`;
const FS = `#version 300 es
precision highp float;in vec3 N,W;in vec2 U;uniform sampler2D I,T;uniform float A[20];uniform vec3 eye,bellC,hot,warm;uniform int kind;uniform float pulse;out vec4 o;
void main(){
if(kind==2){float d=length(U);float a=.34*(1.-smoothstep(.15,1.,d));o=vec4(0,0,0,a);return;}
vec3 n=normalize(N),v=normalize(eye-W),c;float gloss=.12,sh=24.;
if(kind==0){vec3 t=texture(T,U).rgb;int g=int(texture(I,U).r*255./12.+.5);
 vec3 dx=dFdx(W),dy=dFdy(W),r1=cross(dy,n),r2=cross(n,dx);float det=dot(dx,r1);vec2 ux=dFdx(U),uy=dFdy(U);vec2 e=vec2(texture(T,U+ux*.5).b-texture(T,U-ux*.5).b,texture(T,U+uy*.5).b-texture(T,U-uy*.5).b)*.11*step(max(length(ux),length(uy)),.1);
 vec3 gr=sign(det)*(e.x*r1+e.y*r2);n=normalize(abs(det)*n-gr+n*1e-7);
 float a=A[g];vec3 skin=vec3(.80,.765,.73),mus=vec3(.70,.60,.565);c=mix(skin,mus,t.g*.75);
 vec3 hi=mix(warm,hot,smoothstep(.45,.9,a));c=mix(c,hi,t.g*smoothstep(0.,.3,a)*(.9+.1*pulse));c*=mix(.62,1.,smoothstep(.05,.55,t.b)*.9+.1+(1.-t.g)*.5);gloss=.16+.14*t.g;sh=30.;}
else{c=bellC;gloss=.5;sh=40.;}
vec3 K=normalize(vec3(.45,.75,.6)),F=normalize(vec3(-.8,.15,.35)),Bk=normalize(vec3(-.2,.35,-.95));mat3 cam=mat3(normalize(cross(vec3(0,1,0),v)),vec3(0,1,0),v);
K=normalize(cam*K);F=normalize(cam*F);Bk=normalize(cam*Bk);
float k=max(dot(n,K),0.),f=max(dot(n,F),0.),b=max(dot(n,Bk),0.),h=.5+.5*n.y;
vec3 L=vec3(1.,.97,.93)*k*.92+vec3(.75,.82,1.)*f*.28+vec3(.85,.9,1.)*b*.5+mix(vec3(.17,.15,.17),vec3(.34,.35,.39),h);
vec3 q=c*L+gloss*pow(max(dot(n,normalize(K+v)),0.),sh)*vec3(1);q+=pow(1.-max(dot(n,v),0.),3.5)*.14;
o=vec4(pow(clamp(q,0.,1.),vec3(.92)),1);}`;
let gl, cv, pr, u = {}, vaoB, vaoK, vaoS, nK, texI, texT, sI, sT;
function prog() {
  const s = (t, x) => { const q = gl.createShader(t); gl.shaderSource(q, x); gl.compileShader(q); if (!gl.getShaderParameter(q, gl.COMPILE_STATUS)) throw Error(gl.getShaderInfoLog(q)); return q; };
  pr = gl.createProgram(); gl.attachShader(pr, s(gl.VERTEX_SHADER, VS)); gl.attachShader(pr, s(gl.FRAGMENT_SHADER, FS)); gl.linkProgram(pr); if (!gl.getProgramParameter(pr, gl.LINK_STATUS)) throw Error(gl.getProgramInfoLog(pr));
  for (const n of ['B', 'VP', 'S', 'sk', 'O', 'K', 'I', 'T', 'A', 'eye', 'bellC', 'hot', 'warm', 'kind', 'pulse']) u[n] = gl.getUniformLocation(pr, n);
}
function bellMesh() { // ball, flat base and a bent handle; the handle's grip sits at the origin, the ball hangs below
  const v = [], ix = [], R = 1.08, cy = -1.95, push = (p, n) => (v.push(...p, 1, ...n, 0, 0, 0), v.length / 10 - 1);
  const ny = 28, nx = 36; for (let i = 0; i <= ny; i++) for (let j = 0; j <= nx; j++) { const a = i / ny * Math.PI, b = j / nx * 2 * Math.PI, n = [Math.sin(a)*Math.cos(b), Math.cos(a), Math.sin(a)*Math.sin(b)], flat = n[1] < -.86; push([n[0]*R, flat ? cy - .86*R : cy + n[1]*R, n[2]*R], flat ? [0, -1, 0] : n); if (i && j) { const q = v.length / 10 - 1; ix.push(q, q-1, q-nx-2, q, q-nx-2, q-nx-1); } }
  const path = [], N = 40; for (let i = 0; i <= N; i++) { const t = i / N * 2 - 1, s = Math.abs(t); let x, y; if (s < .36) { x = t / .36 * .5; y = 0; } else { const f = (s - .36) / .64, a = Math.min(1, f / .45) * Math.PI / 2; x = .5 + .3 * Math.sin(a) - Math.max(0, f - .45) * .12; y = -.3 * (1 - Math.cos(a)) - Math.max(0, f - .45) * 1.75; x *= Math.sign(t); } path.push([x, y, 0]); }
  const m = 14, r = .17; path.forEach((c, i) => { const d = norm(sub(path[Math.min(N, i+1)], path[Math.max(0, i-1)])), a = [0, 0, 1], b = cross(d, a); for (let j = 0; j <= m; j++) { const w = j / m * 2 * Math.PI, n = add(mul(a, Math.cos(w)), mul(b, Math.sin(w))); push(add(c, mul(n, r)), n); if (i && j) { const q = v.length / 10 - 1; ix.push(q, q-1, q-m-2, q, q-m-2, q-m-1); } } });
  return [new Float32Array(v), new Uint16Array(ix)];
}
function flatVAO([v, ix]) {
  const a = gl.createVertexArray(); gl.bindVertexArray(a); gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, v, gl.STATIC_DRAW);
  [[0, 4, 0], [1, 4, 16], [2, 2, 32]].forEach(([l, n, o]) => { gl.enableVertexAttribArray(l); gl.vertexAttribPointer(l, n, gl.FLOAT, false, 40, o); }); gl.vertexAttribI4ui(3, 0, 0, 0, 0);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, ix, gl.STATIC_DRAW); return a;
}
let ready;
const load = base => ready ??= (async () => {
  rig = null;
  cv = document.createElement('canvas'); gl = cv.getContext('webgl2', { alpha: true, antialias: true, premultipliedAlpha: true, preserveDrawingBuffer: false, powerPreference: 'high-performance' }); if (!gl) throw Error('no webgl2');
  cv.addEventListener('webglcontextlost', e => { e.preventDefault(); gl = null; ready = undefined; });
  const [buf, img] = await Promise.all([fetch(base + 'body.bin').then(r => { if (!r.ok) throw Error('body'); return r.arrayBuffer(); }), new Promise((ok, no) => { const i = new Image; i.onload = () => ok(i); i.onerror = no; i.src = base + 'muscles.png'; })]);
  const hl = new DataView(buf).getUint32(0, true); rig = JSON.parse(new TextDecoder().decode(new Uint8Array(buf, 4, hl))); rest = Object.fromEntries(rig.bones.map((b, i) => [b, rig.rest[i]]));
  prog(); let o = 4 + hl; const n = rig.n, part = s => { const b = new Uint8Array(buf, o, s); o += s; return b; };
  vaoB = gl.createVertexArray(); gl.bindVertexArray(vaoB);
  const attr = (l, c, t, nm, sz, int) => { gl.bindBuffer(gl.ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ARRAY_BUFFER, part(sz * n), gl.STATIC_DRAW); gl.enableVertexAttribArray(l); int ? gl.vertexAttribIPointer(l, c, t, 0, 0) : gl.vertexAttribPointer(l, c, t, nm, 0, 0); };
  attr(0, 4, gl.SHORT, true, 8); attr(1, 4, gl.BYTE, true, 4); attr(2, 2, gl.UNSIGNED_SHORT, true, 4); attr(3, 4, gl.UNSIGNED_BYTE, false, 4, 1); attr(4, 4, gl.UNSIGNED_BYTE, true, 4);
  gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, gl.createBuffer()); gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, part(rig.i * 2), gl.STATIC_DRAW);
  const k = bellMesh(); nK = k[1].length; vaoK = flatVAO(k); const q = []; for (const [x, z] of [[-1,-1],[1,-1],[1,1],[-1,1]]) q.push(x*5.4, 0, z*5.4, 1, 0, 1, 0, 0, x, z); vaoS = flatVAO([new Float32Array(q), new Uint16Array([0,2,1,0,3,2])]); gl.bindVertexArray(null);
  gl.pixelStorei(gl.UNPACK_COLORSPACE_CONVERSION_WEBGL, gl.NONE); gl.pixelStorei(gl.UNPACK_FLIP_Y_WEBGL, true);
  texT = gl.createTexture(); gl.bindTexture(gl.TEXTURE_2D, texT); gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, img); gl.generateMipmap(gl.TEXTURE_2D);
  const sm = (a, b) => { const s = gl.createSampler(); gl.samplerParameteri(s, gl.TEXTURE_MIN_FILTER, a); gl.samplerParameteri(s, gl.TEXTURE_MAG_FILTER, b); return s; }; sI = sm(gl.NEAREST, gl.NEAREST); sT = sm(gl.LINEAR_MIPMAP_LINEAR, gl.LINEAR);
})();
const rgb = h => [1, 3, 5].map(i => parseInt(h.slice(i, i+2), 16) / 255);
/* Draw one frame of a move into a 2D canvas */
function draw(ctx, id, t, o = {}) {
  const m = typeof id == 'object' ? capMove(id) : MV[id], cw = ctx.canvas.width, ch = ctx.canvas.height, ss = cw > 420 ? 1 : 2, W = Math.round(cw * ss), H = Math.round(ch * ss); if (!gl || !m || !cw) return false;
  if (ss == 1 ? cv.width != W || cv.height != H : cv.width < W || cv.height < H) { cv.width = W; cv.height = H; }
  const s = m.cap ? solveCap(m.cap, t) : solve(at(m, t), m), mats = new Float32Array(312); rig.bones.forEach((b, i) => { const { R, p } = s.M[b], q = sub(p, ap(R, R0(b))); for (let r = 0; r < 3; r++) mats.set([R[0][r], R[1][r], R[2][r], q[r]], i*12 + r*4); });
  const ya = ((o.yaw ?? m.yaw)) * D2R, pi = (o.pitch ?? m.pitch ?? 8) * D2R, lo = rig.floor - .4, hi = m.hi ?? (m.push ? 1.5 : m.tall ? 14.6 : 10), cy = (lo + hi) / 2, cz = m.cz ?? (m.push ? 0 : .2), fov = 24 * D2R, asp = W / H, hh = Math.max((hi - lo) / 2, (m.w ?? (m.push ? 9.6 : 6.6)) / asp), dist = hh / Math.tan(fov / 2) + 3;
  const T = [0, cy, cz], E = add(T, [dist * Math.sin(ya) * Math.cos(pi), dist * Math.sin(pi), dist * Math.cos(ya) * Math.cos(pi)]), z = norm(sub(E, T)), x = norm(cross([0, 1, 0], z)), y = cross(z, x), f = 1 / Math.tan(fov / 2), n = dist - 22, fa = dist + 22, A = (fa + n) / (n - fa), Bb = 2 * fa * n / (n - fa);
  const V = [[x[0], x[1], x[2], -dot(x, E)], [y[0], y[1], y[2], -dot(y, E)], [z[0], z[1], z[2], -dot(z, E)]], VP = new Float32Array(16); for (let c = 0; c < 4; c++) { VP[c*4] = V[0][c] * f / asp; VP[c*4+1] = V[1][c] * f; VP[c*4+2] = A * V[2][c] + (c == 3 ? Bb : 0); VP[c*4+3] = -V[2][c]; }
  gl.viewport(0, cv.height - H, W, H); gl.enable(gl.SCISSOR_TEST); gl.scissor(0, cv.height - H, W, H); gl.clearColor(0, 0, 0, 0); gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT); gl.useProgram(pr); gl.enable(gl.DEPTH_TEST);
  gl.activeTexture(gl.TEXTURE0); gl.bindTexture(gl.TEXTURE_2D, texT); gl.bindSampler(0, sI); gl.activeTexture(gl.TEXTURE1); gl.bindTexture(gl.TEXTURE_2D, texT); gl.bindSampler(1, sT); gl.uniform1i(u.I, 0); gl.uniform1i(u.T, 1);
  const act = new Float32Array(20); rig.groups.forEach((g, i) => act[i] = m.hot.includes(g) ? 1 : m.warm.includes(g) ? .4 : 0);
  gl.uniformMatrix4fv(u.VP, false, VP); gl.uniform4fv(u.B, mats); gl.uniform1f(u.S, rig.s); gl.uniform3fv(u.eye, E); gl.uniform1fv(u.A, act); gl.uniform3fv(u.hot, [.86, .11, .09]); gl.uniform3fv(u.warm, [.95, .60, .36]); gl.uniform1f(u.pulse, 1);
  gl.enable(gl.BLEND); gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA); gl.depthMask(false); gl.uniform1i(u.sk, 0); gl.uniform1i(u.kind, 2); gl.uniform3f(u.O, 0, rig.floor - .02, m.cz ?? (m.push ? .5 : .2)); gl.uniformMatrix3fv(u.K, false, [1, 0, 0, 0, 1, 0, 0, 0, 1]); gl.bindVertexArray(vaoS); gl.drawElements(gl.TRIANGLES, 6, gl.UNSIGNED_SHORT, 0); gl.depthMask(true); gl.disable(gl.BLEND);
  gl.uniform1i(u.kind, 0); gl.uniform1i(u.sk, 1); gl.bindVertexArray(vaoB); gl.drawElements(gl.TRIANGLES, rig.i, gl.UNSIGNED_SHORT, 0);
  for (const k of s.bells) { gl.uniform1i(u.kind, 1); gl.uniform1i(u.sk, 0); gl.uniform3fv(u.bellC, rgb(o.bell || '#ffd91a')); gl.uniform3fv(u.O, k.C); gl.uniformMatrix3fv(u.K, false, k.K.flat()); gl.bindVertexArray(vaoK); gl.drawElements(gl.TRIANGLES, nK, gl.UNSIGNED_SHORT, 0); }
  gl.bindVertexArray(null); gl.disable(gl.SCISSOR_TEST); ctx.globalCompositeOperation = 'copy'; ctx.imageSmoothingEnabled = ss != 1; ctx.drawImage(cv, 0, 0, W, H, 0, 0, cw, ch); return true;
}
return { load, draw, has: id => typeof id == 'object' ? !!id : Object.prototype.hasOwnProperty.call(MV, id), move: id => typeof id == 'object' ? capMove(id) : MV[id], groups: NAMES, names: l => l.map(g => NAMES[g]) };
})();
