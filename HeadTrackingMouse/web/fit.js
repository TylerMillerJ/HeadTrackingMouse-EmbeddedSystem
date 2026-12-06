// HeadMouse calibration math. No browser APIs here, so it can be tested with Node.
//
// Conventions (the firmware uses the same ones):
//   q = [w, x, y, z] rotates sensor axes into world axes. World Z is up.
//   fwd = the head's forward direction written in sensor axes.
//   heading = atan2(F.y, F.x) and elevation = asin(F.z), where F = q applied to fwd.
//   yaw = heading - yawCenter (wrapped to -pi..pi), pitch = elevation - pitch0.
//   Screen point, in pixels from the screen center (x right, y down):
//     x = dist * tan(gainX * yaw)
//     y = dist * tan(gainY * pitch) / cos(gainX * yaw)

export const DEG = Math.PI / 180;

// ---------------------------------------------------------------- vectors and quaternions
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const scale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const norm = (a) => Math.hypot(a[0], a[1], a[2]);
const unit = (a) => scale(a, 1 / norm(a));

export function qMul(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}
export const qConj = (q) => [q[0], -q[1], -q[2], -q[3]];

function qNormalize(q) {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  return q.map((v) => v / n);
}

// Rotate sensor-frame vector v into the world frame (same matrix as the firmware's rotateToWorld).
export function rotate(q, v) {
  const [w, x, y, z] = q;
  return [
    (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2],
    2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2],
    2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2],
  ];
}
const rotateInv = (q, v) => rotate(qConj(q), v);

// Average of nearby quaternions (sign-aligned sum, normalized).
function qMean(qs) {
  const ref = qs[0];
  const s = [0, 0, 0, 0];
  for (const q of qs) {
    const sign = q[0] * ref[0] + q[1] * ref[1] + q[2] * ref[2] + q[3] * ref[3] < 0 ? -1 : 1;
    for (let i = 0; i < 4; i++) s[i] += sign * q[i];
  }
  return qNormalize(s);
}

// Rotation vector (axis * angle, rad) of a unit quaternion.
function qToRotVec(q) {
  if (q[0] < 0) q = q.map((v) => -v);
  const s = Math.hypot(q[1], q[2], q[3]);
  if (s < 1e-9) return [0, 0, 0];
  const angle = 2 * Math.atan2(s, q[0]);
  return [(q[1] / s) * angle, (q[2] / s) * angle, (q[3] / s) * angle];
}

export const wrapPi = (a) => {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
};

export function headAngles(q, fwd) {
  const f = rotate(q, fwd);
  return { heading: Math.atan2(f[1], f[0]), elevation: Math.asin(Math.max(-1, Math.min(1, f[2]))) };
}

// ---------------------------------------------------------------- the 3D ray model
// Each direction has its own gain, because people turn further to one side than the other.
// gainX is used when yaw >= 0, gainXNeg when yaw < 0 (same for pitch). Same as the firmware.
export function modelPoint(m, yaw, pitch) {
  const LIM = 1.4;
  const gx = yaw >= 0 ? m.gainX : m.gainXNeg;
  const gy = pitch >= 0 ? m.gainY : m.gainYNeg;
  const ax = Math.max(-LIM, Math.min(LIM, gx * yaw));
  const ay = Math.max(-LIM, Math.min(LIM, gy * pitch));
  return { x: m.dist * Math.tan(ax), y: (m.dist * Math.tan(ay)) / Math.cos(ax) };
}

// Head turn (degrees) from the center to each screen edge for a model.
export function edgesFromModel(m, screenW, screenH) {
  const hx = Math.atan(screenW / 2 / m.dist) / DEG, hy = Math.atan(screenH / 2 / m.dist) / DEG;
  const posIsRight = m.gainX > 0, posIsDown = m.gainY > 0;
  return {
    left: hx / Math.abs(posIsRight ? m.gainXNeg : m.gainX),
    right: hx / Math.abs(posIsRight ? m.gainX : m.gainXNeg),
    up: hy / Math.abs(posIsDown ? m.gainYNeg : m.gainY),
    down: hy / Math.abs(posIsDown ? m.gainY : m.gainYNeg),
  };
}

// Inverse of edgesFromModel: new gains (signs kept from m) for wanted edge angles in degrees.
export function gainsFromEdges(m, screenW, screenH, e) {
  const hx = Math.atan(screenW / 2 / m.dist), hy = Math.atan(screenH / 2 / m.dist);
  const posIsRight = m.gainX > 0, posIsDown = m.gainY > 0;
  const sx = Math.sign(m.gainX) || 1, sy = Math.sign(m.gainY) || -1;
  return {
    gainX: sx * hx / ((posIsRight ? e.right : e.left) * DEG),
    gainXNeg: sx * hx / ((posIsRight ? e.left : e.right) * DEG),
    gainY: sy * hy / ((posIsDown ? e.down : e.up) * DEG),
    gainYNeg: sy * hy / ((posIsDown ? e.up : e.down) * DEG),
  };
}

// ---------------------------------------------------------------- data helpers
// samples: [{t, q}] with t in ms (page clock). segments: [{kind, name, t0, t1, target(t) -> {x,y}}]
function samplesIn(samples, t0, t1) {
  return samples.filter((s) => s.t >= t0 && s.t < t1);
}

// Settled part of a hold: skip the first `skip` ms after the dot jumps.
function holdQuat(samples, seg, skip) {
  const s = samplesIn(samples, seg.t0 + skip, seg.t1);
  if (s.length < 5) throw new Error(`Not enough data in step "${seg.name}". Check the Bluetooth connection.`);
  return qMean(s.map((x) => x.q));
}

// ---------------------------------------------------------------- step 1: head forward direction
// The nod axis comes from center->top and center->bottom rotations. The up axis comes from
// gravity at the center holds. Forward = up x nodAxis.
export function findForward(samples, segments, skip = 900) {
  const reps = new Map();
  for (const seg of segments) {
    if (seg.kind !== 'hold' || seg.rep == null) continue;
    if (!reps.has(seg.rep)) reps.set(seg.rep, {});
    reps.get(seg.rep)[seg.name] = holdQuat(samples, seg, skip);
  }
  let nod = [0, 0, 0];
  let up = [0, 0, 0];
  let n = 0;
  for (const r of reps.values()) {
    if (!r.center || !r.top || !r.bottom) continue;
    const toTop = qToRotVec(qMul(qConj(r.center), r.top));       // body-frame rotation center -> top
    const toBottom = qToRotVec(qMul(qConj(r.center), r.bottom));
    nod = add(nod, sub(toTop, toBottom));
    up = add(up, rotateInv(r.center, [0, 0, 1]));
    n++;
  }
  if (n === 0) throw new Error('Calibration data is missing the center/top/bottom steps.');
  const nodAngle = norm(nod) / (2 * n);
  if (nodAngle < 3 * DEG) {
    throw new Error('Your head barely moved up and down. Tilt your head (not just your eyes) toward the top and bottom edges, then try again.');
  }
  up = unit(up);
  let axis = unit(nod);
  axis = unit(sub(axis, scale(up, dot(axis, up))));
  const fwd = unit(cross(up, axis));
  return { fwd, nodAngleDeg: nodAngle / DEG };
}

// ---------------------------------------------------------------- step 2: head angles over time
// Uses the center holds as anchors. Between anchors the center is interpolated in time, which
// cancels slow yaw drift of the gyro during calibration.
export function anglesOverTime(samples, segments, fwd, skip = 900) {
  const anchors = [];
  for (const seg of segments) {
    if (seg.kind !== 'hold' || seg.name !== 'center') continue;
    const s = samplesIn(samples, seg.t0 + skip, seg.t1);
    if (s.length < 5) continue;
    const a = headAngles(qMean(s.map((x) => x.q)), fwd);
    anchors.push({ t: (seg.t0 + seg.t1) / 2, heading: a.heading, elevation: a.elevation });
  }
  if (anchors.length === 0) throw new Error('No center steps recorded.');
  for (let i = 1; i < anchors.length; i++) {
    anchors[i].heading = anchors[i - 1].heading + wrapPi(anchors[i].heading - anchors[i - 1].heading);
  }
  const centerAt = (t) => {
    if (t <= anchors[0].t) return anchors[0];
    const last = anchors[anchors.length - 1];
    if (t >= last.t) return last;
    let i = 1;
    while (anchors[i].t < t) i++;
    const a = anchors[i - 1], b = anchors[i];
    const k = (t - a.t) / (b.t - a.t);
    return { heading: a.heading + k * (b.heading - a.heading), elevation: a.elevation + k * (b.elevation - a.elevation) };
  };
  const out = samples.map((s) => {
    const a = headAngles(s.q, fwd);
    const c = centerAt(s.t);
    return { t: s.t, yaw: wrapPi(a.heading - c.heading), pitch: a.elevation - c.elevation };
  });
  const pitch0 = anchors.reduce((acc, a) => acc + a.elevation, 0) / anchors.length;
  return { angles: out, pitch0 };
}

// ---------------------------------------------------------------- small statistics helpers
const mean = (a) => a.reduce((x, y) => x + y, 0) / Math.max(1, a.length);
const median = (a) => { const b = [...a].sort((x, y) => x - y); return b.length ? b[Math.floor(b.length / 2)] : NaN; };
const quantile = (a, q) => { const b = [...a].sort((x, y) => x - y); return b.length ? b[Math.min(b.length - 1, Math.floor(q * b.length))] : NaN; };
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

// Linear interpolation of the angle trace at time t.
function makeSampler(angles) {
  let j = 0;
  return (t) => {
    while (j > 0 && angles[j].t > t) j--;
    while (j < angles.length - 2 && angles[j + 1].t <= t) j++;
    const a = angles[j], b = angles[Math.min(j + 1, angles.length - 1)];
    if (b.t === a.t) return a;
    const k = clamp((t - a.t) / (b.t - a.t), 0, 1);
    return { yaw: a.yaw + k * (b.yaw - a.yaw), pitch: a.pitch + k * (b.pitch - a.pitch) };
  };
}

// Exponential smoothing exactly like the firmware: s = a*s + (1-a)*x, at 100 Hz.
function ema(xs, a) {
  const out = new Array(xs.length);
  let v = xs[0];
  for (let i = 0; i < xs.length; i++) { v = a * v + (1 - a) * xs[i]; out[i] = v; }
  return out;
}

// Centered moving average (no lag): the movement you meant, without the shake on top.
function centeredAverage(xs, half) {
  const out = new Array(xs.length);
  for (let i = 0; i < xs.length; i++) {
    let sum = 0, n = 0;
    for (let k = Math.max(0, i - half); k <= Math.min(xs.length - 1, i + half); k++) { sum += xs[k]; n++; }
    out[i] = sum / n;
  }
  return out;
}

// ---------------------------------------------------------------- step 3: your edges
// The edge you believe in = the median head angle over the settled part of all 3 reps.
function learnEdges(angles, segments, skip) {
  const vals = { center: [[], []], left: [], right: [], top: [], bottom: [] };
  for (const seg of segments) {
    if (seg.kind !== 'hold' || seg.rep == null) continue;
    const s = angles.filter((a) => a.t >= seg.t0 + skip && a.t < seg.t1);
    if (seg.name === 'left' || seg.name === 'right') vals[seg.name].push(...s.map((a) => a.yaw));
    if (seg.name === 'top' || seg.name === 'bottom') vals[seg.name].push(...s.map((a) => a.pitch));
  }
  const e = { left: median(vals.left), right: median(vals.right), top: median(vals.top), bottom: median(vals.bottom) };
  for (const k of ['left', 'right', 'top', 'bottom']) {
    if (!isFinite(e[k])) throw new Error(`No data for the ${k} edge. Check the Bluetooth connection and try again.`);
  }
  const tooSmall = [];
  if (Math.abs(e.left) < 2 * DEG) tooSmall.push('left');
  if (Math.abs(e.right) < 2 * DEG) tooSmall.push('right');
  if (Math.abs(e.top) < 2 * DEG) tooSmall.push('top');
  if (Math.abs(e.bottom) < 2 * DEG) tooSmall.push('bottom');
  if (tooSmall.length) {
    throw new Error(`Your head turned less than 2° toward the ${tooSmall.join(', ')} edge. The glasses only measure head turning, so point your nose at each dot and try again.`);
  }
  if (Math.sign(e.left) === Math.sign(e.right) || Math.sign(e.top) === Math.sign(e.bottom)) {
    throw new Error('Left and right (or top and bottom) came out on the same side. Try again and point your nose at each dot.');
  }
  return e;
}

// Gains that put each of your edge angles exactly on that screen edge (the dots' positions).
function gainsForDist(edges, targets, dist) {
  const g = (x, ang) => Math.atan(x / dist) / ang;
  const gR = g(targets.right, edges.right), gL = g(targets.left, edges.left);
  const gT = g(targets.top, edges.top), gB = g(targets.bottom, edges.bottom);
  return {
    dist,
    gainX: edges.right > 0 ? gR : gL, gainXNeg: edges.right > 0 ? gL : gR,
    gainY: edges.bottom > 0 ? gB : gT, gainYNeg: edges.bottom > 0 ? gT : gB,
  };
}

// ---------------------------------------------------------------- step 4: distance (curve shape)
// Your edges fix where the screen ends. The distance sets how the cursor speeds up toward the
// edges (the tan() curve). It is picked so the circle and sweeps match best.
function trackPairs(angles, segments, lagMs, skip = 700) {
  const at = makeSampler(angles);
  const pairs = [];
  for (const seg of segments) {
    if (seg.kind !== 'track') continue;
    for (let t = seg.t0 + skip; t < seg.t1; t += 10) {
      const p = seg.target(t);
      const a = at(t + lagMs);
      pairs.push({ yaw: a.yaw, pitch: a.pitch, x: p.x, y: p.y });
    }
  }
  return pairs;
}

function rmsError(pairs, m) {
  let sum = 0;
  for (const p of pairs) {
    const q = modelPoint(m, p.yaw, p.pitch);
    sum += (q.x - p.x) ** 2 + (q.y - p.y) ** 2;
  }
  return Math.sqrt(sum / Math.max(1, pairs.length));
}

function bestDist(pairs, edges, targets, screenW) {
  let best = null;
  for (let i = 0; i <= 60; i++) {
    const dist = screenW * 0.5 * Math.pow(3 / 0.5, i / 60);
    const m = gainsForDist(edges, targets, dist);
    // soft preference for one screen width when the data can't tell
    const score = rmsError(pairs, m) + 15 * Math.log2(dist / screenW) ** 2;
    if (!best || score < best.score) best = { score, m };
  }
  return best.m;
}

// ---------------------------------------------------------------- step 5: how you move smoothly
// For the circle and sweeps: the shake on top of your movement, your speed, and the smoothing
// that best removes the shake without adding too much delay.
function learnSmoothMotion(angles, segments) {
  const at = makeSampler(angles);
  let best = null;
  const traces = [];
  for (const seg of segments) {
    if (seg.kind !== 'track') continue;
    const yaw = [], pitch = [];
    for (let t = seg.t0 + 700; t < seg.t1; t += 10) { const a = at(t); yaw.push(a.yaw); pitch.push(a.pitch); }
    if (yaw.length > 60) traces.push({ yaw, pitch, refYaw: centeredAverage(yaw, 12), refPitch: centeredAverage(pitch, 12) });
  }
  if (!traces.length) return { smoothing: 0.75, moveJitterDeg: NaN, speedLowDps: NaN, speedHighDps: NaN };

  const jit = [], speeds = [];
  for (const tr of traces) {
    for (let i = 0; i < tr.yaw.length; i++) jit.push(Math.hypot(tr.yaw[i] - tr.refYaw[i], tr.pitch[i] - tr.refPitch[i]));
    for (let i = 1; i < tr.yaw.length; i++) {
      speeds.push(Math.hypot(tr.refYaw[i] - tr.refYaw[i - 1], tr.refPitch[i] - tr.refPitch[i - 1]) / 0.01 / DEG);
    }
  }
  for (let a = 0; a <= 0.951; a += 0.05) {
    let sum = 0, n = 0;
    for (const tr of traces) {
      const fy = ema(tr.yaw, a), fp = ema(tr.pitch, a);
      for (let i = 30; i < fy.length; i++) { sum += (fy[i] - tr.refYaw[i]) ** 2 + (fp[i] - tr.refPitch[i]) ** 2; n++; }
    }
    const err = Math.sqrt(sum / n);
    if (!best || err < best.err) best = { a, err };
  }
  return {
    smoothing: clamp(Math.round(best.a * 100) / 100, 0, 0.95),
    moveJitterDeg: Math.sqrt(mean(jit.map((v) => v * v))) / DEG,
    speedLowDps: quantile(speeds, 0.1),
    speedHighDps: quantile(speeds, 0.9),
  };
}

// ---------------------------------------------------------------- step 6: how still "still" is for you
// For every dot you held: how much the head still moves (after the given smoothing), and how fast.
function learnStillness(angles, samples, segments, smoothing, skip) {
  const dev = [], devRaw = [], speed = [];
  for (const seg of segments) {
    if (seg.kind !== 'hold') continue;
    const s = angles.filter((a) => a.t >= seg.t0 + skip && a.t < seg.t1);
    if (s.length < 20) continue;
    // remove slow drift inside the hold with a straight-line fit, keep the shake
    const detrend = (vals) => {
      const ts = s.map((a) => a.t), mt = mean(ts), mv = mean(vals);
      let num = 0, den = 0;
      for (let i = 0; i < vals.length; i++) { num += (ts[i] - mt) * (vals[i] - mv); den += (ts[i] - mt) ** 2; }
      const k = den ? num / den : 0;
      return vals.map((v, i) => v - mv - k * (ts[i] - mt));
    };
    const y = detrend(s.map((a) => a.yaw)), p = detrend(s.map((a) => a.pitch));
    const fy = ema(y, smoothing), fp = ema(p, smoothing);
    for (let i = 10; i < y.length; i++) {
      dev.push(Math.abs(fy[i]), Math.abs(fp[i]));
      devRaw.push(Math.hypot(y[i], p[i]));
    }
    for (const x of samples) if (x.t >= seg.t0 + skip && x.t < seg.t1 && x.g) speed.push(Math.hypot(x.g[0], x.g[1], x.g[2]));
  }
  const stillJitterDeg = Math.sqrt(mean(devRaw.map((v) => v * v))) / DEG;
  // Deadzone: 98% of your smoothed "still" shake stays inside it, so holding still doesn't move the cursor.
  const deadzoneDeg = clamp(quantile(dev, 0.98) / DEG, 0.05, 3);
  // Head speed that counts as moving: a bit above the fastest 2% of your "still" speed.
  const stillSpeed98 = speed.length ? quantile(speed, 0.98) : 3;
  const motionDps = clamp(1.3 * stillSpeed98, 2, 20);
  // Turn needed to restart after a pause: well above your shake while holding still.
  const wakeDeg = clamp(3 * quantile(devRaw, 0.98) / DEG, 0.5, 10);
  return { stillJitterDeg, deadzoneDeg, motionDps, stillSpeed98, wakeDeg };
}

// ---------------------------------------------------------------- everything together
export function fitModel(samples, segments, screenW, screenH) {
  const SKIP = 900;
  samples = [...samples].sort((a, b) => a.t - b.t);
  const { fwd, nodAngleDeg } = findForward(samples, segments, SKIP);
  const { angles, pitch0 } = anglesOverTime(samples, segments, fwd, SKIP);

  const edges = learnEdges(angles, segments, SKIP);
  const tgt = (name) => segments.find((s) => s.kind === 'hold' && s.name === name).target(0);
  const targets = { left: tgt('left').x, right: tgt('right').x, top: tgt('top').y, bottom: tgt('bottom').y };

  // Reaction lag for the tracking runs: try 0..500 ms, keep the best.
  let lagMs = 0, lagErr = Infinity;
  for (let lag = 0; lag <= 500; lag += 25) {
    const pairs = trackPairs(angles, segments, lag);
    if (!pairs.length) break;
    const r = rmsError(pairs, bestDist(pairs, edges, targets, screenW));
    if (r < lagErr) { lagErr = r; lagMs = lag; }
  }
  const pairs = trackPairs(angles, segments, lagMs);
  const model = pairs.length ? bestDist(pairs, edges, targets, screenW) : gainsForDist(edges, targets, screenW);

  const motion = learnSmoothMotion(angles, segments);
  const still = learnStillness(angles, samples, segments, motion.smoothing, SKIP);

  // Error on the held dots, for the report.
  const holdPairs = [];
  for (const seg of segments) {
    if (seg.kind !== 'hold') continue;
    for (const a of angles) if (a.t >= seg.t0 + SKIP && a.t < seg.t1) { const p = seg.target(a.t); holdPairs.push({ yaw: a.yaw, pitch: a.pitch, x: p.x, y: p.y, kind: 'hold' }); }
  }

  return {
    fwd, pitch0, ...model, lagMs,
    learned: {
      edgesDeg: { left: Math.abs(edges.left) / DEG, right: Math.abs(edges.right) / DEG, top: Math.abs(edges.top) / DEG, bottom: Math.abs(edges.bottom) / DEG },
      ...motion,
      ...still,
    },
    report: {
      nodAngleDeg,
      holdRmsPx: rmsError(holdPairs, model),
      trackRmsPx: rmsError(pairs, model),
      distInScreenWidths: model.dist / screenW,
      screenW, screenH,
    },
    pairs: [...holdPairs, ...pairs.map((p) => ({ ...p, kind: 'track' }))],
  };
}
