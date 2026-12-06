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
export function modelPoint(m, yaw, pitch) {
  const LIM = 1.4;
  const ax = Math.max(-LIM, Math.min(LIM, m.gainX * yaw));
  const ay = Math.max(-LIM, Math.min(LIM, m.gainY * pitch));
  return { x: m.dist * Math.tan(ax), y: (m.dist * Math.tan(ay)) / Math.cos(ax) };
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

// ---------------------------------------------------------------- step 3: fit dist, gainX, gainY
// Pairs of (head angles, target point). Holds use their settled part; tracking runs are shifted
// by the user's reaction lag.
function buildPairs(angles, segments, lagMs, skipHold = 900, skipTrack = 700) {
  const pairs = [];
  let j = 0;
  const at = (t) => {
    // linear interpolation of angles at time t (angles sorted by t)
    while (j > 0 && angles[j].t > t) j--;
    while (j < angles.length - 2 && angles[j + 1].t <= t) j++;
    const a = angles[j], b = angles[Math.min(j + 1, angles.length - 1)];
    if (b.t === a.t) return a;
    const k = Math.max(0, Math.min(1, (t - a.t) / (b.t - a.t)));
    return { yaw: a.yaw + k * (b.yaw - a.yaw), pitch: a.pitch + k * (b.pitch - a.pitch) };
  };
  for (const seg of segments) {
    if (seg.kind === 'hold') {
      for (const s of angles) {
        if (s.t < seg.t0 + skipHold || s.t >= seg.t1) continue;
        const p = seg.target(s.t);
        pairs.push({ yaw: s.yaw, pitch: s.pitch, x: p.x, y: p.y, kind: 'hold' });
      }
    } else if (seg.kind === 'track') {
      for (let t = seg.t0 + skipTrack; t < seg.t1; t += 10) {
        const p = seg.target(t);
        const a = at(t + lagMs);
        pairs.push({ yaw: a.yaw, pitch: a.pitch, x: p.x, y: p.y, kind: 'track' });
      }
    }
  }
  return pairs;
}

// For a fixed dist, gains have a closed-form least-squares solution after taking atan().
function fitGains(pairs, dist) {
  let sxy = 0, sxx = 0;
  for (const p of pairs) { sxy += Math.atan(p.x / dist) * p.yaw; sxx += p.yaw * p.yaw; }
  const gainX = sxx > 0 ? sxy / sxx : 1;
  let syy = 0, spp = 0;
  for (const p of pairs) {
    const c = Math.cos(gainX * p.yaw);
    syy += Math.atan((p.y * c) / dist) * p.pitch;
    spp += p.pitch * p.pitch;
  }
  const gainY = spp > 0 ? syy / spp : 1;
  return { gainX, gainY };
}

function errors(pairs, m) {
  let sum = 0;
  const byKind = { hold: [0, 0], track: [0, 0] };
  for (const p of pairs) {
    const q = modelPoint(m, p.yaw, p.pitch);
    const e2 = (q.x - p.x) ** 2 + (q.y - p.y) ** 2;
    sum += e2;
    byKind[p.kind][0] += e2;
    byKind[p.kind][1]++;
  }
  const rms = (k) => (byKind[k][1] ? Math.sqrt(byKind[k][0] / byKind[k][1]) : NaN);
  return { sse: sum, rms: Math.sqrt(sum / Math.max(1, pairs.length)), holdRms: rms('hold'), trackRms: rms('track') };
}

function bestForPairs(pairs, screenW) {
  // dist is weakly determined when the head turns are small, so a soft prior keeps it near one
  // screen width (a typical viewing distance). The tracking runs are what pin it down.
  const d0 = screenW;
  const priorWeight = pairs.length * 20 ** 2;
  let best = null;
  for (let i = 0; i <= 80; i++) {
    const dist = screenW * 0.3 * Math.pow(5 / 0.3, i / 80);
    const g = fitGains(pairs, dist);
    const m = { dist, ...g };
    const e = errors(pairs, m);
    const score = e.sse + priorWeight * Math.log2(dist / d0) ** 2;
    if (!best || score < best.score) best = { score, model: m, err: e };
  }
  return best;
}

export function fitModel(samples, segments, screenW, screenH) {
  samples = [...samples].sort((a, b) => a.t - b.t);
  const { fwd, nodAngleDeg } = findForward(samples, segments);
  const { angles, pitch0 } = anglesOverTime(samples, segments, fwd);

  // Reaction lag for the tracking runs: try 0..500 ms, keep the best.
  let bestLag = 0, bestLagErr = Infinity;
  for (let lag = 0; lag <= 500; lag += 25) {
    const pairs = buildPairs(angles, segments, lag).filter((p) => p.kind === 'track');
    if (pairs.length === 0) break;
    const r = bestForPairs(pairs, screenW).err.rms;
    if (r < bestLagErr) { bestLagErr = r; bestLag = lag; }
  }
  const pairs = buildPairs(angles, segments, bestLag);
  const best = bestForPairs(pairs, screenW);

  // Head turn range seen at the borders (for the report).
  const yawRange = Math.max(...angles.map((a) => Math.abs(a.yaw))) / DEG;
  const pitchRange = Math.max(...angles.map((a) => Math.abs(a.pitch))) / DEG;

  return {
    fwd,
    pitch0,
    dist: best.model.dist,
    gainX: best.model.gainX,
    gainY: best.model.gainY,
    lagMs: bestLag,
    report: {
      nodAngleDeg,
      yawRangeDeg: yawRange,
      pitchRangeDeg: pitchRange,
      holdRmsPx: best.err.holdRms,
      trackRmsPx: best.err.trackRms,
      distInScreenWidths: best.model.dist / screenW,
      screenW,
      screenH,
    },
    pairs,
  };
}
