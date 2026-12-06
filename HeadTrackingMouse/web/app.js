// HeadMouse calibration page. Runs in Chrome or Edge (Web Bluetooth). No server, no accounts.
import { fitModel, headAngles, modelPoint, wrapPi, DEG } from './fit.js';

// ---------------------------------------------------------------- BLE protocol (matches firmware)
const uuid = (n) => `6e4002${n.toString(16).padStart(2, '0')}-8a3c-4f2b-9d4e-48b1c0a1f001`;
const SVC = uuid(0x00), CTRL = uuid(0x01), STREAM = uuid(0x02), PARAMS = uuid(0x03), STATUS = uuid(0x04);
const CMD = { ENTER: 1, EXIT: 2, SAVE: 3, RESET: 4, BIAS: 5, RECENTER: 6, TEST_REL: 7, TEST_ABS: 8 };
const FLAG = { CALIBRATED: 1, ABS: 2, EDGE: 4, BIAS: 8 };
const PARAMS_VERSION = 2;
const PARAMS_SIZE = 92;

// Float fields in struct order. fwd and gyroBias are 3 floats, sens is 4.
const FLOAT_FIELDS = [
  ['fwd', 3], ['pitch0', 1], ['dist', 1], ['gainX', 1], ['gainY', 1], ['screenW', 1], ['screenH', 1],
  ['pxPerCount', 1], ['gyroBias', 3], ['smoothing', 1], ['deadzoneDeg', 1], ['wakeDeg', 1],
  ['restAfterS', 1], ['resyncAfterS', 1], ['sens', 4],
];

function unpackParams(dv) {
  const p = {};
  let o = 0;
  for (const [name, n] of FLOAT_FIELDS) {
    const vals = [];
    for (let i = 0; i < n; i++, o += 4) vals.push(dv.getFloat32(o, true));
    p[name] = n === 1 ? vals[0] : vals;
  }
  p.flags = dv.getUint8(o);
  p.version = dv.getUint8(o + 1);
  return p;
}

function packParams(p) {
  const dv = new DataView(new ArrayBuffer(PARAMS_SIZE));
  let o = 0;
  for (const [name, n] of FLOAT_FIELDS) {
    const vals = n === 1 ? [p[name]] : p[name];
    for (let i = 0; i < n; i++, o += 4) dv.setFloat32(o, vals[i], true);
  }
  dv.setUint8(o, p.flags);
  dv.setUint8(o + 1, PARAMS_VERSION);
  return dv.buffer;
}

// ---------------------------------------------------------------- page elements
const $ = (id) => document.getElementById(id);
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
function log(msg) { $('log').textContent = msg; console.log(msg); }

// ---------------------------------------------------------------- connection
const dev = { device: null, ctrl: null, stream: null, params: null, status: null, p: null, st: null };
let streamListener = null;   // set while calibrating or previewing

function setStatus(kind, text) {
  $('statusDot').className = 'dot ' + kind;
  $('statusText').textContent = text;
}

function showConnected(on) {
  $('connectBtn').hidden = on;
  $('disconnectBtn').hidden = !on;
  $('calCard').hidden = !on;
  $('settingsCard').hidden = !on;
  if (!on) $('resultCard').hidden = true;
}

async function connect() {
  try {
    setStatus('busy', 'Pick HeadMouse in the list that opens...');
    const device = await navigator.bluetooth.requestDevice({
      filters: [{ services: [SVC] }, { namePrefix: 'HeadMouse' }],
      optionalServices: [SVC, 'battery_service'],
    });
    dev.device = device;
    device.addEventListener('gattserverdisconnected', onDisconnected);
    setStatus('busy', `Connecting to ${device.name || 'HeadMouse'}...`);
    const server = await device.gatt.connect();
    const svc = await server.getPrimaryService(SVC);
    dev.ctrl = await svc.getCharacteristic(CTRL);
    dev.stream = await svc.getCharacteristic(STREAM);
    dev.params = await svc.getCharacteristic(PARAMS);
    dev.status = await svc.getCharacteristic(STATUS);
    dev.status.addEventListener('characteristicvaluechanged', (e) => { dev.st = parseStatus(e.target.value); });
    await dev.status.startNotifications();
    dev.st = parseStatus(await dev.status.readValue());
    dev.stream.addEventListener('characteristicvaluechanged', (e) => streamListener && streamListener(e.target.value));
    await readParams();
    let battery = '';
    try {
      const b = await (await server.getPrimaryService('battery_service')).getCharacteristic('battery_level');
      battery = ` Battery ${(await b.readValue()).getUint8(0)}%.`;
    } catch { /* battery service is optional */ }
    setStatus('on', `Connected to ${device.name || 'HeadMouse'}.${battery}`);
    showConnected(true);
    updateCalState();
  } catch (err) {
    setStatus('off', 'Not connected. Click Connect and pick HeadMouse.');
    if (err.name !== 'NotFoundError') log(`Connect failed: ${err.message}`);
  }
}

function onDisconnected() {
  setStatus('off', 'Disconnected. Click Connect to connect again.');
  showConnected(false);
  if (run.active) run.abort('The device disconnected.');
}

function parseStatus(dv) {
  return { mode: dv.getUint8(0), flags: dv.getUint8(1), saveResult: dv.getUint8(2), biasCount: dv.getUint8(3) };
}

async function command(...bytes) {
  await dev.ctrl.writeValueWithResponse(new Uint8Array(bytes));
}

async function readParams() {
  dev.p = unpackParams(await dev.params.readValue());
  fillSettings();
  return dev.p;
}

async function writeParams(p) {
  await dev.params.writeValueWithResponse(packParams(p));
  const back = await readParams();
  // The device puts the old values back if it rejects them.
  if (Math.abs(back.dist - p.dist) > 0.01 || back.flags !== p.flags || Math.abs(back.smoothing - p.smoothing) > 1e-4) {
    throw new Error('The device rejected the settings (a value is out of range).');
  }
}

async function saveToFlash() {
  const before = dev.st ? dev.st.saveResult : 0;
  dev.st && (dev.st.saveResult = 0);
  await command(CMD.SAVE);
  for (let i = 0; i < 30; i++) {
    await sleep(100);
    if (dev.st && dev.st.saveResult) return dev.st.saveResult === 1;
  }
  return before === 1;
}

function updateCalState() {
  const p = dev.p;
  const cal = p && (p.flags & FLAG.CALIBRATED);
  $('calState').textContent = cal
    ? 'This device is calibrated. Run it again if you change screens or seating position.'
    : 'This device is not calibrated yet.';
  $('calInfo').textContent = cal
    ? `Calibration: distance ${(p.dist / p.screenW).toFixed(2)} screen widths, gains ${p.gainX.toFixed(2)} / ${p.gainY.toFixed(2)}, ` +
      `screen ${p.screenW}x${p.screenH}, ${p.pxPerCount.toFixed(2)} px per mouse count.`
    : '';
}

// ---------------------------------------------------------------- settings card
const NUM_FIELDS = ['smoothing', 'deadzoneDeg', 'wakeDeg', 'restAfterS', 'resyncAfterS'];

function fillSettings() {
  const p = dev.p;
  for (const f of NUM_FIELDS) $('s_' + f).value = +p[f].toFixed(3);
  for (let i = 0; i < 4; i++) $('s_sens' + i).value = p.sens[i];
  $('f_abs').checked = !!(p.flags & FLAG.ABS);
  $('f_edge').checked = !!(p.flags & FLAG.EDGE);
  $('f_bias').checked = !!(p.flags & FLAG.BIAS);
  updateCalState();
}

function settingsFromForm(p) {
  const q = structuredClone(p);
  for (const f of NUM_FIELDS) q[f] = parseFloat($('s_' + f).value);
  q.sens = [0, 1, 2, 3].map((i) => parseFloat($('s_sens' + i).value) || 0);
  q.flags = (p.flags & FLAG.CALIBRATED) |
    ($('f_abs').checked ? FLAG.ABS : 0) | ($('f_edge').checked ? FLAG.EDGE : 0) | ($('f_bias').checked ? FLAG.BIAS : 0);
  return q;
}

async function applySettings() {
  try {
    await writeParams(settingsFromForm(dev.p));
    log((await saveToFlash()) ? 'Settings saved to the device.' : 'Settings sent, but saving to flash failed.');
  } catch (err) { log(err.message); }
}

// ---------------------------------------------------------------- stage (full-screen dot)
const stage = {
  W: 0, H: 0,
  show() { $('stage').hidden = false; this.W = innerWidth; this.H = innerHeight; },
  hide() { $('stage').hidden = true; $('preview').style.display = 'none'; },
  dot(x, y, small = false) {          // x, y in px from the screen center
    const t = $('target');
    t.style.display = 'block';
    t.className = small ? 'small' : '';
    t.style.left = `${this.W / 2 + x}px`;
    t.style.top = `${this.H / 2 + y}px`;
  },
  hideDot() { $('target').style.display = 'none'; },
  prompt(text) { $('prompt').textContent = text; },
  progress(f) { $('progressBar').style.width = `${(f * 100).toFixed(1)}%`; },
};

async function enterFullscreen() {
  stage.show();
  try { await document.documentElement.requestFullscreen(); } catch { /* user can still continue */ }
  await sleep(600); // let the window settle at full size
  stage.W = innerWidth; stage.H = innerHeight;
}

async function exitFullscreen() {
  stage.hide();
  if (document.fullscreenElement) await document.exitFullscreen().catch(() => {});
}

// ---------------------------------------------------------------- cursor scale test
// Measures how many screen pixels the cursor moves per HID count (OS pointer speed), and whether
// the computer accepts absolute moves. The cursor has to be over this page, which it is in full screen.
let lastMouse = null;
addEventListener('mousemove', (e) => { lastMouse = { x: e.screenX, y: e.screenY }; });

async function cursorTest() {
  stage.prompt('Testing the cursor. Keep your hand off the mouse.');
  const result = { absOk: false, pxPerCount: 1, warning: '' };

  lastMouse = null;
  await command(CMD.TEST_ABS, 0xff, 0x3f, 0xff, 0x3f);  // 16383, 16383 = screen center
  await sleep(500);
  if (lastMouse) {
    const ex = Math.abs(lastMouse.x - screen.width / 2), ey = Math.abs(lastMouse.y - screen.height / 2);
    result.absOk = ex < screen.width * 0.04 && ey < screen.height * 0.04;
  }

  await command(CMD.TEST_REL, 1, 1, 1);
  await sleep(300);
  const p0 = lastMouse;
  await command(CMD.TEST_REL, 2, 2, 40);       // 80 counts in small steps
  await sleep(40 * 10 + 400);
  const p1 = lastMouse;
  await command(CMD.TEST_REL, 0xec, 0xec, 4);  // -20, 4 times: 80 counts in big steps
  await sleep(4 * 10 + 400);
  const p2 = lastMouse;

  if (!p0 || !p1 || !p2) {
    result.warning = 'The page did not see the cursor move during the test. Is HeadMouse paired as a mouse in your Bluetooth settings? Using 1 pixel per count.';
    return result;
  }
  const small = Math.max(Math.abs(p1.x - p0.x), Math.abs(p1.y - p0.y)) / 80;
  const big = Math.max(Math.abs(p2.x - p1.x), Math.abs(p2.y - p1.y)) / 80;
  if (small <= 0 || big <= 0) {
    result.warning = 'The cursor did not move during the test. Using 1 pixel per count.';
    return result;
  }
  result.pxPerCount = (small + big) / 2;
  if (Math.abs(small - big) / Math.max(small, big) > 0.2) {
    result.warning = 'Pointer acceleration looks turned on (small and large moves were scaled differently). ' +
      'Turn it off for best results: Windows "Enhance pointer precision", macOS "Pointer acceleration".';
  }
  return result;
}

// ---------------------------------------------------------------- calibration sequence
// Tyler's sequence: center, left, right, top, bottom, three times. Then one circle, two left-to-right
// sweeps and two top-to-bottom sweeps. Short center holds between parts let the fit cancel gyro drift.
function buildSequence(W, H) {
  const m = 14;  // keep border dots fully on screen
  const steps = [];
  const hold = (name, x, y, dur, rep, prompt) => steps.push({ kind: 'hold', name, rep, dur, pos: () => ({ x, y }), prompt });
  const track = (name, dur, pos, prompt) => steps.push({ kind: 'track', name, dur, pos, prompt });

  steps.push({ kind: 'still', name: 'still', dur: 3500, pos: () => ({ x: 0, y: 0 }), prompt: 'Look at the dot and hold your head still.' });
  for (let r = 0; r < 3; r++) {
    const tag = `Round ${r + 1} of 3. `;
    hold('center', 0, 0, 2000, r, tag + 'Point your head at the dot.');
    hold('left', -W / 2 + m, 0, 2000, r, tag + 'Left edge.');
    hold('right', W / 2 - m, 0, 2000, r, tag + 'Right edge.');
    hold('top', 0, -H / 2 + m, 2000, r, tag + 'Top edge.');
    hold('bottom', 0, H / 2 - m, 2000, r, tag + 'Bottom edge.');
  }
  hold('center', 0, 0, 1500, null, 'Center.');

  const rx = 0.42 * W, ry = 0.40 * H;
  hold('lead', rx, 0, 1500, null, 'Follow the dot around the circle.');
  track('circle', 10000, (k) => ({ x: rx * Math.cos(2 * Math.PI * k), y: ry * Math.sin(2 * Math.PI * k) }), 'Follow the dot around the circle.');
  hold('center', 0, 0, 1500, null, 'Center.');

  const x0 = -0.46 * W, x1 = 0.46 * W;
  for (let r = 0; r < 2; r++) {
    hold('lead', x0, 0, 1200, null, `Follow the dot left to right (${r + 1} of 2).`);
    track('leftright', 5000, (k) => ({ x: x0 + (x1 - x0) * k, y: 0 }), `Follow the dot left to right (${r + 1} of 2).`);
  }
  hold('center', 0, 0, 1500, null, 'Center.');

  const y0 = -0.44 * H, y1 = 0.44 * H;
  for (let r = 0; r < 2; r++) {
    hold('lead', 0, y0, 1200, null, `Follow the dot top to bottom (${r + 1} of 2).`);
    track('topbottom', 4000, (k) => ({ x: 0, y: y0 + (y1 - y0) * k }), `Follow the dot top to bottom (${r + 1} of 2).`);
  }
  hold('center', 0, 0, 2000, null, 'Center. Almost done.');
  return steps;
}

const run = {
  active: false,
  aborted: null,
  abort(msg) { this.aborted = msg; },
};
let lastResult = null;  // { fit, cursor }

async function runCalibration() {
  run.active = true;
  run.aborted = null;
  $('resultCard').hidden = true;
  const samples = [];
  try {
    await enterFullscreen();
    await command(CMD.ENTER);
    const cursor = await cursorTest();

    streamListener = (dv) => {
      const q = [dv.getInt16(2, true), dv.getInt16(4, true), dv.getInt16(6, true), dv.getInt16(8, true)].map((v) => v / 32767);
      samples.push({ t: performance.now(), q });
    };

    const W = stage.W, H = stage.H;
    const steps = buildSequence(W, H);
    const total = steps.reduce((a, s) => a + s.dur, 0);
    const segments = [];
    let elapsed = 0;

    for (const step of steps) {
      stage.prompt(step.prompt);
      const t0 = performance.now();
      if (step.kind === 'still') setTimeout(() => command(CMD.BIAS).catch(() => {}), 300);
      while (true) {
        if (run.aborted) throw new Error(run.aborted);
        const now = performance.now();
        const k = Math.min(1, (now - t0) / step.dur);
        const p = step.pos(k);
        stage.dot(p.x, p.y);
        stage.progress((elapsed + k * step.dur) / total);
        if (k >= 1) break;
        await new Promise(requestAnimationFrame);
      }
      const t1 = t0 + step.dur;
      if (step.kind !== 'still') {
        const pos = step.pos;
        const dur = step.dur;
        segments.push({
          kind: step.kind, name: step.name, rep: step.rep, t0, t1,
          target: step.kind === 'hold' ? () => pos(0) : (t) => pos(Math.max(0, Math.min(1, (t - t0) / dur))),
        });
      }
      elapsed += step.dur;
    }
    streamListener = null;
    stage.prompt('Calculating...');
    await sleep(50);

    if (samples.length < 1000) throw new Error(`Only ${samples.length} samples arrived. The Bluetooth link may be too slow or dropped data. Try again closer to the computer.`);
    const fit = fitModel(samples, segments, W, H);
    lastResult = { fit, cursor, W, H };
    await exitFullscreen();
    showResult();
  } catch (err) {
    streamListener = null;
    await exitFullscreen();
    log(`Calibration stopped: ${err.message}`);
    try { await command(CMD.EXIT); } catch { /* may be disconnected */ }
  } finally {
    run.active = false;
  }
}

function showResult() {
  const { fit, cursor } = lastResult;
  const r = fit.report;
  const quality = r.trackRmsPx < 40 ? 'Good' : r.trackRmsPx < 80 ? 'OK' : 'Poor (consider redoing it)';
  $('resultText').innerHTML =
    `<b>${quality}.</b> Average error ${r.holdRmsPx.toFixed(0)} px on the dots and ${r.trackRmsPx.toFixed(0)} px while tracking. ` +
    `Your head turned up to ${r.yawRangeDeg.toFixed(0)}° sideways and ${r.pitchRangeDeg.toFixed(0)}° up/down. ` +
    `Reaction lag ${fit.lagMs} ms. Fitted distance ${r.distInScreenWidths.toFixed(2)} screen widths.<br>` +
    `Cursor test: ${cursor.pxPerCount.toFixed(2)} px per mouse count; absolute moves ${cursor.absOk ? 'work' : 'did not work (snap-back will use screen edges only)'}.` +
    (cursor.warning ? `<br><b>Note:</b> ${cursor.warning}` : '');
  drawPlot();
  $('resultCard').hidden = false;
  $('resultCard').scrollIntoView({ behavior: 'smooth' });
}

function drawPlot() {
  const { fit, W, H } = lastResult;
  const c = $('resultPlot');
  const ctx = c.getContext('2d');
  const s = Math.min(c.width / W, c.height / H) * 0.9;
  const cx = c.width / 2, cy = c.height / 2;
  ctx.clearRect(0, 0, c.width, c.height);
  ctx.strokeStyle = '#374151';
  ctx.strokeRect(cx - (W / 2) * s, cy - (H / 2) * s, W * s, H * s);
  const m = { dist: fit.dist, gainX: fit.gainX, gainY: fit.gainY };
  for (const p of fit.pairs) {
    if (Math.random() > 0.35) continue;  // thin out for drawing
    ctx.fillStyle = '#6b7280';
    ctx.fillRect(cx + p.x * s - 1, cy + p.y * s - 1, 2, 2);
    const q = modelPoint(m, p.yaw, p.pitch);
    ctx.fillStyle = '#60a5fa';
    ctx.fillRect(cx + q.x * s - 1, cy + q.y * s - 1, 2, 2);
  }
}

function paramsFromFit() {
  const { fit, cursor } = lastResult;
  const p = structuredClone(dev.p);
  p.fwd = fit.fwd;
  p.pitch0 = fit.pitch0;
  p.dist = fit.dist;
  p.gainX = fit.gainX;
  p.gainY = fit.gainY;
  p.screenW = screen.width;
  p.screenH = screen.height;
  p.pxPerCount = cursor.pxPerCount;
  p.flags = (p.flags | FLAG.CALIBRATED) & ~FLAG.ABS;
  if (cursor.absOk) p.flags |= FLAG.ABS;
  return p;
}

// Shows a center dot for `ms` and returns the mean head angles while it was shown.
async function centerCapture(fwd, ms, text) {
  const got = [];
  streamListener = (dv) => {
    const q = [dv.getInt16(2, true), dv.getInt16(4, true), dv.getInt16(6, true), dv.getInt16(8, true)].map((v) => v / 32767);
    got.push(headAngles(q, fwd));
  };
  stage.prompt(text);
  stage.dot(0, 0);
  await sleep(ms);
  streamListener = null;
  const tail = got.slice(Math.floor(got.length / 2));
  if (!tail.length) throw new Error('No data from the device.');
  const ref = tail[0].heading;
  const heading = ref + tail.reduce((a, g) => a + wrapPi(g.heading - ref), 0) / tail.length;
  const elevation = tail.reduce((a, g) => a + g.elevation, 0) / tail.length;
  return { heading, elevation };
}

async function livePreview() {
  const { fit } = lastResult;
  await enterFullscreen();
  try {
    await command(CMD.ENTER);
    const c = await centerCapture(fit.fwd, 1500, 'Look at the dot.');
    stage.prompt('The blue ring is where your head points. Press Esc or click to stop.');
    stage.dot(0, 0, true);
    const ring = $('preview');
    ring.style.display = 'block';
    const m = { dist: fit.dist, gainX: fit.gainX, gainY: fit.gainY };
    let sx = 0, sy = 0;
    streamListener = (dv) => {
      const q = [dv.getInt16(2, true), dv.getInt16(4, true), dv.getInt16(6, true), dv.getInt16(8, true)].map((v) => v / 32767);
      const a = headAngles(q, fit.fwd);
      const p = modelPoint(m, wrapPi(a.heading - c.heading), a.elevation - c.elevation);
      sx = 0.6 * sx + 0.4 * p.x; sy = 0.6 * sy + 0.4 * p.y;
      ring.style.left = `${stage.W / 2 + sx}px`;
      ring.style.top = `${stage.H / 2 + sy}px`;
    };
    await new Promise((resolve) => {
      const stop = () => { removeEventListener('keydown', stop); $('stage').removeEventListener('click', stop); resolve(); };
      addEventListener('keydown', stop);
      $('stage').addEventListener('click', stop);
      document.addEventListener('fullscreenchange', () => { if (!document.fullscreenElement) stop(); }, { once: true });
    });
  } catch (err) {
    log(err.message);
  } finally {
    streamListener = null;
    await exitFullscreen();
  }
}

async function saveCalibration() {
  try {
    await readParams();  // pick up the gyro bias the device measured during calibration
    const p = paramsFromFit();
    await enterFullscreen();
    await command(CMD.ENTER);
    stage.prompt('Look at the dot. Saving...');
    stage.dot(0, 0);
    await writeParams(p);
    await sleep(1500);
    await command(CMD.EXIT);
    await command(CMD.RECENTER);  // the device takes the current head direction as the center
    await sleep(300);
    const ok = await saveToFlash();
    await exitFullscreen();
    await readParams();
    log(ok ? 'Calibration saved to the device. You can close this page; the glasses keep it.' : 'Sending worked, but saving to flash failed. Try Save again.');
    $('resultCard').hidden = true;
  } catch (err) {
    await exitFullscreen();
    log(`Save failed: ${err.message}`);
  }
}

// ---------------------------------------------------------------- wire up
if (!navigator.bluetooth) {
  $('unsupported').hidden = false;
  $('connectBtn').disabled = true;
}
$('connectBtn').onclick = connect;
$('disconnectBtn').onclick = () => dev.device && dev.device.gatt.disconnect();
$('beginBtn').onclick = runCalibration;
$('redoBtn').onclick = runCalibration;
$('tryBtn').onclick = livePreview;
$('saveCalBtn').onclick = saveCalibration;
$('applyBtn').onclick = applySettings;
$('recenterBtn').onclick = async () => { await command(CMD.RECENTER); log('Recentered. Click "Save settings" to keep the new up/down center after a restart.'); };
$('resetBtn').onclick = async () => {
  if (!confirm('Reset all settings, including the calibration, to defaults?')) return;
  await command(CMD.RESET);
  await sleep(200);
  await readParams();
  log((await saveToFlash()) ? 'Defaults saved.' : 'Reset, but saving failed.');
};
addEventListener('keydown', (e) => { if (e.key === 'Escape' && run.active) run.abort('Stopped with Esc.'); });
document.addEventListener('fullscreenchange', () => {
  if (run.active && !document.fullscreenElement) run.abort('Full screen was closed.');
});
