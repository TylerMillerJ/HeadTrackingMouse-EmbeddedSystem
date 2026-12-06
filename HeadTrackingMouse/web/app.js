// HeadMouse calibration page. Runs in Chrome or Edge (Web Bluetooth). No server, no accounts.
import { fitModel, headAngles, modelPoint, wrapPi, DEG, edgesFromModel, gainsFromEdges } from './fit.js';

// ---------------------------------------------------------------- BLE protocol (matches firmware)
const uuid = (n) => `6e4002${n.toString(16).padStart(2, '0')}-8a3c-4f2b-9d4e-48b1c0a1f001`;
const SVC = uuid(0x00), CTRL = uuid(0x01), STREAM = uuid(0x02), PARAMS = uuid(0x03), STATUS = uuid(0x04);
const CMD = { ENTER: 1, EXIT: 2, SAVE: 3, RESET: 4, BIAS: 5, RECENTER: 6, TEST_REL: 7, TEST_ABS: 8, DFU_ONCE: 9, SET_PIN: 10, FORGET: 11, RESTART: 12 };
const FLAG = { CALIBRATED: 1, ABS: 2, EDGE: 4, BIAS: 8, PIN: 16 };
const PARAMS_VERSION = 3;
const PARAMS_SIZE = 92;
// Newest firmware version. Keep equal to FW_MAJOR/FW_MINOR in HeadMouse.ino.
const LATEST_FIRMWARE = [2, 5];
// Oldest firmware with the settings layout this page uses.
const MIN_FIRMWARE = [2, 2];

// Float fields in struct order. fwd and gyroBias are 3 floats.
const FLOAT_FIELDS = [
  ['fwd', 3], ['pitch0', 1], ['dist', 1], ['gainX', 1], ['gainY', 1], ['screenW', 1], ['screenH', 1],
  ['pxPerCount', 1], ['gyroBias', 3], ['smoothing', 1], ['deadzoneDeg', 1], ['wakeDeg', 1],
  ['restAfterS', 1], ['resyncAfterS', 1], ['gainXNeg', 1], ['gainYNeg', 1], ['motionDps', 1], ['spare', 1],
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
// Big message at the top of the screen for a few seconds (green = worked, red = failed).
function toast(msg, ok = true) {
  const t = $('toast');
  t.textContent = msg;
  t.className = ok ? 'show ok' : 'show err';
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => { t.className = ''; }, 4000);
}

// ---------------------------------------------------------------- connection
const dev = { device: null, ctrl: null, stream: null, params: null, status: null, p: null, st: null };
let streamListener = null;   // set while calibrating or previewing

function setStatus(kind, text) {
  $('statusDot').className = 'dot ' + kind;
  $('statusText').textContent = text;
}

function showConnected(on) {
  $('landing').hidden = on;
  $('connectBtn').hidden = on;
  $('disconnectBtn').hidden = !on;
  $('calCard').hidden = !on;
  $('settingsCard').hidden = !on;
  $('checkCard').hidden = !on;
  $('securityCard').hidden = !on;
  if (!on) $('resultCard').hidden = true;
}

// Runs one connection step with a time limit, so a stuck step says which one it was.
async function step(label, promise, ms = 12000) {
  setStatus('busy', `${label}...`);
  $('statusText').dataset.step = label;
  let timer;
  try {
    return await Promise.race([
      promise,
      new Promise((_, rej) => { timer = setTimeout(() => rej(new Error(`"${label}" took longer than ${ms / 1000} s`)), ms); }),
    ]);
  } finally { clearTimeout(timer); }
}

async function retryOnce(fn) {
  try { return await fn(); } catch (err) {
    if (dev.device && !dev.device.gatt.connected) throw err;
    await sleep(500);
    return fn();
  }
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
    // Linux sometimes drops the link right after it opens. Try the whole sequence up to 3 times.
    let server, svc;
    for (let attempt = 1; ; attempt++) {
      const tag = attempt > 1 ? ` (try ${attempt} of 3)` : '';
      try {
        server = await step('1/5 Opening the Bluetooth link' + tag, device.gatt.connect());
        await sleep(300);
        if (!device.gatt.connected) throw new Error('The link closed right after opening.');
        svc = await step('2/5 Finding the HeadMouse settings service' + tag, server.getPrimaryService(SVC));
        break;
      } catch (err) {
        if (attempt >= 3) throw err;
        try { device.gatt.disconnect(); } catch { /* ignore */ }
        await sleep(1500);
      }
    }
    dev.ctrl = await step('3/5 Reading the settings layout', svc.getCharacteristic(CTRL));
    dev.stream = await svc.getCharacteristic(STREAM);
    dev.params = await svc.getCharacteristic(PARAMS);
    dev.status = await svc.getCharacteristic(STATUS);
    dev.status.addEventListener('characteristicvaluechanged', (e) => { dev.st = parseStatus(e.target.value); });
    // Status is read directly when needed instead of subscribing to it: on Linux, subscribing at
    // this point was where the link dropped.
    dev.statusNotify = false;
    dev.st = parseStatus(await step('4/5 Reading status', retryOnce(() => dev.status.readValue())));
    dev.stream.addEventListener('characteristicvaluechanged', (e) => streamListener && streamListener(e.target.value));
    await step('5/5 Reading the settings', retryOnce(() => readParams()), 15000);
    let battery = '';
    try {
      const b = await step('Reading battery', server.getPrimaryService('battery_service').then((s) => s.getCharacteristic('battery_level')), 3000);
      battery = ` Battery ${(await b.readValue()).getUint8(0)}%.`;
    } catch { /* battery service is optional; Linux hides it from browsers */ }
    const fw = dev.st.fw;
    const old = fw[0] < LATEST_FIRMWARE[0] || (fw[0] === LATEST_FIRMWARE[0] && fw[1] < LATEST_FIRMWARE[1]);
    setStatus('on', `Connected to ${device.name || 'HeadMouse'}. Firmware ${fw.join('.')}.${battery}` +
      (old ? ` Firmware update available (newest is ${LATEST_FIRMWARE.join('.')}); see the README.` : ''));
    showConnected(true);
    updateCalState();
    const tooOld = fw[0] < MIN_FIRMWARE[0] || (fw[0] === MIN_FIRMWARE[0] && fw[1] < MIN_FIRMWARE[1]);
    if (tooOld) {
      $('calCard').hidden = $('settingsCard').hidden = $('checkCard').hidden = $('securityCard').hidden = true;
      log(`This page needs firmware ${MIN_FIRMWARE.join('.')} or newer. Run the update command, then connect again.`);
    }
  } catch (err) {
    setStatus('off', 'Not connected');
    if (err.name !== 'NotFoundError') {
      const dropped = dev.device && !dev.device.gatt.connected;
      log(`Connect failed at: ${$('statusText').dataset.step || '?'}\nError: ${err.name}: ${err.message}\n` +
        (dropped
          ? 'The glasses dropped the Bluetooth link during this step. On Linux this usually means the computer still has old pairing keys ' +
            'that the glasses no longer have. Fix: run "bluetoothctl remove" followed by the HeadMouse address, then pair it again ' +
            '(bluetoothctl pair, trust, connect), then click Connect here.\n'
          : '') +
        'On Linux, try: run "bluetoothctl disconnect" followed by the HeadMouse address, then click Connect again. ' +
        'Also check chrome://flags/#enable-experimental-web-platform-features is Enabled. Send this message to Claude if it still fails.');
      try { dev.device && dev.device.gatt.disconnect(); } catch { /* ignore */ }
    }
  }
}

function onDisconnected() {
  dev.streamOn = false;
  setStatus('off', 'Disconnected. Click Connect to connect again.');
  showConnected(false);
  if (run.active) run.abort('The device disconnected.');
}

function parseStatus(dv) {
  // Firmware 2.0 sent 4 bytes (no version); 2.1 and later send the version in bytes 4-5.
  const fw = dv.byteLength >= 6 ? [dv.getUint8(4), dv.getUint8(5)] : [2, 0];
  // Firmware 2.5+ adds a recenter counter in byte 6 so the page can confirm a recenter.
  const recenters = dv.byteLength >= 7 ? dv.getUint8(6) : null;
  return { mode: dv.getUint8(0), flags: dv.getUint8(1), saveResult: dv.getUint8(2), biasCount: dv.getUint8(3), fw, recenters };
}

async function command(...bytes) {
  await dev.ctrl.writeValueWithResponse(new Uint8Array(bytes));
}

// Sensor data (the stream) only arrives after subscribing to it. Done once per connection, right
// before it is first needed.
async function enterCalibrate() {
  if (!dev.streamOn) {
    let timer;
    await Promise.race([
      retryOnce(() => dev.stream.startNotifications()),
      new Promise((_, rej) => { timer = setTimeout(() => rej(new Error('Turning on sensor data took longer than 10 s.')), 10000); }),
    ]).finally(() => clearTimeout(timer));
    dev.streamOn = true;
  }
  await command(CMD.ENTER);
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

async function readStatus() {
  dev.st = parseStatus(await dev.status.readValue());
  return dev.st;
}

// Saves to flash and waits for the device's answer. Returns true (saved), false (device says it
// failed). Firmware 2.5+ sets the result to 0 when a save starts, so an old result can't be mistaken
// for this one. Older firmware: the answer can't be told apart, so it reports what it reads.
async function saveToFlash() {
  await command(CMD.SAVE);
  for (let i = 0; i < 40; i++) {
    await sleep(100);
    try { await readStatus(); } catch { continue; }
    if (dev.st.saveResult === 1) return true;
    if (dev.st.saveResult === 2) return false;
  }
  throw new Error('The device did not answer the save within 4 seconds.');
}

// Shows the state of an action on the button itself: busy text, then a green check or a red cross.
async function withFeedback(btn, busyText, fn) {
  const label = btn.dataset.label || (btn.dataset.label = btn.textContent);
  btn.disabled = true;
  btn.classList.remove('ok', 'err');
  btn.textContent = busyText;
  try {
    btn.textContent = await fn();
    btn.classList.add('ok');
    toast(btn.textContent, true);
  } catch (err) {
    btn.textContent = 'Failed ✗';
    btn.classList.add('err');
    toast(err.message, false);
    log(err.message);
  }
  setTimeout(() => { btn.textContent = label; btn.disabled = false; btn.classList.remove('ok', 'err'); }, 3000);
}

async function recenterNow() {
  if (!(dev.p.flags & FLAG.CALIBRATED)) throw new Error('Calibrate first; recentering needs a calibration.');
  const before = (await readStatus()).recenters;
  await command(CMD.RECENTER);
  if (before === null) return 'Sent ✓';  // firmware before 2.5 can't confirm
  for (let i = 0; i < 20; i++) {
    await sleep(100);
    if ((await readStatus()).recenters !== before) return 'Centered ✓';
  }
  throw new Error('The device did not confirm the recenter.');
}

function updateCalState() {
  const p = dev.p;
  const cal = p && (p.flags & FLAG.CALIBRATED);
  $('calState').textContent = cal
    ? 'This device is calibrated. Run it again if you change screens or seating position.'
    : 'This device is not calibrated yet.';
  $('calInfo').textContent = cal
    ? `Calibration: distance ${(p.dist / p.screenW).toFixed(2)} screen widths, ` +
      `screen ${p.screenW}x${p.screenH}, ${p.pxPerCount.toFixed(2)} px per mouse count.`
    : '';
}

// ---------------------------------------------------------------- settings card
const NUM_FIELDS = ['smoothing', 'deadzoneDeg', 'motionDps', 'wakeDeg', 'restAfterS', 'resyncAfterS'];
const EDGE_FIELDS = ['left', 'right', 'up', 'down'];

// ---------------------------------------------------------------- sensitivity
// Horizontal and vertical sensitivity scale the calibrated gains. Both are kept on the device in
// the "spare" number as (x * 100) * 1000 + (y * 100), so firmware 2.2+ needs no change.
// 0 (never set) means 1.00 / 1.00.
const DEFAULT_SENS = 0.5;
function getSens(p) {
  const v = Math.round(p.spare || 0);
  if (v <= 0) return { x: 1, y: 1 };
  return { x: Math.floor(v / 1000) / 100 || 1, y: (v % 1000) / 100 || 1 };
}
function withSens(p, x, y) {
  const q = structuredClone(p);
  const old = getSens(p);
  q.gainX = p.gainX / old.x * x; q.gainXNeg = p.gainXNeg / old.x * x;
  q.gainY = p.gainY / old.y * y; q.gainYNeg = p.gainYNeg / old.y * y;
  q.spare = Math.round(x * 100) * 1000 + Math.round(y * 100);
  return q;
}
let sensTimer = null;
function onSensInput() {
  const x = parseFloat($('sensX').value), y = parseFloat($('sensY').value);
  $('sensXOut').textContent = x.toFixed(2);
  $('sensYOut').textContent = y.toFixed(2);
  clearTimeout(sensTimer);
  sensTimer = setTimeout(async () => {
    try {
      await writeParams(withSens(dev.p, x, y));   // applies right away; "Save settings" keeps it
      log(`Sensitivity ${x.toFixed(2)} horizontal, ${y.toFixed(2)} vertical (not saved yet — click Save settings).`);
    } catch (err) { log(err.message); }
  }, 250);
}

function fillSettings() {
  const p = dev.p;
  for (const f of NUM_FIELDS) $('s_' + f).value = +p[f].toFixed(3);
  const cal = !!(p.flags & FLAG.CALIBRATED);
  const sens = getSens(p);
  $('sensX').value = sens.x; $('sensY').value = sens.y;
  $('sensXOut').textContent = sens.x.toFixed(2); $('sensYOut').textContent = sens.y.toFixed(2);
  $('sensX').disabled = $('sensY').disabled = !cal;
  const e = edgesFromModel(p, p.screenW, p.screenH);
  for (const k of EDGE_FIELDS) {
    $('e_' + k).value = cal ? +e[k].toFixed(1) : '';
    $('e_' + k).disabled = !cal;
  }
  $('f_abs').checked = !!(p.flags & FLAG.ABS);
  $('f_edge').checked = !!(p.flags & FLAG.EDGE);
  $('f_bias').checked = !!(p.flags & FLAG.BIAS);
  updateCalState();
  $('pinState').textContent = (p.flags & FLAG.PIN) ? 'The PIN is ON: computers must type it to pair.' : 'The PIN is OFF: any computer can pair without a PIN.';
}

function settingsFromForm(p) {
  const q = structuredClone(p);
  for (const f of NUM_FIELDS) q[f] = parseFloat($('s_' + f).value);
  if (p.flags & FLAG.CALIBRATED) {
    const e = {};
    for (const k of EDGE_FIELDS) e[k] = Math.min(60, Math.max(2, parseFloat($('e_' + k).value) || 15));
    Object.assign(q, gainsFromEdges(p, p.screenW, p.screenH, e));
  }
  q.flags = (p.flags & (FLAG.CALIBRATED | FLAG.PIN)) |
    ($('f_abs').checked ? FLAG.ABS : 0) | ($('f_edge').checked ? FLAG.EDGE : 0) | ($('f_bias').checked ? FLAG.BIAS : 0);
  return q;
}

async function applySettings() {
  await withFeedback($('applyBtn'), 'Saving…', async () => {
    await writeParams(settingsFromForm(dev.p));
    if (!(await saveToFlash())) throw new Error('The device could not write its flash memory. Try again.');
    log('Settings saved to the device.');
    return 'Saved ✓';
  });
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
      'Turn it off for best results. Linux GNOME: Settings > Mouse & Touchpad > Mouse Acceleration off. ' +
      'Linux KDE: System Settings > Mouse > Acceleration profile: Flat. Windows: uncheck "Enhance pointer precision". ' +
      'macOS: turn off "Pointer acceleration". Then calibrate again.';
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

  steps.push({ kind: 'still', name: 'still', dur: 3500, pos: () => ({ x: 0, y: 0 }), prompt: 'Point your nose at the dot and hold your head still.' });
  for (let r = 0; r < 3; r++) {
    const tag = `Round ${r + 1} of 3. `;
    hold('center', 0, 0, 2000, r, tag + 'Turn your head so your nose points at the dot.');
    hold('left', -W / 2 + m, 0, 2000, r, tag + 'Turn your head: nose to the left edge.');
    hold('right', W / 2 - m, 0, 2000, r, tag + 'Turn your head: nose to the right edge.');
    hold('top', 0, -H / 2 + m, 2000, r, tag + 'Tilt your head: nose to the top edge.');
    hold('bottom', 0, H / 2 - m, 2000, r, tag + 'Tilt your head: nose to the bottom edge.');
  }
  hold('center', 0, 0, 1500, null, 'Center.');

  const rx = 0.42 * W, ry = 0.40 * H;
  hold('lead', rx, 0, 1500, null, 'Follow the dot with your nose around the circle.');
  track('circle', 10000, (k) => ({ x: rx * Math.cos(2 * Math.PI * k), y: ry * Math.sin(2 * Math.PI * k) }), 'Follow the dot with your nose around the circle.');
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

// Bluetooth delivers samples in bunches, so the time a sample arrives is uneven. The device's own
// clock is even. Convert device time to page time using the typical offset between the two.
function toPageClock(samples) {
  let wrap = 0, prev = samples[0].devT;
  for (const s of samples) {
    if (s.devT < prev - 30000) wrap += 65536;
    prev = s.devT;
    s.devMs = s.devT + wrap;
  }
  const offsets = samples.map((s) => s.pageT - s.devMs).sort((a, b) => a - b);
  // Arrival is never earlier than sending, so a low quantile of the offset is close to the true one.
  const offset = offsets[Math.floor(offsets.length * 0.1)];
  for (const s of samples) s.t = s.devMs + offset;
}

async function runCalibration() {
  if (checking) await toggleCheck();
  run.active = true;
  run.aborted = null;
  $('resultCard').hidden = true;
  const samples = [];
  try {
    await enterFullscreen();
    await enterCalibrate();
    const cursor = await cursorTest();

    streamListener = (dv) => {
      const q = [dv.getInt16(2, true), dv.getInt16(4, true), dv.getInt16(6, true), dv.getInt16(8, true)].map((v) => v / 32767);
      const g = [dv.getInt16(10, true), dv.getInt16(12, true), dv.getInt16(14, true)].map((v) => v / 10);
      samples.push({ pageT: performance.now(), devT: dv.getUint16(0, true), q, g });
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
      if (step.kind === 'still' && samples.length < 50) {
        throw new Error(`No sensor data arrived during the first ${step.dur / 1000} s (${samples.length} samples). ` +
          'Disconnect, click Connect again, and retry. If it happens again, send Claude this message.');
      }
    }
    streamListener = null;
    stage.prompt('Calculating...');
    await sleep(50);

    if (samples.length < 1000) throw new Error(`Only ${samples.length} samples arrived. The Bluetooth link may be too slow or dropped data. Try again closer to the computer.`);
    toPageClock(samples);
    const fit = fitModel(samples, segments, W, H);
    lastResult = { fit, cursor, W, H };
    await command(CMD.EXIT);  // the cursor works again (with the old calibration) until you save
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
  const L = fit.learned;
  const f1 = (v) => (isFinite(v) ? v.toFixed(1) : '?');
  const f2 = (v) => (isFinite(v) ? v.toFixed(2) : '?');
  $('resultText').innerHTML =
    `<b>Where you think the edges are</b> (average of your 3 rounds, head turn from the center): ` +
    `left ${f1(L.edgesDeg.left)}°, right ${f1(L.edgesDeg.right)}°, top ${f1(L.edgesDeg.top)}°, bottom ${f1(L.edgesDeg.bottom)}°. ` +
    `Turning your head that far puts the cursor on that edge.<br>` +
    `<b>Holding still:</b> your head shook about ${f2(L.stillJitterDeg)}° while you held the dots. ` +
    `Deadzone set to ${f2(L.deadzoneDeg)}° so that shake doesn't move the cursor. ` +
    `Your head counts as moving above ${f1(L.motionDps)}°/s, and after a pause it starts again after ${f1(L.wakeDeg)}° of turn.<br>` +
    `<b>Smooth movement:</b> while following the dot you moved at ${f1(L.speedLowDps)} to ${f1(L.speedHighDps)}°/s with about ${f2(L.moveJitterDeg)}° of shake on top. ` +
    `Smoothing set to ${f2(L.smoothing)} (best balance for you between removing that shake and adding delay). Reaction lag ${fit.lagMs} ms.<br>` +
    `<b>Accuracy:</b> average error ${r.holdRmsPx.toFixed(0)} px on the dots and ${r.trackRmsPx.toFixed(0)} px while following.<br>` +
    `Cursor test: ${cursor.pxPerCount.toFixed(2)} px per mouse step; jump-back ${cursor.absOk ? 'works' : 'did not work on this computer, so it is turned off'}.` +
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
  const m = fit;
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
  p.gainXNeg = fit.gainXNeg;
  p.gainYNeg = fit.gainYNeg;
  p.spare = 0;  // gains above are exactly the calibration (sensitivity 1.00)
  // Learned from how you hold still and how you move:
  p.smoothing = fit.learned.smoothing;
  p.deadzoneDeg = fit.learned.deadzoneDeg;
  p.motionDps = fit.learned.motionDps;
  p.wakeDeg = fit.learned.wakeDeg;
  p.screenW = screen.width;
  p.screenH = screen.height;
  p.pxPerCount = cursor.pxPerCount;
  p.flags = (p.flags | FLAG.CALIBRATED) & ~FLAG.ABS;
  if (cursor.absOk) p.flags |= FLAG.ABS;
  return withSens(p, DEFAULT_SENS, DEFAULT_SENS);  // start slower than the raw calibration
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
    await enterCalibrate();
    const c = await centerCapture(fit.fwd, 1500, 'Look at the dot.');
    stage.prompt('The blue ring is where your head points. Press Esc or click to stop.');
    stage.dot(0, 0, true);
    const ring = $('preview');
    ring.style.display = 'block';
    // same speed as what Save writes (calibration x the starting sensitivity)
    const m = { ...fit, gainX: fit.gainX * DEFAULT_SENS, gainXNeg: fit.gainXNeg * DEFAULT_SENS, gainY: fit.gainY * DEFAULT_SENS, gainYNeg: fit.gainYNeg * DEFAULT_SENS };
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
    await command(CMD.EXIT).catch(() => {});
    await exitFullscreen();
  }
}

async function saveCalibration() {
  try {
    await readParams();  // pick up the gyro bias the device measured during calibration
    const p = paramsFromFit();
    await enterFullscreen();
    await enterCalibrate();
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
    toast(ok ? 'Calibration saved ✓' : 'Saving failed ✗', ok);
    $('resultCard').hidden = true;
  } catch (err) {
    await exitFullscreen();
    log(`Save failed: ${err.message}`);
    toast('Saving failed ✗', false);
  }
}

// ---------------------------------------------------------------- sensor check
let checking = false;
async function toggleCheck() {
  if (checking) {
    checking = false;
    streamListener = null;
    $('checkBtn').textContent = 'Start sensor check';
    $('checkOut').textContent = 'Not running.';
    await command(CMD.EXIT).catch(() => {});
    return;
  }
  await readParams();
  const p = dev.p;
  const cal = !!(p.flags & FLAG.CALIBRATED);
  let ref = null;
  checking = true;
  $('checkBtn').textContent = 'Stop sensor check';
  await enterCalibrate();
  let last = 0;
  streamListener = (dv) => {
    const q = [dv.getInt16(2, true), dv.getInt16(4, true), dv.getInt16(6, true), dv.getInt16(8, true)].map((v) => v / 32767);
    const g = dv.byteLength >= 16 ? [dv.getInt16(10, true), dv.getInt16(12, true), dv.getInt16(14, true)].map((v) => v / 10) : null;
    const now = performance.now();
    if (now - last < 100) return;
    last = now;
    let text = g
      ? `Gyro (degrees/second):  X ${g[0].toFixed(1).padStart(7)}   Y ${g[1].toFixed(1).padStart(7)}   Z ${g[2].toFixed(1).padStart(7)}\n`
      : 'Gyro numbers need the new firmware.\n';
    if (cal) {
      const a = headAngles(q, p.fwd);
      if (!ref) ref = a;
      const yaw = wrapPi(a.heading - ref.heading) / DEG, pitch = (a.elevation - ref.elevation) / DEG;
      text += `Head turned sideways: ${yaw.toFixed(1).padStart(6)}°    up/down: ${pitch.toFixed(1).padStart(6)}°   (0 = where it was when you clicked Start)`;
    } else {
      text += 'Calibrate first to see head angles. Until then, check that a gyro number changes when you turn your head.';
    }
    $('checkOut').textContent = text;
  };
}

// ---------------------------------------------------------------- home page demo
// Top view: a head turns left and right; the line from the nose hits a flat screen.
function startDemo() {
  const c = $('demo');
  if (!c) return;
  const ctx = c.getContext('2d');
  const W = c.width, H = c.height, headX = W / 2, headY = H - 40, screenY = 40, dist = headY - screenY;
  const half = W / 2 - 50;
  function frame(t) {
    if (!$('landing').hidden) {
      const ang = 0.62 * Math.sin(t / 1400);               // head turn, radians
      const x = headX + dist * Math.tan(ang);
      ctx.clearRect(0, 0, W, H);
      // screen
      ctx.strokeStyle = '#94a3b8'; ctx.lineWidth = 6; ctx.lineCap = 'round';
      ctx.beginPath(); ctx.moveTo(headX - half, screenY); ctx.lineTo(headX + half, screenY); ctx.stroke();
      // tick marks every 10 degrees of head turn
      ctx.fillStyle = '#475569';
      for (let d = -30; d <= 30; d += 10) {
        const tx = headX + dist * Math.tan(d * DEG);
        ctx.fillRect(tx - 1, screenY + 8, 2, 10);
        ctx.font = '12px system-ui'; ctx.textAlign = 'center'; ctx.fillStyle = '#94a3b8';
        ctx.fillText(`${d}°`, tx, screenY + 32);
      }
      // ray
      ctx.strokeStyle = '#60a5fa'; ctx.lineWidth = 2; ctx.setLineDash([6, 6]);
      ctx.beginPath(); ctx.moveTo(headX, headY); ctx.lineTo(Math.max(headX - half, Math.min(headX + half, x)), screenY); ctx.stroke();
      ctx.setLineDash([]);
      // cursor
      if (Math.abs(x - headX) <= half) {
        ctx.fillStyle = '#facc15'; ctx.beginPath(); ctx.arc(x, screenY, 9, 0, 2 * Math.PI); ctx.fill();
      }
      // head (top view) with nose and the sensor
      ctx.save(); ctx.translate(headX, headY); ctx.rotate(ang);
      ctx.fillStyle = '#f2c29f'; ctx.beginPath(); ctx.ellipse(0, 0, 26, 30, 0, 0, 2 * Math.PI); ctx.fill();
      ctx.beginPath(); ctx.moveTo(-6, -28); ctx.lineTo(0, -40); ctx.lineTo(6, -28); ctx.fill();
      ctx.fillStyle = '#2563eb'; ctx.fillRect(22, -10, 8, 14);
      ctx.restore();
      ctx.fillStyle = '#e2e8f0'; ctx.font = '14px system-ui'; ctx.textAlign = 'left';
      ctx.fillText(`head turned ${(ang / DEG).toFixed(0)}°`, 16, H - 16);
    }
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
}
startDemo();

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
$('sensX').oninput = onSensInput;
$('sensY').oninput = onSensInput;
$('checkBtn').onclick = toggleCheck;
async function setPinFlag(on) {
  const p = structuredClone(await readParams());
  p.flags = on ? (p.flags | FLAG.PIN) : (p.flags & ~FLAG.PIN);
  await writeParams(p);
  if (!(await saveToFlash())) throw new Error('Saving to the device failed.');
}
$('pinBtn').onclick = async () => {
  const pin = $('pinInput').value.trim();
  if (!/^[0-9]{6}$/.test(pin)) { log('The PIN must be exactly 6 digits.'); return; }
  if (!confirm(`Turn on the pairing PIN ${pin}? Write it down. The glasses restart, and then you must remove HeadMouse ` +
               `from your Bluetooth settings and pair again, typing ${pin} when asked.`)) return;
  try {
    await setPinFlag(true);
    await command(CMD.SET_PIN, ...[...pin].map((c) => c.charCodeAt(0)));  // saves the PIN and restarts
    log(`PIN ${pin} is on. Remove HeadMouse from Bluetooth settings, pair again with ${pin}, then click Connect. ` +
        'If pairing fails, turn the PIN off over USB with "resetpin" (see the README).');
  } catch (err) { log(err.message); }
};
$('pinOffBtn').onclick = async () => {
  if (!confirm('Turn the pairing PIN off? The glasses restart.')) return;
  try {
    await setPinFlag(false);
    await command(CMD.RESTART);
    log('PIN is off. The glasses are restarting; click Connect again in a few seconds.');
  } catch (err) { log(err.message); }
};
$('forgetBtn').onclick = async () => {
  if (!confirm('Forget every paired computer? You will have to remove HeadMouse from your Bluetooth settings and pair again with the PIN.')) return;
  await command(CMD.FORGET);
  log('Pairings cleared. Remove HeadMouse from your Bluetooth settings, then pair again with the PIN.');
};
$('dfuBtn').onclick = async () => {
  if (!confirm('Restart the glasses with Bluetooth update mode on (for one start)?')) return;
  await command(CMD.DFU_ONCE);
  log('Restarting in update mode. Now send the update from the nRF Connect app (see the README).');
};
$('recenterBtn').onclick = () => withFeedback($('recenterBtn'), 'Centering…', async () => {
  const r = await recenterNow();
  log('Recentered: where your head points now is the screen center. Click "Save settings" to keep the new up/down center after a restart.');
  return r;
});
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
