// HeadMouse firmware v2 for Seeed XIAO nRF52840 Sense
//
// Board package: "Seeed nRF52 Boards" (the NON-mbed one), board "Seeed XIAO nRF52840 Sense".
// Library: "Seeed Arduino LSM6DS3" (Library Manager). Bluefruit + LittleFS come with the board package.
//
// What it does:
//   - Tracks the absolute orientation of the head (gyro + accelerometer, Mahony filter).
//   - Turns that orientation into a screen point with a 3D ray model:
//       x = dist * tan(gx * yaw)
//       y = dist * tan(gy * pitch) / cos(gx * yaw)
//     where gx and gy are set separately for left/right and up/down from where YOU think the
//     screen edges are (measured during calibration)
//     so one degree of head turn moves the cursor further near the screen edges than near the
//     center, the same way a laser pointer fixed to the head would.
//   - Does not touch the cursor until the web page has calibrated it (FLAG_CALIBRATED).
//   - Sends that point to the computer as a normal Bluetooth mouse (no driver). It moves the cursor
//     with RELATIVE reports, so a physical mouse can still move the cursor too. See
//     "Sharing the cursor with a physical mouse" below.
//   - Optional pairing PIN (off by default; turn it on from the web page). With it on, the settings
//     service only works over a link that was paired with the PIN.
//   - A BLE settings service lets the web calibration page stream orientation, run tests, and write
//     settings. Settings are saved to internal flash with a CRC and used on every start.
//   - No button. Power comes from USB or from the battery through an on/off switch.
//     Recenter from the web page (look at the screen center and click Recenter).
//
// Sharing the cursor with a physical mouse:
//   The device cannot read where the cursor really is. It keeps its own belief of where it put the
//   cursor, and sends the difference between the head point and that belief.
//   - While the head is moving, every movement is sent. If the physical mouse moved the cursor in
//     the meantime, the head keeps moving it from wherever it is now (relative).
//   - After the head is still for restAfterS, the head pointer rests: small head movement is
//     ignored, so the physical mouse can be used freely. It wakes when the head turns more than
//     wakeDeg away from where it rested.
//   - If it rested for at least resyncAfterS, waking sends one ABSOLUTE report that puts the cursor
//     exactly where the head points (the calibrated mapping). That removes any offset the physical
//     mouse caused.
//   - Edge sync: when the head points past a screen edge, the device pushes the cursor hard against
//     that edge once. The OS stops the cursor at the edge, so after that the device knows the real
//     position on that axis again. This works even if the OS ignores absolute reports.

#include <bluefruit.h>
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>
#include <LSM6DS3.h>
#include <Wire.h>
#include <math.h>

using namespace Adafruit_LittleFS_Namespace;

// The name shown in Bluetooth settings and in the web page's device picker. Keep it under 20 characters.
static const char* DEVICE_NAME = "HeadMouse";

// Firmware version. The web page compares this with the newest version it knows about.
// Bump it (and LATEST_FIRMWARE in web/app.js) with every firmware change.
static const uint8_t FW_MAJOR = 2;
static const uint8_t FW_MINOR = 5;

// ---------------------------------------------------------------- timing
static const uint32_t ACTIVE_PERIOD_MS  = 10;    // 100 Hz while moving
static const uint32_t IDLE_PERIOD_MS    = 40;    // 25 Hz after being still
static const uint32_t IDLE_AFTER_MS     = 10000; // still this long -> idle rate
static const uint32_t BATTERY_PERIOD_MS = 60000;

// ---------------------------------------------------------------- settings
// Wire format of the params characteristic: this struct, little-endian, 92 bytes.
// The web page (web/app.js) has the same layout. Change both together and bump PARAMS_VERSION.
enum ParamFlags : uint8_t {
  FLAG_CALIBRATED = 1 << 0,  // set by the web page after a successful calibration
  FLAG_ABS_SYNC   = 1 << 1,  // use an absolute report to re-sync after the head rested
  FLAG_EDGE_SYNC  = 1 << 2,  // push against screen edges to re-sync
  FLAG_AUTO_BIAS  = 1 << 3,  // keep updating the gyro bias while the head is perfectly still
  FLAG_PIN        = 1 << 4,  // require the PIN to pair (off by default; turn on from the page)
};

struct __attribute__((packed)) Params {
  float   fwd[3];        // head "forward" direction in sensor axes (unit vector), from calibration
  float   pitch0;        // rad, head elevation when looking at the screen center
  float   dist;          // screen distance in screen pixels (fitted, not measured)
  float   gainX, gainY;  // head angle -> pointer angle multipliers for yaw >= 0 / pitch >= 0 (signed)
  float   screenW;       // screen size in CSS pixels (what the browser calls screen.width)
  float   screenH;
  float   pxPerCount;    // screen pixels the cursor moves per HID count (measured by the page)
  float   gyroBias[3];   // deg/s, subtracted from raw gyro
  float   smoothing;     // 0..0.95, low-pass on the head angles (0 = off)
  float   deadzoneDeg;   // head angle changes smaller than this are ignored (hides jitter)
  float   wakeDeg;       // after resting, head must turn this far before the cursor moves
  float   restAfterS;    // head still this long -> rest
  float   resyncAfterS;  // rested this long -> next wake re-syncs with an absolute report
  float   gainXNeg;      // same for yaw < 0 (each side has its own gain, from that side's edge)
  float   gainYNeg;      // same for pitch < 0
  float   motionDps;     // head speed (deg/s) that counts as moving; learned from your "still" holds
  float   spare;         // reserved for sensitivity rules (see shapeAngles)
  uint8_t flags;         // ParamFlags
  uint8_t version;       // PARAMS_VERSION
  uint8_t reserved[2];
};
static_assert(sizeof(Params) == 92, "Params must be 92 bytes");

static const uint8_t PARAMS_VERSION = 3;

struct __attribute__((packed)) StoredSettings {
  uint32_t magic;    // 'HMS2'
  uint16_t version;
  uint16_t size;
  Params   params;
  uint32_t crc;      // CRC32 over everything above
};

static const uint32_t SETTINGS_MAGIC = 0x33534D48; // "HMS3"
static const char*    SETTINGS_PATH  = "/settings3.bin";

static Params defaultParams() {
  Params p;
  memset(&p, 0, sizeof(p));
  // Uncalibrated guess so the mouse does something before calibration.
  p.fwd[0] = 1; p.fwd[1] = 0; p.fwd[2] = 0;
  p.pitch0 = 0;
  p.dist = 1500;
  p.gainX = 1.5f;
  p.gainY = -1.5f;
  p.gainXNeg = 1.5f;
  p.gainYNeg = -1.5f;
  p.motionDps = 6.0f;
  p.screenW = 1920;
  p.screenH = 1080;
  p.pxPerCount = 1;
  p.smoothing = 0.75f;
  p.deadzoneDeg = 0.25f;
  p.wakeDeg = 2.0f;
  p.restAfterS = 1.0f;
  p.resyncAfterS = 5.0f;
  p.flags = FLAG_ABS_SYNC | FLAG_EDGE_SYNC | FLAG_AUTO_BIAS;
  p.version = PARAMS_VERSION;
  return p;
}

static Params params;

static uint32_t crc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320 & (-(int32_t)(crc & 1)));
  }
  return ~crc;
}

static bool finite3(float a, float b, float c) { return isfinite(a) && isfinite(b) && isfinite(c); }

static bool paramsValid(const Params& p) {
  float n = sqrtf(p.fwd[0] * p.fwd[0] + p.fwd[1] * p.fwd[1] + p.fwd[2] * p.fwd[2]);
  return p.version == PARAMS_VERSION && finite3(p.fwd[0], p.fwd[1], p.fwd[2]) && n > 0.9f && n < 1.1f &&
         fabsf(p.pitch0) < 1.5f &&
         p.dist > 50 && p.dist < 50000 &&
         fabsf(p.gainX) > 0.05f && fabsf(p.gainX) < 20 &&
         fabsf(p.gainY) > 0.05f && fabsf(p.gainY) < 20 &&
         fabsf(p.gainXNeg) > 0.05f && fabsf(p.gainXNeg) < 20 &&
         fabsf(p.gainYNeg) > 0.05f && fabsf(p.gainYNeg) < 20 &&
         p.motionDps >= 1 && p.motionDps <= 60 &&
         p.screenW >= 100 && p.screenW < 20000 && p.screenH >= 100 && p.screenH < 20000 &&
         p.pxPerCount > 0.05f && p.pxPerCount < 20 &&
         finite3(p.gyroBias[0], p.gyroBias[1], p.gyroBias[2]) && fabsf(p.gyroBias[0]) < 30 && fabsf(p.gyroBias[1]) < 30 && fabsf(p.gyroBias[2]) < 30 &&
         p.smoothing >= 0 && p.smoothing <= 0.95f &&
         p.deadzoneDeg >= 0 && p.deadzoneDeg < 10 &&
         p.wakeDeg >= 0 && p.wakeDeg < 45 &&
         p.restAfterS >= 0 && p.restAfterS < 60 &&
         p.resyncAfterS >= 0 && p.resyncAfterS < 600;
}

static bool loadSettings() {
  File f(InternalFS);
  if (!f.open(SETTINGS_PATH, FILE_O_READ)) return false;
  StoredSettings s;
  int n = f.read(&s, sizeof(s));
  f.close();
  if (n != (int)sizeof(s)) return false;
  if (s.magic != SETTINGS_MAGIC || s.version != PARAMS_VERSION || s.size != sizeof(Params)) return false;
  if (crc32((const uint8_t*)&s, offsetof(StoredSettings, crc)) != s.crc) return false;
  if (!paramsValid(s.params)) return false;
  params = s.params;
  return true;
}

static bool saveSettings() {
  StoredSettings s;
  s.magic = SETTINGS_MAGIC;
  s.version = PARAMS_VERSION;
  s.size = sizeof(Params);
  s.params = params;
  s.crc = crc32((const uint8_t*)&s, offsetof(StoredSettings, crc));
  InternalFS.remove(SETTINGS_PATH);  // FILE_O_WRITE appends, so remove first
  File f(InternalFS);
  if (!f.open(SETTINGS_PATH, FILE_O_WRITE)) return false;
  size_t n = f.write((const uint8_t*)&s, sizeof(s));
  f.close();
  return n == sizeof(s);
}

// ---------------------------------------------------------------- pairing PIN and update mode
// Pairing PIN (only used when FLAG_PIN is on): a computer has to type it once when it pairs.
// Without that pairing nobody can read or change the settings. Set it from the web page. Forgot it? See "resetpin" in loop().
static const char* DEFAULT_PIN = "123456";
static const char* PIN_PATH = "/pin.txt";
static const char* DFU_ONCE_PATH = "/dfu_once";
static char devicePin[7] = "123456";
static bool dfuThisStart = false;

static void loadPin() {
  strcpy(devicePin, DEFAULT_PIN);
  File f(InternalFS);
  if (!f.open(PIN_PATH, FILE_O_READ)) return;
  char buf[7] = {0};
  int n = f.read(buf, 6);
  f.close();
  if (n != 6) return;
  for (int i = 0; i < 6; i++) if (buf[i] < '0' || buf[i] > '9') return;
  memcpy(devicePin, buf, 7);
}

static bool savePin(const char* pin) {
  InternalFS.remove(PIN_PATH);
  File f(InternalFS);
  if (!f.open(PIN_PATH, FILE_O_WRITE)) return false;
  size_t n = f.write((const uint8_t*)pin, 6);
  f.close();
  return n == 6;
}

static void restartDevice() {
  delay(300);  // let the last Bluetooth reply go out
  NVIC_SystemReset();
}

// ---------------------------------------------------------------- HID report map
// Report 1: relative mouse (buttons, x, y, wheel), 4 bytes.
// Report 2: absolute pointer (buttons, x, y in 0..32767 across the screen), 5 bytes.
static const uint8_t  RID_REL = 1;
static const uint8_t  RID_ABS = 2;
static const uint16_t ABS_MAX = 32767;

static const uint8_t hidReportMap[] = {
  0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,       // Usage Page (Generic Desktop), Usage (Mouse), Collection (Application)
  0x85, RID_REL,                            //   Report ID 1
  0x09, 0x01, 0xA1, 0x00,                   //   Usage (Pointer), Collection (Physical)
  0x05, 0x09, 0x19, 0x01, 0x29, 0x03,       //     Buttons 1..3
  0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02,
  0x95, 0x01, 0x75, 0x05, 0x81, 0x03,       //     5 bits padding
  0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x38, // X, Y, Wheel
  0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x03, 0x81, 0x06, // -127..127, relative
  0xC0, 0xC0,

  0x05, 0x01, 0x09, 0x02, 0xA1, 0x01,       // Usage Page (Generic Desktop), Usage (Mouse), Collection (Application)
  0x85, RID_ABS,                            //   Report ID 2
  0x09, 0x01, 0xA1, 0x00,                   //   Usage (Pointer), Collection (Physical)
  0x05, 0x09, 0x19, 0x01, 0x29, 0x03,       //     Buttons 1..3 (always 0; some OSes need buttons to accept the device)
  0x15, 0x00, 0x25, 0x01, 0x95, 0x03, 0x75, 0x01, 0x81, 0x02,
  0x95, 0x01, 0x75, 0x05, 0x81, 0x03,
  0x05, 0x01, 0x09, 0x30, 0x09, 0x31,       //     X, Y
  0x16, 0x00, 0x00, 0x26, 0xFF, 0x7F,       //     0..32767
  0x75, 0x10, 0x95, 0x02, 0x81, 0x02,       //     16 bit, absolute
  0xC0, 0xC0,
};

struct __attribute__((packed)) RelReport { uint8_t buttons; int8_t x, y, wheel; };
struct __attribute__((packed)) AbsReport { uint8_t buttons; uint16_t x, y; };

BLEHidGeneric hid(2, 0, 0);
static uint8_t mouseButtons = 0;  // no button on this build; kept for a future click source

static void sendRel(int8_t dx, int8_t dy) {
  RelReport r = { mouseButtons, dx, dy, 0 };
  hid.inputReport(RID_REL, &r, sizeof(r));
}

static void sendAbs(float xPx, float yPx) {
  float fx = constrain(xPx / params.screenW, 0.0f, 1.0f);
  float fy = constrain(yPx / params.screenH, 0.0f, 1.0f);
  AbsReport r = { 0, (uint16_t)(fx * ABS_MAX + 0.5f), (uint16_t)(fy * ABS_MAX + 0.5f) };
  hid.inputReport(RID_ABS, &r, sizeof(r));
}

// ---------------------------------------------------------------- settings service (BLE GATT)
// Service : 6e400200-8a3c-4f2b-9d4e-48b1c0a1f001
// Control : 6e400201-...  write, 1-8 bytes: command byte + arguments (see Command)
// Stream  : 6e400202-...  notify, 16 bytes, only while calibrating, 100 Hz:
//                         uint16 time ms, int16 qw,qx,qy,qz (x32767),
//                         int16 gyro x,y,z after bias (0.1 deg/s) for the page's sensor check
// Params  : 6e400203-...  read/write, 92 bytes (struct Params)
// Status  : 6e400204-...  read/notify, 7 bytes: mode (0 normal, 1 calibrating), params.flags,
//                         last save result (0 none, 1 ok, 2 failed), bias capture counter,
//                         firmware version major, minor, recenter counter
#define HM_UUID(b) { 0x01, 0xf0, 0xa1, 0xc0, 0xb1, 0x48, 0x4e, 0x9d, 0x2b, 0x4f, 0x3c, 0x8a, b, 0x02, 0x40, 0x6e }
static const uint8_t UUID_SVC[16]    = HM_UUID(0x00);
static const uint8_t UUID_CTRL[16]   = HM_UUID(0x01);
static const uint8_t UUID_STREAM[16] = HM_UUID(0x02);
static const uint8_t UUID_PARAMS[16] = HM_UUID(0x03);
static const uint8_t UUID_STATUS[16] = HM_UUID(0x04);

enum Command : uint8_t {
  CMD_ENTER_CALIBRATE = 0x01,  // start streaming orientation, pause the head pointer
  CMD_EXIT_CALIBRATE  = 0x02,
  CMD_SAVE            = 0x03,  // write current params to flash
  CMD_RESET_DEFAULTS  = 0x04,  // defaults in RAM (send CMD_SAVE to keep them)
  CMD_CAPTURE_BIAS    = 0x05,  // average the gyro for 1 s (head must be still) and store it as bias
  CMD_RECENTER        = 0x06,  // the current head direction becomes the screen center
  CMD_TEST_REL        = 0x07,  // args: int8 dx, int8 dy, uint8 count. Sends count relative reports
  CMD_TEST_ABS        = 0x08,  // args: uint16 x, uint16 y (0..32767). Sends one absolute report
  CMD_DFU_ONCE        = 0x09,  // restart with the Bluetooth update service turned on, for one start only
  CMD_SET_PIN         = 0x0A,  // args: 6 ASCII digits. New pairing PIN; the device restarts
  CMD_FORGET_PAIRINGS = 0x0B,  // forget every paired computer; the device restarts
  CMD_RESTART         = 0x0C,  // restart (needed after turning the PIN on or off)
};

BLEDfu            bledfu;   // firmware updates over Bluetooth; only turned on for one start after CMD_DFU_ONCE
BLEDis            bledis;
BLEBas            blebas;
BLEService        setSvc(UUID_SVC);
BLECharacteristic ctrlChr(UUID_CTRL);
BLECharacteristic streamChr(UUID_STREAM);
BLECharacteristic paramsChr(UUID_PARAMS);
BLECharacteristic statusChr(UUID_STATUS);

static volatile bool calibrating = false;
static volatile bool saveRequested = false;      // flash writes happen in loop(), not in BLE callbacks
static volatile bool recenterRequested = false;
static volatile bool biasRequested = false;
static volatile bool resetPointerRequested = false;
static volatile bool dfuOnceRequested = false;
static volatile bool forgetRequested = false;
static volatile bool restartRequested = false;
static volatile bool pinPending = false;
static char pendingPin[7] = {0};
static uint8_t  saveResult = 0;
static uint8_t  biasCounter = 0;
static uint8_t  recenterCounter = 0;  // goes up by one every time a recenter really happens

// Test moves are queued from the BLE callback and sent from loop().
static volatile bool     testRelPending = false;
static volatile int8_t   testRelDx = 0, testRelDy = 0;
static volatile uint8_t  testRelCount = 0;
static volatile bool     testAbsPending = false;
static volatile uint16_t testAbsX = 0, testAbsY = 0;

static void publishStatus() {
  uint8_t s[7] = { (uint8_t)(calibrating ? 1 : 0), params.flags, saveResult, biasCounter, FW_MAJOR, FW_MINOR, recenterCounter };
  statusChr.write(s, sizeof(s));
  statusChr.notify(s, sizeof(s));
}

static void onCtrlWrite(uint16_t, BLECharacteristic*, uint8_t* d, uint16_t len) {
  if (len < 1) return;
  switch (d[0]) {
    case CMD_ENTER_CALIBRATE: calibrating = true;  publishStatus(); break;
    case CMD_EXIT_CALIBRATE:  calibrating = false; resetPointerRequested = true; publishStatus(); break;
    case CMD_SAVE:            saveResult = 0; publishStatus(); saveRequested = true; break;  // 0 = busy, then 1 ok / 2 failed
    case CMD_RESET_DEFAULTS:
      params = defaultParams();
      paramsChr.write(&params, sizeof(params));
      publishStatus();
      break;
    case CMD_CAPTURE_BIAS:    biasRequested = true; break;
    case CMD_RECENTER:        recenterRequested = true; break;
    case CMD_TEST_REL:
      if (len >= 4) { testRelDx = (int8_t)d[1]; testRelDy = (int8_t)d[2]; testRelCount = d[3]; testRelPending = true; }
      break;
    case CMD_DFU_ONCE:        dfuOnceRequested = true; break;
    case CMD_FORGET_PAIRINGS: forgetRequested = true; break;
    case CMD_RESTART:         restartRequested = true; break;
    case CMD_SET_PIN:
      if (len >= 7) {
        bool ok = true;
        for (int i = 0; i < 6; i++) ok = ok && d[1 + i] >= '0' && d[1 + i] <= '9';
        if (ok) { memcpy(pendingPin, d + 1, 6); pendingPin[6] = 0; pinPending = true; }
      }
      break;
    case CMD_TEST_ABS:
      if (len >= 5) { testAbsX = d[1] | (d[2] << 8); testAbsY = d[3] | (d[4] << 8); testAbsPending = true; }
      break;
  }
}

static void onParamsWrite(uint16_t, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  if (len == sizeof(Params)) {
    Params p;
    memcpy(&p, data, sizeof(p));
    if (paramsValid(p)) {
      params = p;
      publishStatus();
      return;
    }
  }
  chr->write(&params, sizeof(params));  // rejected: put the current values back
}

static void setupSettingsService() {
  // With the PIN on, the settings only work over a link that was paired with the PIN.
  const SecureMode_t sec = (params.flags & FLAG_PIN) ? SECMODE_ENC_WITH_MITM : SECMODE_OPEN;
  setSvc.begin();

  ctrlChr.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
  ctrlChr.setPermission(SECMODE_NO_ACCESS, sec);
  ctrlChr.setMaxLen(8);
  ctrlChr.setWriteCallback(onCtrlWrite);
  ctrlChr.begin();

  streamChr.setProperties(CHR_PROPS_NOTIFY);
  streamChr.setPermission(sec, SECMODE_NO_ACCESS);
  streamChr.setFixedLen(16);
  streamChr.begin();

  paramsChr.setProperties(CHR_PROPS_READ | CHR_PROPS_WRITE);
  paramsChr.setPermission(sec, sec);
  paramsChr.setFixedLen(sizeof(Params));
  paramsChr.setWriteCallback(onParamsWrite);
  paramsChr.begin();
  paramsChr.write(&params, sizeof(params));

  statusChr.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  statusChr.setPermission(sec, SECMODE_NO_ACCESS);
  statusChr.setFixedLen(7);
  statusChr.begin();
  publishStatus();
}

static void setupHid() {
  uint16_t inputLen[] = { sizeof(RelReport), sizeof(AbsReport) };
  hid.setReportLen(inputLen, NULL, NULL);
  hid.enableMouse(false);  // no boot protocol; desktop OSes use report protocol
  hid.setReportMap(hidReportMap, sizeof(hidReportMap));
  hid.begin();
}

static void startAdvertising() {
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addAppearance(BLE_APPEARANCE_HID_MOUSE);
  Bluefruit.Advertising.addService(hid);
  Bluefruit.ScanResponse.addService(setSvc);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);   // 20 ms fast, 152.5 ms slow (units of 0.625 ms)
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

// Connection log on the USB serial port (arduino-cli monitor -p /dev/ttyACM0 -c baudrate=115200).
static void logLine(const char* a, int v = -1) {
  Serial.print(millis()); Serial.print(" ms  "); Serial.print(a);
  if (v >= 0) { Serial.print(" 0x"); Serial.print(v, HEX); }
  Serial.println();
}

static void onSecured(uint16_t) { logLine("link encrypted"); }
static void onPairComplete(uint16_t, uint8_t status) { logLine("pairing finished, status (0 = ok)", status); }

static void onConnect(uint16_t) {
  logLine("connected");
  // Keep advertising while connected, so the browser's device picker can still find the device
  // (Chrome on Windows only lists devices that are advertising). The browser then shares the
  // computer's existing connection.
  if (Bluefruit.connected() < 2) Bluefruit.Advertising.start(0);
  resetPointerRequested = true;
}

static void onDisconnect(uint16_t, uint8_t reason) {
  logLine("disconnected, reason", reason);
  calibrating = false;  // never stay in calibrate mode without the page
}

// ---------------------------------------------------------------- IMU
LSM6DS3 imu(I2C_MODE, 0x6A);

static void imuPower(bool on) {
#ifdef PIN_LSM6DS3TR_C_POWER
  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, on ? HIGH : LOW);
  if (on) delay(20);
#else
  (void)on;
#endif
}

// ---------------------------------------------------------------- orientation (Mahony filter)
// q rotates sensor axes into world axes. World Z points up (from gravity). World heading is
// arbitrary and drifts slowly; recentering fixes it.
static float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
static const float MAHONY_KP = 0.5f;

static void mahonyUpdate(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
  // gx..gz in rad/s, ax..az in g
  float n = sqrtf(ax * ax + ay * ay + az * az);
  if (n > 0.7f && n < 1.3f) {  // only trust the accelerometer when it mostly measures gravity
    ax /= n; ay /= n; az /= n;
    float vx = 2 * (q1 * q3 - q0 * q2);
    float vy = 2 * (q0 * q1 + q2 * q3);
    float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;
    gx += MAHONY_KP * (ay * vz - az * vy);
    gy += MAHONY_KP * (az * vx - ax * vz);
    gz += MAHONY_KP * (ax * vy - ay * vx);
  }
  gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
  float a = q0, b = q1, c = q2;
  q0 += -b * gx - c * gy - q3 * gz;
  q1 +=  a * gx + c * gz - q3 * gy;
  q2 +=  a * gy - b * gz + q3 * gx;
  q3 +=  a * gz + b * gy - c * gx;
  n = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}

// Rotate a sensor-frame vector into the world frame.
static void rotateToWorld(const float* v, float* out) {
  float r00 = 1 - 2 * (q2 * q2 + q3 * q3), r01 = 2 * (q1 * q2 - q0 * q3), r02 = 2 * (q1 * q3 + q0 * q2);
  float r10 = 2 * (q1 * q2 + q0 * q3), r11 = 1 - 2 * (q1 * q1 + q3 * q3), r12 = 2 * (q2 * q3 - q0 * q1);
  float r20 = 2 * (q1 * q3 - q0 * q2), r21 = 2 * (q2 * q3 + q0 * q1), r22 = 1 - 2 * (q1 * q1 + q2 * q2);
  out[0] = r00 * v[0] + r01 * v[1] + r02 * v[2];
  out[1] = r10 * v[0] + r11 * v[1] + r12 * v[2];
  out[2] = r20 * v[0] + r21 * v[1] + r22 * v[2];
}

static float wrapPi(float a) {
  while (a > PI) a -= 2 * PI;
  while (a < -PI) a += 2 * PI;
  return a;
}

// Heading (rad, around world up) and elevation (rad) of the head's forward direction.
static void headAngles(float& heading, float& elevation) {
  float fwd[3] = { params.fwd[0], params.fwd[1], params.fwd[2] };  // copy out of the packed struct
  float f[3];
  rotateToWorld(fwd, f);
  heading = atan2f(f[1], f[0]);
  elevation = asinf(constrain(f[2], -1.0f, 1.0f));
}

// ---------------------------------------------------------------- battery
static uint8_t readBatteryPercent() {
#if defined(VBAT_ENABLE) && defined(PIN_VBAT)
  // P0.14 (VBAT_ENABLE) must be LOW while reading, otherwise P0.31 sees the full battery voltage.
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);
  analogReference(AR_INTERNAL_2_4);
  analogReadResolution(12);
  delay(2);
  uint32_t raw = 0;
  for (int i = 0; i < 8; i++) raw += analogRead(PIN_VBAT);
  raw /= 8;
  // Divider on the XIAO: 1 MOhm over 510 kOhm. Check against a multimeter and adjust if needed.
  float v = (raw / 4095.0f) * 2.4f * (1510.0f / 510.0f);
  float pct = (v - 3.3f) / (4.15f - 3.3f) * 100.0f;
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return (uint8_t)pct;
#else
  return 100;
#endif
}

static void blink(uint8_t led, uint32_t ms) {
  digitalWrite(led, LOW); delay(ms); digitalWrite(led, HIGH);
}

// ---------------------------------------------------------------- pointer
// Sensitivity hook. Tyler's sensitivity rules go here. Input and output are head angles in
// radians, measured from the screen center. params.spare is free for these rules and is saved to
// flash with everything else. Default: no change.
static void shapeAngles(float& yaw, float& pitch) {
  (void)yaw; (void)pitch;
}

// Screen point (pixels from the top-left corner) where the head points, from the 3D ray model.
static void pointFromAngles(float yaw, float pitch, float& x, float& y) {
  const float LIM = 1.4f;  // rad, keeps tan() finite when looking far away from the screen
  float gx = yaw >= 0 ? params.gainX : params.gainXNeg;
  float gy = pitch >= 0 ? params.gainY : params.gainYNeg;
  float ax = constrain(gx * yaw, -LIM, LIM);
  float ay = constrain(gy * pitch, -LIM, LIM);
  x = params.screenW * 0.5f + params.dist * tanf(ax);
  y = params.screenH * 0.5f + params.dist * tanf(ay) / cosf(ax);
}

enum PointerState : uint8_t { PS_RESTING, PS_ENGAGED };

static float yawCenter = 0;                 // heading that maps to screen center (RAM only; drifts)
static bool  haveCenter = false;
static float smYaw = 0, smPitch = 0;        // smoothed angles
static float outYaw = 0, outPitch = 0;      // after deadzone
static float restYaw = 0, restPitch = 0;
static PointerState pstate = PS_RESTING;
static uint32_t lastMotionAt = 0;           // last time the head turned faster than params.motionDps
static uint32_t restSince = 0;
static bool  synced = false;                // false until the first absolute sync after connecting
static float beliefX = 0, beliefY = 0;      // where the device believes the cursor is (pixels)
static float pendX = 0, pendY = 0;          // HID counts still to send
static int8_t edgeX = 0, edgeY = 0;         // which edge was last pushed (-1, 0, 1)

static const float MOTION_DPS = 6.0f;  // only for switching to the slower idle sample rate
static const int   MAX_REPORTS_PER_TICK = 6;

static void resetPointer() {
  pstate = PS_RESTING;
  synced = false;
  pendX = pendY = 0;
  edgeX = edgeY = 0;
  restSince = millis();
  restYaw = outYaw; restPitch = outPitch;
}

static void flushPending() {
  for (int i = 0; i < MAX_REPORTS_PER_TICK; i++) {
    float sx = constrain(pendX, -127.0f, 127.0f);
    float sy = constrain(pendY, -127.0f, 127.0f);
    int8_t dx = (int8_t)(sx > 0 ? floorf(sx) : ceilf(sx));
    int8_t dy = (int8_t)(sy > 0 ? floorf(sy) : ceilf(sy));
    if (dx == 0 && dy == 0) return;
    sendRel(dx, dy);
    pendX -= dx;
    pendY -= dy;
  }
}

static void syncAbsolute(float x, float y) {
  x = constrain(x, 0.0f, params.screenW - 1);
  y = constrain(y, 0.0f, params.screenH - 1);
  sendAbs(x, y);
  beliefX = x; beliefY = y;
  pendX = pendY = 0;
  synced = true;
}

static void recenter() {
  float h, e;
  headAngles(h, e);
  yawCenter = h;
  haveCenter = true;
  params.pitch0 = e;  // RAM only; "Save" on the page keeps it
  smYaw = smPitch = outYaw = outPitch = 0;
  float cx = params.screenW * 0.5f, cy = params.screenH * 0.5f;
  if (params.flags & FLAG_ABS_SYNC) syncAbsolute(cx, cy);
  else { beliefX = cx; beliefY = cy; }
  pstate = PS_ENGAGED;
  lastMotionAt = millis();
  recenterCounter++;
  publishStatus();
  blink(LED_BLUE, 60);
}

// One edge-sync axis. t = where the head points, size = screen size on that axis.
static void edgeSync(float t, float size, int8_t& edge, float& pend) {
  float margin = 0.02f * size;
  if (t > size + margin && edge != 1)       { pend += 1.2f * size / params.pxPerCount; edge = 1; }
  else if (t < -margin && edge != -1)       { pend -= 1.2f * size / params.pxPerCount; edge = -1; }
  else if (t > margin && t < size - margin) { edge = 0; }
}

static void updatePointer(uint32_t now, float headSpeedDps) {
  float h, e;
  headAngles(h, e);
  if (!haveCenter) {
    // First sample: assume the user faces the screen center. The page's Recenter button fixes it.
    yawCenter = h;
    haveCenter = true;
  }
  float yaw = wrapPi(h - yawCenter);
  float pitch = e - params.pitch0;

  float a = params.smoothing;
  smYaw = a * smYaw + (1 - a) * yaw;
  smPitch = a * smPitch + (1 - a) * pitch;

  float dz = params.deadzoneDeg * (PI / 180);
  if (smYaw - outYaw > dz) outYaw = smYaw - dz; else if (outYaw - smYaw > dz) outYaw = smYaw + dz;
  if (smPitch - outPitch > dz) outPitch = smPitch - dz; else if (outPitch - smPitch > dz) outPitch = smPitch + dz;

  float sy = outYaw, sp = outPitch;
  shapeAngles(sy, sp);
  float tx, ty;
  pointFromAngles(sy, sp, tx, ty);

  if (headSpeedDps > params.motionDps) lastMotionAt = now;

  if (pstate == PS_ENGAGED) {
    if (now - lastMotionAt > (uint32_t)(params.restAfterS * 1000)) {
      pstate = PS_RESTING;
      restSince = now;
      restYaw = outYaw; restPitch = outPitch;
      return;
    }
  } else {
    float dyaw = outYaw - restYaw, dpitch = outPitch - restPitch;
    if (sqrtf(dyaw * dyaw + dpitch * dpitch) <= params.wakeDeg * (PI / 180)) {
      return;  // resting: send nothing, so the physical mouse is free
    }
    pstate = PS_ENGAGED;
    bool longRest = !synced || (now - restSince >= (uint32_t)(params.resyncAfterS * 1000));
    if (longRest && (params.flags & FLAG_ABS_SYNC)) {
      syncAbsolute(tx, ty);
      return;
    }
    // Short rest: continue from where the cursor is now, without a catch-up jump. The head movement
    // that woke the pointer is not replayed; edge sync or the next long rest puts it back in line.
    beliefX = constrain(tx, 0.0f, params.screenW - 1);
    beliefY = constrain(ty, 0.0f, params.screenH - 1);
    synced = true;
    return;
  }

  float dx = constrain(tx, 0.0f, params.screenW - 1) - beliefX;
  float dy = constrain(ty, 0.0f, params.screenH - 1) - beliefY;
  beliefX += dx; beliefY += dy;
  pendX += dx / params.pxPerCount;
  pendY += dy / params.pxPerCount;

  if (params.flags & FLAG_EDGE_SYNC) {
    edgeSync(tx, params.screenW, edgeX, pendX);
    edgeSync(ty, params.screenH, edgeY, pendY);
  }
  flushPending();
}

// ---------------------------------------------------------------- gyro bias
static float    rawG[3], rawA[3];
static uint32_t stillSince = 0;
static int      biasSamples = 0;   // >0 while capturing
static float    biasSum[3];

static void updateBias(uint32_t now) {
  if (biasSamples > 0) {
    for (int i = 0; i < 3; i++) biasSum[i] += rawG[i];
    if (++biasSamples > 100) {
      for (int i = 0; i < 3; i++) params.gyroBias[i] = biasSum[i] / 100.0f;
      biasSamples = 0;
      biasCounter++;
      paramsChr.write(&params, sizeof(params));
      publishStatus();
    }
    return;
  }
  // Auto bias: when the head has been perfectly still for 2 s, slowly pull the bias toward the reading.
  if (!(params.flags & FLAG_AUTO_BIAS)) return;
  float an = sqrtf(rawA[0] * rawA[0] + rawA[1] * rawA[1] + rawA[2] * rawA[2]);
  bool still = fabsf(an - 1.0f) < 0.03f;
  for (int i = 0; i < 3; i++) still = still && fabsf(rawG[i] - params.gyroBias[i]) < 1.5f;
  if (!still) { stillSince = now; return; }
  if (now - stillSince > 2000) {
    for (int i = 0; i < 3; i++) params.gyroBias[i] += 0.002f * (rawG[i] - params.gyroBias[i]);
  }
}

// ---------------------------------------------------------------- main sample step
static uint32_t lastSampleAt = 0;
static uint32_t lastMoveAt = 0;

static void sampleStep(uint32_t now) {
  rawG[0] = imu.readFloatGyroX();  rawG[1] = imu.readFloatGyroY();  rawG[2] = imu.readFloatGyroZ();
  rawA[0] = imu.readFloatAccelX(); rawA[1] = imu.readFloatAccelY(); rawA[2] = imu.readFloatAccelZ();

  float dt = (now - lastSampleAt) / 1000.0f;
  if (dt > 0.1f) dt = 0.1f;
  lastSampleAt = now;

  if (biasRequested) {
    biasRequested = false;
    biasSamples = 1;
    biasSum[0] = biasSum[1] = biasSum[2] = 0;
  }
  updateBias(now);

  float g[3];
  for (int i = 0; i < 3; i++) g[i] = rawG[i] - params.gyroBias[i];
  float speed = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
  const float D2R = PI / 180;
  mahonyUpdate(g[0] * D2R, g[1] * D2R, g[2] * D2R, rawA[0], rawA[1], rawA[2], dt);

  if (speed > MOTION_DPS) lastMoveAt = now;

  if (!Bluefruit.connected()) return;

  if (calibrating) {
    int16_t pkt[8];
    uint16_t t = (uint16_t)now;
    memcpy(&pkt[0], &t, 2);
    pkt[1] = (int16_t)(q0 * 32767); pkt[2] = (int16_t)(q1 * 32767);
    pkt[3] = (int16_t)(q2 * 32767); pkt[4] = (int16_t)(q3 * 32767);
    for (int i = 0; i < 3; i++) pkt[5 + i] = (int16_t)constrain(g[i] * 10, -32767.0f, 32767.0f);
    streamChr.notify(pkt, sizeof(pkt));
    lastMoveAt = now;  // stay at full rate while calibrating
    return;
  }

  if (resetPointerRequested) { resetPointerRequested = false; resetPointer(); }
  if (recenterRequested) {
    recenterRequested = false;
    if (params.flags & FLAG_CALIBRATED) recenter();
    return;
  }

  // No cursor control until the web page has calibrated the device.
  if (!(params.flags & FLAG_CALIBRATED)) return;
  updatePointer(now, speed);
}

static void runTests() {
  if (testAbsPending) {
    testAbsPending = false;
    AbsReport r = { 0, testAbsX, testAbsY };
    hid.inputReport(RID_ABS, &r, sizeof(r));
  }
  if (testRelPending) {
    testRelPending = false;
    for (uint8_t i = 0; i < testRelCount; i++) { sendRel(testRelDx, testRelDy); delay(8); }
  }
}

// ---------------------------------------------------------------- setup / loop
void setup() {
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_BLUE, LOW);   // blue on during boot

  Serial.begin(115200);
  InternalFS.begin();
  if (!loadSettings()) params = defaultParams();
  loadPin();
  {
    File f(InternalFS);
    if (f.open(DFU_ONCE_PATH, FILE_O_READ)) {  // update mode was requested: on for this start only
      f.close();
      InternalFS.remove(DFU_ONCE_PATH);
      dfuThisStart = true;
    }
  }

  imuPower(true);
  imu.settings.gyroRange = 500;   // deg/s; finer steps than the 2000 default, still enough for head turns
  imu.settings.accelRange = 4;    // g
  imu.begin();

  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);  // larger MTU so the 92-byte params fit in one write
  Bluefruit.begin(2, 0);                         // 2 links so advertising can continue while connected
  Bluefruit.setTxPower(0);
  {
    // First start of 2.3: forget pairings made by older firmware. Old pairings were the cause of
    // the instant disconnects after updating to 2.2.
    File f(InternalFS);
    if (!f.open("/bonds_v23", FILE_O_READ)) {
      Bluefruit.Periph.clearBonds();
      if (f.open("/bonds_v23", FILE_O_WRITE)) { f.write((const uint8_t*)"1", 1); f.close(); }
    } else {
      f.close();
    }
  }
  if (params.flags & FLAG_PIN) Bluefruit.Security.setPIN(devicePin);  // computers must enter this PIN to pair
  Bluefruit.setName(DEVICE_NAME);
  Bluefruit.Periph.setConnInterval(6, 12);       // 7.5-15 ms
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);
  Bluefruit.Security.setSecuredCallback(onSecured);
  Bluefruit.Security.setPairCompleteCallback(onPairComplete);

  if (dfuThisStart) bledfu.begin();  // must be the first service
  bledis.setManufacturer("DIY");
  bledis.setModel("HeadMouse v2");
  static char fwRev[8];
  snprintf(fwRev, sizeof(fwRev), "%u.%u", FW_MAJOR, FW_MINOR);
  bledis.setFirmwareRev(fwRev);
  bledis.begin();
  blebas.begin();
  blebas.write(readBatteryPercent());
  setupHid();
  setupSettingsService();

  startAdvertising();

  lastSampleAt = lastMoveAt = millis();

  digitalWrite(LED_BLUE, HIGH);
}

void loop() {
  static uint32_t lastBattery = 0;
  uint32_t now = millis();

  if (pinPending) {
    pinPending = false;
    bool ok = savePin(pendingPin);
    blink(ok ? LED_GREEN : LED_RED, 300);
    if (ok) restartDevice();
  }
  if (restartRequested) { restartRequested = false; restartDevice(); }
  if (forgetRequested) {
    forgetRequested = false;
    Bluefruit.Periph.clearBonds();
    restartDevice();
  }
  if (dfuOnceRequested) {
    dfuOnceRequested = false;
    File f(InternalFS);
    if (f.open(DFU_ONCE_PATH, FILE_O_WRITE)) { f.write((const uint8_t*)"1", 1); f.close(); }
    restartDevice();
  }

  // Recovery over USB (needs the cable, so it is safe): open a serial monitor at 115200 and type
  // resetpin  -> PIN turned off and back to 123456, all pairings forgotten.
  static char line[16];
  static uint8_t lineLen = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[lineLen] = 0;
      if (strcmp(line, "resetpin") == 0) {
        InternalFS.remove(PIN_PATH);
        params.flags &= ~FLAG_PIN;  // PIN off, so any computer can pair again
        saveSettings();
        Bluefruit.Periph.clearBonds();
        Serial.println("PIN turned off (reset to 123456) and pairings cleared. Restarting.");
        restartDevice();
      }
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }

  if (saveRequested) {
    saveRequested = false;
    bool ok = saveSettings();
    saveResult = ok ? 1 : 2;
    paramsChr.write(&params, sizeof(params));
    publishStatus();
    blink(ok ? LED_GREEN : LED_RED, 100);
  }

  if (now - lastBattery > BATTERY_PERIOD_MS) {
    lastBattery = now;
    blebas.write(readBatteryPercent());
  }

  // The orientation filter runs even when not connected, so it is settled when a computer connects.
  sampleStep(now);
  if (Bluefruit.connected()) runTests();

  bool idle = !calibrating && (now - lastMoveAt > IDLE_AFTER_MS);
  delay(idle ? IDLE_PERIOD_MS : ACTIVE_PERIOD_MS);  // delay() sleeps the CPU on this core
}
