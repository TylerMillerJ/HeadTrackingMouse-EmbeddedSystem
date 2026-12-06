# HeadMouse

A Bluetooth mouse that clips onto glasses. You point your head at a spot on the screen and the cursor goes there. It has no button: it moves the cursor only, and you click with your normal mouse or touchpad for now. A power switch turns it on and off.

```
firmware/HeadMouse/HeadMouse.ino   Arduino sketch for the Seeed XIAO nRF52840 Sense
web/                               Calibration page (host it free on GitHub Pages)
case/headmouse_case.scad           OpenSCAD model: box, lid, test clip
desktop/calibrate.py               OLD Python tool. Does not work with firmware v2. Use the web page.
```

## How it works

**It measures head turning only.** The glasses can't see your eyes. To move the cursor, you turn your head so your nose points at the spot. Moving only your eyes does nothing, and sliding your head sideways without turning it does nothing.

**It does nothing until calibrated.** After the firmware is installed, the glasses don't touch the cursor until you calibrate them on the web page.

**Pointer model.** The glasses track the head's direction in 3D (gyro + accelerometer). The cursor goes where a straight line from your face hits the screen:

```
x = dist * tan(gainX * yaw)
y = dist * tan(gainY * pitch) / cos(gainX * yaw)
```

`yaw` and `pitch` are how far the head is turned from the screen center. Because of `tan`, one degree of head turn moves the cursor more near the edges than near the center, which is how a flat screen works when you look at it from one point. `dist`, `gainX` and `gainY` come from calibration. The gains are there because people turn their head less than their eyes move; the gain is how much the pointing angle is bigger than the head angle.

**Sharing the cursor with a normal mouse.** The device can't read where the cursor is. It only knows where it put the cursor. So:

1. While your head moves, the device sends relative movements ("move 12 px right"). If you moved the cursor with your normal mouse, the head keeps moving it from wherever it is now. Nothing jumps.
2. When your head has been still for 1 s, the head pointer rests. Small head movements are then ignored, so you can use the normal mouse without the head pulling the cursor away. It starts again when you turn your head more than 2°, from where the cursor is, without a jump.
3. If it rested for 5 s or longer, waking up puts the cursor exactly where your head points (one absolute move). That puts it back on the calibration, so any offset the normal mouse caused is gone.
4. When you point your head past a screen edge, the device pushes the cursor against that edge once. The computer stops the cursor at the edge, so the device knows exactly where it is again on that axis. This also removes offsets, and it works even on a computer that ignores absolute moves.

All of these can be changed on the web page. Each setting there says what higher and lower do, its range and its default.

**Why not absolute only?** With absolute reports only, the head would own the cursor: every tiny head movement would pull the cursor back from wherever the normal mouse put it. **Why not relative only?** Then the device can never get back in line with the calibration after you use the normal mouse. The mix above uses relative moves for normal use and an absolute move only to get back in line.

**Drift.** The gyro drifts slowly sideways (no compass on the board). The device corrects its gyro offset automatically whenever your head is completely still, but after a long session the center can still be off by a few degrees. To fix it: open the calibration page, connect, look at the center of the screen and click **Recenter**. The blue LED blinks once.

**What calibration learns from you.**
- **Your edges.** For each of left, right, top and bottom: the head angle you used for that edge, averaged over your 3 rounds. Each side gets its own value, so if you turn 12° to the left and 15° to the right, both are kept. Turning your head that far puts the cursor on that edge.
- **Your curve between center and edge.** From the circle and the sweeps: how the cursor should speed up toward the edges so your smooth movement gives smooth cursor movement (the `dist` value in the formula above).
- **Your stillness.** From every dot you held: how much your head shakes when you think you are holding still. The deadzone is set just above that, so holding still doesn't move the cursor. The head speed that counts as "moving" and the turn needed to restart after a pause are set from it too.
- **Your smooth movement.** From the circle and sweeps: your speed, the shake on top of the movement, and your reaction lag. The smoothing is set to the value that removes the most shake while adding the least delay for you.

The result screen shows all of these numbers, and you can change each one under Settings. For future sensitivity rules, `shapeAngles()` in the firmware is an empty function and `params.spare` is one saved number that nothing uses yet.

## Parts

| Part | Notes |
|---|---|
| Seeed XIAO nRF52840 **Sense** (102010469) | Has the BLE chip, the LSM6DS3TR-C IMU and a LiPo charger on the board |
| 3.7 V LiPo, 40 mAh (SparkFun PRT-13852) | Must have a protection circuit. See the charge current note below |
| Small slide switch | On/off switch in the battery + wire. Optional while you test on USB |
| 30 AWG wire, Kapton tape | |

**You can test without the battery and without the switch.** The board runs from the USB-C cable. Unplugging the cable turns it off.

**Charge current:** the XIAO charges at 50 mA, and that can't be set any lower. 50 mA is 1.25× the capacity of a 40 mAh cell, and many small cells list 1× (40 mA) as their maximum. Check the cell's datasheet. If it says 40 mA max, use a cell of 50 mAh or more instead. One option is the Adafruit 1570 (100 mAh, 31 × 11.5 × 3.8 mm), but it makes the case about 10 mm longer. Do **not** pull P0.13 low, because that raises the charge current to 100 mA.

## Wiring

```
Battery red   (+) -> switch -> BAT+ pad on the underside of the XIAO
Battery black (-) ->           BAT- pad on the underside of the XIAO
```

1. Put a layer of Kapton tape on the underside of the XIAO before the battery goes under it.
2. Solder the battery last. Unplug USB first, and never let the two battery wires touch each other.
3. With the switch off, the battery is disconnected, so it does not charge from USB. Turn the switch on while it is plugged in to charge it.

## Step 1: Put the firmware on the chip

You do this once, and again whenever the firmware changes.

1. Download and install **Arduino IDE 2** from https://www.arduino.cc/en/software.
2. Open Arduino IDE. Go to **File > Preferences** (on macOS: **Arduino IDE > Settings**). In **Additional boards manager URLs**, paste:
   `https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json`
   Click OK.
3. Click the **Boards Manager** icon on the left side (the second icon), search for **seeed nrf52**, and install **"Seeed nRF52 Boards"**. Do not install "Seeed nRF52 mbed-enabled Boards", because it doesn't include the Bluetooth library this sketch uses.
4. Click the **Library Manager** icon (the third icon), search for **LSM6DS3**, and install **"Seeed Arduino LSM6DS3"**.
5. Get the files onto your computer (download them from this project, or from your GitHub repo with **Code > Download ZIP** and unzip). Then **File > Open** and pick `firmware/HeadMouse/HeadMouse.ino`. The folder must stay named `HeadMouse`, the same as the file.
6. Go to **Tools > Board > Seeed nRF52 Boards** and pick **Seeed XIAO nRF52840 Sense**.
7. Click the **checkmark** button (Verify). It should end with "Done compiling". If it shows an error, copy the red text and send it to me.
8. Plug the XIAO into the computer with a USB-C cable. The cable must carry data; some charging-only cables don't.
9. Go to **Tools > Port** and pick the new port that appeared (Windows: a `COM` number; macOS: `/dev/cu.usbmodem...`). If you're not sure which one, unplug the board, look at the list, plug it back in, and pick the one that was added.
10. Click the **arrow** button (Upload). It ends with "Device programmed" or similar.
    - If the upload doesn't start, quickly double-press the tiny reset button on the board. It shows up as a USB drive. Pick the port again in step 9 and upload again.

With arduino-cli on Linux (after installing the board package and library), this one command builds and uploads:

```
arduino-cli compile --upload -b Seeeduino:nrf52:xiaonRF52840Sense -p /dev/ttyACM0 firmware/HeadMouse
```

When the board starts, the blue LED turns on for a moment and then goes off. It is now advertising as **HeadMouse**.

## Firmware updates over Bluetooth (after the case is closed)

From firmware 2.2 on, the glasses accept firmware updates over Bluetooth, so you don't need the USB port once it is in the case. The web page shows "Firmware update available" when the glasses have an older version than the page knows about.

The first update to 2.2 or later has to go over USB. After that:

1. Build the update file on the computer:
   ```
   arduino-cli compile -b Seeeduino:nrf52:xiaonRF52840Sense --output-dir build firmware/HeadMouse
   ```
   This makes `build/HeadMouse.ino.zip`.
2. Copy that `.zip` to your phone.
3. Install **nRF Connect for Mobile** (Android or iPhone, free, by Nordic Semiconductor).
4. On the web page, connect and click **Turn on Bluetooth update mode**. The glasses restart with the update service on, for that one start only (so nobody else can send firmware at other times).
5. In the app, scan, connect to **HeadMouse**, tap **DFU**, and pick the `.zip`. It takes about a minute. The glasses restart with the new firmware and keep their calibration.

Updating straight from the web page is planned for later.

## Pairing PIN (protection against strangers)

- The PIN is **off** by default. Turn it on (and pick the 6 digits) on the web page under **Pairing PIN and updates**. After that, a computer has to type the PIN once when it pairs. After turning it on, remove HeadMouse from your Bluetooth settings and pair again with the PIN.
- With the PIN on, a computer that didn't pair with the PIN can't read or change the settings or calibration. Firmware updates over Bluetooth are only possible during the one start after you click **Turn on Bluetooth update mode** on the page.
- What it does not stop: a nearby device can still see that HeadMouse exists. A device that pairs without typing a PIN (one with no keyboard or screen) might still receive the mouse movements, but it can't change anything. If you lose track of who is paired, click **Forget all paired computers**.
- **Forgot the PIN?** Plug the glasses into the computer with USB and run `arduino-cli monitor -p /dev/ttyACM0 -c baudrate=115200`. Type `resetpin` and press Enter. The PIN is turned off and all pairings are forgotten. This only works over the cable. Use the same steps if the glasses won't stay connected after turning the PIN on. I haven't tested this update path on your board yet; if step 4 fails, the USB method still works.

## Step 2: Pair it as a mouse

1. Open your computer's Bluetooth settings.
   - Windows: **Settings > Bluetooth & devices > Add device > Bluetooth**.
   - macOS: **System Settings > Bluetooth**, then click **Connect** next to HeadMouse.
2. Pick **HeadMouse**. It shows up as a mouse. (No PIN is needed unless you turned the PIN on from the web page.)
   - Linux with `bluetoothctl`: `bluetoothctl remove <address>` for an old entry, then `bluetoothctl scan on`, and when HeadMouse shows up: `bluetoothctl pair <address>`, `bluetoothctl trust <address>`, `bluetoothctl connect <address>`.
3. If you paired an older HeadMouse firmware before, **remove the device first and pair again**. The new firmware has a different mouse layout, and the computer remembers the old one.
4. Turn off pointer acceleration, because the device already does its own math:
   - Windows: **Settings > Bluetooth & devices > Mouse > Additional mouse settings > Pointer Options**, uncheck **Enhance pointer precision**.
   - macOS: **System Settings > Mouse > Advanced**, turn off **Pointer acceleration**.
   - Linux GNOME: **Settings > Mouse & Touchpad**, turn off **Mouse Acceleration**.
   - Linux KDE: **System Settings > Mouse**, set **Acceleration profile** to **Flat**.

## Step 3: Put the calibration page on GitHub Pages

GitHub Pages hosts the page for free at an address like `https://your-name.github.io/headmouse/web/`. You bookmark that and open it whenever you want to calibrate.

1. Make a free account at https://github.com if you don't have one.
2. Click the **+** at the top right, then **New repository**.
   - Repository name: `headmouse` (any name works; it becomes part of the address).
   - Choose **Public**. Free GitHub Pages only works on public repositories.
   - Click **Create repository**.
3. On the new, empty repository page, click the link **uploading an existing file**.
4. Drag the **contents** of the `head-mouse` folder into the browser window: the `web`, `firmware` and `case` folders and `README.md`. Wait until all files are listed (`web` must have `index.html`, `app.js`, `fit.js`, `style.css`).
5. Scroll down and click **Commit changes**.
6. Click **Settings** (top of the repository page), then **Pages** in the left menu.
7. Under **Build and deployment > Source**, pick **Deploy from a branch**. Under **Branch**, pick **main** and **/ (root)**, then click **Save**.
8. Wait 1 to 2 minutes and refresh the Settings > Pages screen. It shows "Your site is live at `https://your-name.github.io/headmouse/`".
9. Your calibration page is that address plus `web/`, for example `https://your-name.github.io/headmouse/web/`. Open it in **Chrome or Edge** and bookmark it.

To update the page later: open the repository, go into the `web` folder, click **Add file > Upload files**, drag the new files in, and click **Commit changes**. The live page updates within a couple of minutes.

## Step 4: Calibrate

1. Open the page in Chrome or Edge. (Firefox and Safari don't support Bluetooth from web pages.)
2. Click **Connect** and pick **HeadMouse** in the list. The page shows "Connected" and the firmware version.
   - Optional: click **Start sensor check** and turn your head left and right. One of the gyro numbers must change a lot. If none does, tell me.
   - If HeadMouse isn't in the list, check that the board is powered and that no other browser tab is connected to it.
3. Click **Begin calibration**. The page goes full screen. Keep your hand off the mouse.
   - A short cursor test runs first. It measures how far the cursor moves per mouse step and checks whether the computer accepts absolute moves.
   - Look at the dot and hold still for a few seconds (this also measures the gyro offset).
   - Turn your head so your nose points at the center, left edge, right edge, top edge and bottom edge. This repeats 3 times. Turn your head, not just your eyes.
   - Follow the dot around a circle once, left to right twice, and top to bottom twice.
   - Press **Esc** to stop at any time.
4. The result screen shows what it learned from you (edges, stillness, smoothness), the error in pixels and a plot. Grey is where the dot was, blue is where your head pointed with the new calibration. Under 60 px is good.
5. Click **Try it** to see a ring follow your head live. Press Esc to stop.
6. Click **Save to device**. Look at the center dot for 2 seconds while it saves. The green LED blinks once when it is written to flash.

The calibration stays on the device through power-off. Nothing has to run on the computer after that.

**Screen notes.** Calibrate on the screen you use it on. With more than one monitor, the absolute "snap back" move goes to the main monitor; if that is wrong for you, untick **Snap back with an absolute move** in Settings. Edge re-sync still works.

## BLE protocol (firmware v2)

| What | UUID | Access | Content |
|---|---|---|---|
| Settings service | `6e400200-8a3c-4f2b-9d4e-48b1c0a1f001` | | |
| Control | `6e400201-…` | write, 1–8 bytes | `01` start calibrate mode (stream on, head pointer paused), `02` stop, `03` save to flash, `04` reset to defaults (in RAM), `05` measure gyro offset (1 s), `06` recenter, `07 dx dy n` send n relative moves, `08 xL xH yL yH` one absolute move (0–32767), `09` restart with Bluetooth update mode on for one start, `0A` + 6 ASCII digits set PIN (restarts), `0B` forget all pairings (restarts). Every settings characteristic needs a paired link (PIN) |
| Stream | `6e400202-…` | notify, 16 bytes | uint16 time ms, int16 qw, qx, qy, qz (×32767), int16 gyro x, y, z (0.1 °/s). Only in calibrate mode, 100 Hz |
| Params | `6e400203-…` | read/write, 92 bytes | `struct Params` in the firmware (same layout in `web/app.js`) |
| Status | `6e400204-…` | read/notify, 6 bytes | mode, flags, last save result (1 ok, 2 failed), gyro-offset counter, firmware major, minor |

The HID mouse has two reports: report 1 is a normal relative mouse, report 2 is an absolute pointer used only for "snap back". The device also has the Battery Service, the Device Information service, and the Nordic DFU service for Bluetooth firmware updates (only in update mode).

## Case

1. Install OpenSCAD.
2. Open `case/headmouse_case.scad`.
3. Measure your battery with calipers and enter its size in `bat_l`, `bat_w` and `bat_t`.
4. Measure your glasses temple arm and enter `temple_t` (its thickness) and `temple_h` (its height).
5. Set `PART` to `"test_clip"` and print 2–3 copies, each with `temple_t` changed by ±0.2 mm, so you can find the clip fit first.
6. Then print the `"box"` and the `"lid"`.

With the default sizes, the outside of the box is about 23 × 20 × 11 mm (about 5 cm³). The clip adds to that. The lid presses in. Add a drop of glue if it's loose.

## Power numbers (estimates, measure on the real build)

- Moving: about 3–6 mA. Still for more than 10 s: lower than that, because the IMU is read at 25 Hz instead of 100 Hz.
- 40 mAh ÷ 6 mA is about 6.5 h on a new cell.
- Off: the switch disconnects the battery, so nothing is drawn.
