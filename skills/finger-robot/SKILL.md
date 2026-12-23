---
name: finger-robot
description: Operate the finger-robot ESP32-S3 rig (FNK0085 camera, SG90 Touch ID presser, native USB-OTG HID keyboard and absolute mouse) via firmware/rigctl.py over USB-UART or BLE for cold boot, macOS Startup Options / 1TR recovery, FileVault/LUKS unlock, and BIOS/UEFI.
---

# finger-robot

Controls a laptop from cold boot with one Freenove ESP32-S3-WROOM CAM (`FNK0085`) board: captures screen frames, presses the power or Touch ID button with an SG90 servo, and sends native USB HID keyboard, absolute mouse, and media events with no target software.

## Hardware overview

| Subsystem | Hardware / pin | Behavior and specs |
|---|---|---|
| MCU board | Freenove ESP32-S3-WROOM CAM (`FNK0085`) | ESP32-S3R8, 8 MB Flash, 8 MB OPI PSRAM |
| Screen camera | CSI (`esp_camera`, XCLK `GPIO 15` on `LEDC_TIMER_0`) | Auto-detects GC0308 (`640×480` RGB565 to SW JPEG `q=85`) or OV2640/OV3660 (up to `1600×1200` HW JPEG); drops 2 warmup frames per `snap` |
| Presser servo | SG90 9 g on `GPIO 14` | Hardware MCPWM at 1 MHz (`20,000 µs` / 50 Hz); `550–2450 µs` (`550 µs` rest, `2100 µs` default press), `<= 22 µs / 20 ms` ramp, `15 s` watchdog, detached at rest |
| Control port | `UART` USB-C (WCH CH343, `GPIO 43/44`, `Serial0`) | `115200` baud command link and 5 V power from host or wall brick |
| Target HID port | `OTG` USB-C (GPIO `19/20`, TinyUSB) | `USBHIDKeyboard`, `USBHIDAbsoluteMouse` (`0..32767`), and `USBHIDConsumerControl` only (no CDC or storage) |
| Wireless link | BLE Nordic UART (`"finger-robot"`) | Fallback wireless transport (`ENABLE_BLE=1` default; disable via `--no-ble` / `ENABLE_BLE=0`) |

MCPWM on `GPIO 14`: `esp_camera` locks `LEDC_TIMER_0` for 20 MHz XCLK and shares the global LEDC clock on ESP32-S3, while critical-section bit-banging starves TinyUSB 1 ms SOF interrupts. Hardware MCPWM avoids both.

## Wiring & connection table

Hold the `FNK0085` pin side toward you with USB-C ports at the bottom (mirrored from the front pinout drawing). Unplug both USB-C cables (`UART` and `OTG`) before wiring.

| Connection | From | To (`FNK0085`) | Notes |
|---|---|---|---|
| Servo ground | SG90 Brown (darkest) | `GND`, bottom-left pin (`GPIO 43…GPIO 19` row) | Left header column facing pins |
| Servo power | SG90 Red (middle) | `5V`, bottom-right pin (`3V3…GPIO 14` row) | Right header column facing pins (never `3V3`) |
| Servo signal | SG90 Orange (lightest) | `GPIO 14`, 2nd pin from bottom-right (above `5V`) | MCPWM only during moves and presses |
| Controller + power | Host Mac/Linux or wall brick | `UART`, Left USB-C port (WCH CH343) | Continuous 5 V when target is off; `rigctl.py` serial |
| Target HID | Target laptop USB-C / Thunderbolt | `OTG`, Right USB-C port (native USB-OTG) | Keyboard, absolute pointer, and media reports |

### VBUS safety check & wall-brick BLE fallback

1. Keep `UART` powered because target laptop USB-C ports output `0 V` when off and often drop briefly on reboot.
2. Check with a multimeter or schematic for backfeed diodes between `UART` VBUS and `OTG` VBUS; if combining powered hosts backfeeds or causes USB over-current warnings, put a data-only (VBUS-blocking) USB-C adapter on `OTG`.
3. If the host USB port sags or drops during servo inrush, power `UART` from a `5 V / 2 A+` USB-A-to-C wall brick (add a `470 µF` electrolytic capacitor across `5V`/`GND` if needed) and pass `--ble` (with `--with bleak`).

## Quick setup

```bash
# 1. Flash firmware (add --no-ble in shared spaces; --port or FINGER_ROBOT_PORT overrides auto-detect)
./firmware/flash.sh
# ./firmware/flash.sh --compile-only
# ./firmware/flash.sh --port /dev/cu.usbmodem<ID> --no-ble

# 2. Define a bash/zsh rig() wrapper with an absolute path so it works from any directory
export FINGER_ROBOT_DIR="/path/to/finger-robot"   # Or "$(pwd)" when inside the cloned repo
rig() {
  uv run --with pyserial python3 "$FINGER_ROBOT_DIR/firmware/rigctl.py" "$@"
}
# For wireless --ble fallback, add --with bleak:
# rig() { uv run --with pyserial --with bleak python3 "$FINGER_ROBOT_DIR/firmware/rigctl.py" "$@"; }

# 3. Optional overrides (rigctl.py tries serial first, then BLE)
export FINGER_ROBOT_PORT="/dev/cu.usbmodem<ID>"   # Linux: /dev/ttyACM0 or /dev/ttyUSB0
export FINGER_ROBOT_SCREEN="1512x982"             # Target logical screen WxH for pixel coords

# 4. Verify board, camera, and target HID readiness
rig status
rig hid status                      # usb_ready=0 when target laptop is off
rig snap --out /tmp/screen.jpg

# 5. Calibrate servo off-laptop before mounting over Touch ID / power
rig rest                            # Home to 550 us and detach
rig move 900                        # Small step; check direction and clearance
rig move 1400                       # Step further until stroke matches button travel
rig rest                            # Return to 550 us home pose
rig press --ms 300 --us <calibrated> # Short off-laptop test press at calibrated pulse width
```

## Command reference (`firmware/rigctl.py`)

### Global flags & environment

| Flag / env | Default | Purpose |
|---|---|---|
| `--port <dev>` / `FINGER_ROBOT_PORT` | Auto-detect (`cu.usbmodem*`, `cu.wchusbserial*`, `cu.usbserial*`, `ttyACM*`, `ttyUSB*`) | Override auto-detected USB-UART device |
| `--ble` | Auto-fallback if no serial port responds | Force BLE Nordic UART transport |
| `--ble-name <name>` / `FINGER_ROBOT_BLE_NAME` | `finger-robot` | BLE device name |
| `--ble-timeout <sec>` | `12.0` | BLE scan and connect timeout (s), each; a failed connection is retried once |
| `--screen <WxH>` / `FINGER_ROBOT_SCREEN` | Unset (`0.0..1.0` only) | Screen `WxH` for pixel coords `> 1` (also per `hid` pointer command) |

### Camera & status

| Command | Action |
|---|---|
| `status` | Print `fw`, camera, flip, servo defaults, USB HID readiness, and BLE state |
| `snap --out <path>` | Save one JPEG after 2 warmup frames (e.g. `snap --out /tmp/screen.jpg`) |
| `flip` | Toggle `vflip` + `hmirror` |
| `exposure [--auto] [--aec <0..1200>] [--gain <0..30>]` | Set manual exposure (`0..1200`) and/or gain (`0..30`), or `--auto` |

### Servo & power button

| Command | Action |
|---|---|
| `press --ms <100..15000> [--us 2100] [--rest-us 550] [--yes]` | Ramp rest to press, hold `ms`, return to rest, detach (`--us`/`--rest-us` `550..2450`) |
| `press --ms 10500 --yes` | Long hold for Startup Options / 1TR; reached it with `10500` on an M3 MacBook Air and `11000` (at `--us 2100`) on a 14-inch M1 Max (`--yes` required `> 2000 ms`; `15000 ms` max) |
| `move <us>` | Move to pulse width (`550..2450`), settle, and detach |
| `rest` | Abort stroke (`R`), return to `550 µs`, and detach |

### USB HID keyboard & mouse (`hid`)

| Command | Action |
|---|---|
| `hid status` | Check `usb_ready=0\|1` without blocking; when it is `0`, `suspended`, `wake` (host allows remote wakeup), and `busy` (host has not collected the last report) say why |
| `hid type <text...>` | Type literal text (joins args with spaces; supports `\n`, `\t`, `\\`) |
| `hid type --stdin` | Type text read from stdin, or from a hidden prompt on a terminal; never prints it and drops one trailing newline. Use this for passwords: command arguments show up in the process list and shell history |
| `hid key <combos...>` | Tap keys or chords (`enter`, `tab`, `esc`, `left`, `right`, `up`, `down`, `backspace`, `delete`, `f1`..`f12`, `cmd+space`, `ctrl+alt+del`, `shift+tab`) |
| `hid keydown <combo>` / `hid keyup <combo>` | Press or release a key or chord |
| `hid hold <combo> [--ms 1000]` | Hold key or chord for `ms` (`10..15000`, default `1000`), then release |
| `hid move <x> <y> [--screen WxH]` | Move pointer (`0.0..1.0` normalized, or pixels `> 1` with `--screen` / `FINGER_ROBOT_SCREEN`) |
| `hid click [btn] [x y] [--screen WxH]` | Click `left\|right\|middle\|back\|forward` (default `left`), optionally at `(x, y)` |
| `hid dblclick [btn] [x y] [--screen WxH]` | Double-click `btn` at current or `(x, y)` position |
| `hid mousedown [btn] [x y] [--screen WxH]` | Press and hold `btn` at current or `(x, y)` position |
| `hid mouseup [btn] [x y] [--screen WxH]` | Release `btn` at current or `(x, y)` position |
| `hid drag <x1> <y1> <x2> <y2> [--steps 20] [--screen WxH]` | Drag left button from `(x1, y1)` to `(x2, y2)` over `--steps` (`1..200`) |
| `hid scroll <delta>` | Scroll relative delta (`+` up, `-` down) |
| `hid media <name>` | Send media event (`volup\|voldown\|mute\|play\|next\|prev\|brightup\|brightdown`) |
| `hid release` | Release all held keyboard keys and mouse buttons |
| `hid reset` | Detach and re-attach the USB keyboard and mouse, dropping any stuck report (`ERR usb_no_host` if no host answers within `3 s`) |

## Mandatory safety gates

1. Verify the target is off before holding Touch ID (`--ms > 2000`): sleeping laptops also show a black screen, so confirm `snap` is dark, SSH/ping times out, and `hid status` reports `usb_ready=0` if previously active.
2. Calibrate servo endpoints up from `550 µs` (`550–2450 µs`) instead of assuming `2100 µs`: start at `rest`, step with `move <us>` off-laptop, confirm Touch ID actuation and rest clearance, and use PETG `leaf_shoe` for powered presses (PLA is for unpowered fit checks only).
3. Respect the `15 s` watchdog and `--yes` gate: holds `> 2000 ms` require `--yes`, and firmware caps holds at `15000 ms` before returning to `550 µs`. Keep `rest` ready during long holds, or lift the rig or unplug `UART` if it binds.
4. Never stream video while moving the servo; take `snap` frames before and after `press` or `move` so camera traffic and SG90 inrush never overlap.
5. Sending any key, click, or move wakes a suspended target if it allows remote wakeup, so do not use HID input to test whether a Mac is off. Run `hid release` after errors or aborts to clear held modifiers (`cmd`, `shift`, `ctrl`, `opt`) or mouse buttons.
6. Flash `./firmware/flash.sh --no-ble` (`ENABLE_BLE=0`) in shared spaces because default BLE (`"finger-robot"`) accepts unpaired connections.
7. Remove the rig before closing the laptop lid so you do not damage the display.

## macOS Startup Options & 1TR recovery

- Poll `rig hid status` until `usb_ready=1` before sending input (`usb_ready=0` is expected when off and during pre-xHCI boot).
- `hid move` and `hid click` treat values `<= 1.0` as normalized coordinates (`0.0, 0.0` top-left to `1.0, 1.0` bottom-right), independent of Startup Options or Recovery scaling.
- Run `rig snap --out /tmp/screen.jpg` after every press, key, or click and inspect it before sending the next command.

### Step-by-step runbook

1. Pass Safety Gate 1 and hold Touch ID for Startup Options:
   ```bash
   rig snap --out /tmp/screen.jpg      # Confirm dark screen; also confirm SSH/ping fails
   rig press --ms 10500 --yes          # Cold hold (~10.5 s; use 11000 on a 14-inch M1 Max), then ramps back to 550 us
   sleep 5                             # Wait for Startup Options to render
   ```
2. Inspect Startup Options and wait for USB HID:
   ```bash
   rig exposure --aec 600 --gain 4     # Optional: helps legibility on dark boot screens
   rig snap --out /tmp/screen.jpg      # Verify boot picker icons appear
   rig hid status                      # Must report usb_ready=1 before sending input
   ```
3. Highlight the target OS volume or `Options`, verify, then open it:
   ```bash
   rig hid key right                   # Or rig hid click left <x> <y> from snap
   rig snap --out /tmp/screen.jpg      # Verify target volume or Options is highlighted
   rig hid key enter                   # Open highlighted item
   rig snap --out /tmp/screen.jpg      # Verify Recovery / OS boot or confirmation prompt
   ```
   If `[Startup Disk...] [macOS Recovery]` appears, verify selection with `snap`, then run `rig hid key enter` or click `macOS Recovery` and `snap` again.
4. Authenticate 1TR Recovery (`<TARGET_USER>` and its password). Pipe the password from your password manager, or run `rig hid type --stdin` in a terminal for a hidden prompt, and use `UART` for this step: BLE is unpaired and unencrypted.
   ```bash
   # On the user picker screen (enter alone may not advance):
   rig hid click left 0.48 0.44        # 1) Click <TARGET_USER> card (verify coords via snap)
   rig snap --out /tmp/screen.jpg      # 2) Confirm <TARGET_USER> is selected
   rig hid click left 0.53 0.68        # 3) Click Next button (verify coords via snap)
   rig snap --out /tmp/screen.jpg      # 4) Confirm password prompt is visible and focused
   <secret command> | rig hid type --stdin  # 5) Type password without pressing enter yet
   rig snap --out /tmp/screen.jpg      # 6) Confirm password characters entered
   rig hid key enter                   # 7) Submit password
   rig snap --out /tmp/screen.jpg      # 8) Verify Recovery desktop / Utilities / Terminal
   ```
5. Drive Recovery, Terminal, or OS setup:
   - Check `rig snap --out /tmp/screen.jpg` after each action.
   - Run `rig hid key cmd+plus` in Recovery Terminal to enlarge text for `snap` reading.
   - If Keyboard Setup Assistant opens on first HID attach, check `snap` and dismiss with `rig hid key esc` or `rig hid click`.
   - Finish with `rig hid release` and `rig rest`.

## Calibration & troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| No serial port detected (`cu.usbmodem*`, `cu.wchusbserial*`, `ttyACM*`, `ttyUSB*`) | Charge-only cable, plugged into `OTG` instead of `UART`, or `5V`/`GND` servo short | Plug a data USB-C cable into `UART` (Left port), check board power LED, unplug servo and inspect `5V`/`GND` |
| `hid status` shows `usb_ready=0` or `ERR usb_not_ready` | `usb_mounted=0`: no host has enumerated the board (off, pre-xHCI boot, bad cable). `suspended=1`: target asleep, off, or unplugged (the board has no VBUS sensing, so it cannot tell). `busy=1`: target stopped reading reports | Power/wake target and check `OTG` cable seating. If the target is up, run `hid reset`, then `hid status`. On `ERR usb_no_host`, replug `OTG`, or power cycle the board (both cables). If the target still doesn't see it, 5 V from `UART` may be reaching `OTG`: unplug `UART`, let the target attach, then plug `UART` back in, or use a VBUS-blocking adapter on `OTG` |
| `BLE connection ... failed twice` although the device was found | Bluetooth adapter or stack on the controlling computer (seen on one Linux laptop at `-50 dBm`, while another connected) | Raise `--ble-timeout`, use another computer, or control over `UART` |
| macOS shows Keyboard Setup Assistant | First HID attach for this VID/PID | Check `snap`, close with `hid key esc` or click its close button |
| `snap` image is dark, blown out, or upside down | Auto-exposure fighting dark 1TR screen, or inverted mount | Run `exposure --aec 600 --gain 4` (or `exposure --auto` in bright rooms) and `flip` |
| `snap` shows the keyboard and only the bottom of the screen | Camera aims too low: module leaning on its ribbon, holder not down on the `cam_base` socket floors, or too little tilt (the sockets are fixed at 5°) | See "Aim the camera" below |
| Servo buzzes, stalls, or misses Touch ID click | Wrong `--us`, misaligned X/Y ticks, or soft PLA spring | Set mechanical baseline (`X 0` / `Y +3`), use PETG `leaf_shoe`, calibrate up from `550` with `move <us>` |
| ESP32 resets or serial drops during `press` | Weak cable or host port current limit during SG90 inrush | Use a short rated USB-A-to-C cable, or power `UART` with a `5 V / 2 A+` wall brick + `--ble` (and optional `470 µF` cap across `5V`/`GND`) |
| `press --ms >2000` rejected by CLI | Long-hold safety interlock | Confirm target is off (Safety Gate 1) and pass `--yes` |

### Aim the camera

Aim it before you need it: open the lid to its working angle, show a bright full-screen window, and `snap` after each change until all four display corners are in frame.

1. Check that the camera module sits flat and parallel to the board, and that the holder is all the way down on the 5° socket floors.
2. Center the base on the display. Move it away from the laptop to fit more of the screen.
3. If the top is still cut off, put a firm shim under the laptop-side edge of `cam_base`. The base is 125 mm deep, so each 10 mm of shim adds about 4.6° of upward tilt. Check that the rig does not tip and that the cables do not pull on it.

The printed parts have no tilt adjustment beyond the fixed 5°.

## Legacy dual-MCU rigs

On an earlier dual-MCU rig (Freenove ESP32-S3 for camera/servo paired with a `nice!nano` BLE HID dongle), camera and servo commands (`status`, `snap`, `flip`, `exposure`, `press`, `move`, `rest`) stay identical and only `rigctl.py hid ...` moves to the `nice!nano` bridge CLI.
