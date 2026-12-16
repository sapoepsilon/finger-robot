---
name: finger-robot
description: Operate the finger-robot ESP32-S3 remote boot rig (Freenove ESP32-S3-WROOM CAM FNK0085 + SG90 Touch ID presser + native USB-OTG HID keyboard and absolute mouse) via firmware/rigctl.py over USB-UART or BLE for cold boot, macOS Startup Options / 1TR recovery, FileVault/LUKS unlock, and BIOS/UEFI automation.
---

# finger-robot

Single-MCU physical computer-use rig for laptops: captures live screen frames, physically presses/holds the power or Touch ID button, and injects native USB HID keyboard, absolute mouse, and media events into a target machine with zero target-side software.

## Hardware Overview

| Subsystem | Hardware / Pin | Technical Spec & Firmware Behavior |
|---|---|---|
| **MCU Board** | Freenove ESP32-S3-WROOM CAM (`FNK0085`) | ESP32-S3R8, 8 MB Flash, 8 MB OPI PSRAM |
| **Screen Camera** | CSI camera (`esp_camera`, XCLK `GPIO 15` on `LEDC_TIMER_0`) | Auto-detects sensor: GC0308 (`640×480` RGB565 → SW JPEG `q=85`) or OV2640/OV3660 (up to `1600×1200` HW JPEG); discards 2 warmup frames per `snap` |
| **Presser Servo** | SG90 9 g micro servo on **`GPIO 14`** | Hardware **MCPWM** at 1 MHz (`20,000 µs` / 50 Hz); `550–2450 µs` bounds (`550 µs` rest, `2100 µs` default press), ramped `<= 22 µs / 20 ms`, `15 s` watchdog, detached at rest |
| **Control Port** | **`UART`** USB-C (WCH CH343, `GPIO 43/44`, `Serial0`) | `115200` baud serial command link + 5 V power input from controller host or wall brick |
| **Target HID Port** | **`OTG`** USB-C (native USB `GPIO 19/20`, TinyUSB) | Exposes composite `USBHIDKeyboard`, `USBHIDAbsoluteMouse` (`0..32767`), and `USBHIDConsumerControl` only (no CDC/storage) |
| **Wireless Link** | Optional BLE Nordic UART Service (`"finger-robot"`) | Fallback wireless control (`ENABLE_BLE=1` default; disable with `--no-ble` / `ENABLE_BLE=0`) |

> **Why MCPWM on `GPIO 14`?** `esp_camera` locks `LEDC_TIMER_0` for 20 MHz XCLK and shares the global LEDC clock source on ESP32-S3, while critical-section GPIO bit-banging starves TinyUSB 1 ms SOF interrupts. Hardware MCPWM runs independently of both LEDC and interrupts.

## Wiring & Connection Table

When viewing the **pin/header side** of the Freenove `FNK0085` with the **USB-C ports at the bottom** (mirrored from the front/shield-side pinout drawing). **Unplug both USB-C cables (`UART` and `OTG`) before wiring:**

| Connection | From | To (`FNK0085` Label / Position) | Notes |
|---|---|---|---|
| **Servo Ground** | SG90 **Brown** (darkest) | **`GND`** — **bottom-left pin** (`GPIO 43…GPIO 19` row) | Left header column facing pins |
| **Servo Power** | SG90 **Red** (middle) | **`5V`** — **bottom-right pin** (`3V3…GPIO 14` row) | Right header column facing pins (**never `3V3`**) |
| **Servo Signal** | SG90 **Orange** (lightest) | **`GPIO 14`** — **2nd pin from bottom-right**, directly above `5V` | Driven by hardware MCPWM only during moves/presses |
| **Controller + Power** | Controller Mac/Linux (or wall brick) | **`UART`** — **Left USB-C port** (WCH CH343) | Supplies continuous 5 V while target is off; carries `rigctl.py` serial |
| **Target HID** | Target laptop USB-C / Thunderbolt port | **`OTG`** — **Right USB-C port** (Native USB-OTG) | Carries USB keyboard, absolute pointer, and consumer media reports |

### VBUS Safety Check & Wall-Brick + BLE Fallback

1. **Keep `UART` continuously powered:** Target laptop USB-C ports output `0 V` when shut down and often drop power briefly during reboots.
2. **Check VBUS isolation before combining powered hosts:** Verify with a multimeter or board schematic whether your `FNK0085` revision has backfeed protection diodes between `UART` VBUS and `OTG` VBUS. If connecting `UART` (controller/brick) and `OTG` (powered target) simultaneously causes voltage backfeed or host USB over-current warnings, insert a USB-C data-only (VBUS-blocking) adapter on the `OTG` cable.
3. **Wall-brick + BLE fallback:** If the controller host's USB port sags or disconnects during servo inrush, plug `UART` into a dedicated **`5 V / 2 A+` USB-A-to-C wall brick** (add a `470 µF` electrolytic capacitor across `5V`/`GND` if needed) and drive the rig wirelessly with `--ble` (requires `--with bleak`).

## Quick Setup

```bash
# 1. Flash unified firmware (add --no-ble in shared spaces; --port or FINGER_ROBOT_PORT overrides auto-detect)
./firmware/flash.sh
# ./firmware/flash.sh --compile-only
# ./firmware/flash.sh --port /dev/cu.usbmodem<ID> --no-ble

# 2. Define a bash/zsh-compatible rig() wrapper using an absolute path so it works from any directory
export FINGER_ROBOT_DIR="/path/to/finger-robot"   # Or "$(pwd)" when inside the cloned repo
rig() {
  uv run --with pyserial python3 "$FINGER_ROBOT_DIR/firmware/rigctl.py" "$@"
}
# For wireless --ble fallback, add --with bleak:
# rig() { uv run --with pyserial --with bleak python3 "$FINGER_ROBOT_DIR/firmware/rigctl.py" "$@"; }

# 3. Optional environment overrides (rigctl.py auto-detects serial port, else BLE)
export FINGER_ROBOT_PORT="/dev/cu.usbmodem<ID>"   # Linux: /dev/ttyACM0 or /dev/ttyUSB0
export FINGER_ROBOT_SCREEN="1512x982"          # Target logical screen WxH for pixel coords

# 4. Verify board, camera, and target HID readiness
rig status
rig hid status                      # usb_ready=0 is expected when target laptop is powered off
rig snap --out /tmp/screen.jpg

# 5. Safe off-laptop servo calibration BEFORE mounting on the laptop or running a full press
rig rest                            # Home to 550 us and detach
rig move 900                        # Small incremental step; check motion & clearance
rig move 1400                       # Step further until stroke matches button travel
rig rest                            # Return to 550 us home pose
rig press --ms 300 --us <calibrated> # Short off-laptop test press at your calibrated pulse width
```

## Command Reference (`firmware/rigctl.py`)

### Global Flags & Environment

| Flag / Env | Default | Purpose |
|---|---|---|
| `--port <dev>` / `FINGER_ROBOT_PORT` | Auto-detect (`cu.usbmodem*`, `cu.wchusbserial*`, `cu.usbserial*`, `ttyACM*`, `ttyUSB*`) | Force a specific USB-UART serial device |
| `--ble` | Auto-fallback if no serial port responds | Force wireless BLE Nordic UART Service transport |
| `--ble-name <name>` / `FINGER_ROBOT_BLE_NAME` | `finger-robot` | BLE advertised device name |
| `--ble-timeout <sec>` | `12.0` | BLE scan/connect timeout in seconds |
| `--screen <WxH>` / `FINGER_ROBOT_SCREEN` | Unset (normalized `0.0..1.0` only) | Target screen resolution `WxH` for pixel coordinates `> 1` (also accepted per `hid` pointer subcommand) |

### Camera & Status

| Command | Action |
|---|---|
| `status` | Print `fw`, camera/sensor status, flip state, servo rest/press defaults, USB HID readiness, BLE state |
| `snap --out <path>` | Capture one JPEG frame after discarding 2 warmup frames (e.g. `snap --out /tmp/screen.jpg`) |
| `flip` | Toggle `vflip` + `hmirror` orientation |
| `exposure [--auto] [--aec <0..1200>] [--gain <0..30>]` | Lock manual exposure (`0..1200`) and/or AGC gain (`0..30`) for dark boot screens, or restore auto with `--auto` |

### Servo / Power Button

| Command | Action |
|---|---|
| `press --ms <100..15000> [--us 2100] [--rest-us 550] [--yes]` | Smoothly ramp rest → press, hold `ms`, ramp back to rest, detach MCPWM (`--us`/`--rest-us` bounds `550..2450`) |
| `press --ms 10500 --yes` | Long hold for macOS Startup Options / 1TR (`--yes` required when `--ms > 2000`; `15000 ms` max) |
| `move <us>` | Direct move to pulse width (`550..2450`) for incremental calibration, settle, then detach |
| `rest` | Immediately abort any stroke (`R`), return to `550 µs` home pose, and detach MCPWM |

### USB HID Keyboard & Mouse (`hid`)

| Command | Action |
|---|---|
| `hid status` | Non-blocking check returning `usb_ready=0\|1` |
| `hid type <text...>` | Type literal text (joins args with spaces; supports `\n`, `\t`, `\\`) |
| `hid key <combos...>` | Tap one or more keys/combos (`enter`, `tab`, `esc`, `left`, `right`, `up`, `down`, `backspace`, `delete`, `f1`..`f12`, `cmd+space`, `ctrl+alt+del`, `shift+tab`) |
| `hid keydown <combo>` / `hid keyup <combo>` | Press or release a key/combo |
| `hid hold <combo> [--ms 1000]` | Hold key/combo for `ms` (`10..15000`, default `1000`) then release |
| `hid move <x> <y> [--screen WxH]` | Move absolute mouse (`0.0..1.0` normalized, or pixels `> 1` with `--screen` / `FINGER_ROBOT_SCREEN`) |
| `hid click [btn] [x y] [--screen WxH]` | Click `left\|right\|middle\|back\|forward` (default `left`), optionally moving to `(x, y)` first |
| `hid dblclick [btn] [x y] [--screen WxH]` | Double-click `left\|right\|middle\|back\|forward` at current or specified coordinates |
| `hid mousedown [btn] [x y] [--screen WxH]` | Press and hold `left\|right\|middle\|back\|forward` at current or specified coordinates |
| `hid mouseup [btn] [x y] [--screen WxH]` | Release `left\|right\|middle\|back\|forward` at current or specified coordinates |
| `hid drag <x1> <y1> <x2> <y2> [--steps 20] [--screen WxH]` | Interpolated left-button drag from `(x1, y1)` to `(x2, y2)` (`--steps` `1..200`) |
| `hid scroll <delta>` | Relative scroll wheel (`+` up, `-` down) |
| `hid media <name>` | Send consumer media control (`volup\|voldown\|mute\|play\|next\|prev\|brightup\|brightdown`) |
| `hid release` | Release all held keyboard keys and mouse buttons |

## Mandatory Safety Gates

1. **Verify target is truly OFF before holding Touch ID (`--ms > 2000`):** A sleeping laptop also displays a black screen; holding Touch ID while awake or asleep forces an abrupt power-off. Confirm **both** `snap` shows a dark screen **and** SSH/ping to the target times out (and `hid status` shows `usb_ready=0` if previously active).
2. **Calibrate servo endpoints incrementally (`550–2450 µs`):** Never assume `2100 µs` fits a freshly assembled unit or different laptop. Start at `rest` (`550 µs`), step slowly with `move <us>` off-laptop or on a fixture, confirm clean actuation inside Touch ID and full rest clearance, and use a **PETG** `leaf_shoe` arm for powered presses (PLA is for unpowered fit checks only).
3. **Respect the `15 s` firmware watchdog & `--yes` gate:** Holds `> 2000 ms` require `--yes`; firmware hard-caps every hold at `15000 ms` and auto-returns to `550 µs`. Never leave long holds unattended; keep `rest` ready or lift the rig straight up / unplug `UART` if binding occurs.
4. **Never stream video during servo motion:** Take single-shot `snap` frames **before** and **after** `press`/`move` so camera traffic and SG90 inrush current never coincide.
5. **Run `hid release` after errors or aborts:** Clears any modifier (`cmd`, `shift`, `ctrl`, `opt`) or mouse button left pressed after an interrupted script.
6. **Disable BLE in shared offices (`ENABLE_BLE=0`):** Default BLE (`"finger-robot"`) accepts unauthenticated connections; flash with `./firmware/flash.sh --no-ble` outside isolated benches.
7. **Remove the rig before closing the laptop lid:** Closing the lid with the presser or camera mount installed can damage the display.

## Autonomous macOS Startup Options / 1TR Recovery Workflow

Key mechanics before starting:
- **`usb_ready=1` readiness:** Poll `rig hid status` until `usb_ready=1` before sending input; `usb_ready=0` is expected while powered down and during pre-xHCI early boot stages.
- **Normalized coordinates (`0.0..1.0`):** `hid move` / `hid click` treat values `<= 1.0` as normalized screen coordinates (`0.0, 0.0` top-left to `1.0, 1.0` bottom-right), independent of Startup Options or Recovery scaling.
- **Snap-after-every-step loop:** Run `rig snap --out /tmp/screen.jpg` after every press, key, or click and inspect the frame before sending the next command.

### Step-by-Step Runbook

1. **Pass Safety Gate 1 and trigger Startup Options:**
   ```bash
   rig snap --out /tmp/screen.jpg      # Confirm dark screen; also confirm SSH/ping fails
   rig press --ms 10500 --yes          # Cold hold (~10.5 s) -> ramps back to 550 us
   sleep 5                             # Wait for Startup Options to render before snapping
   ```
2. **Inspect Startup Options and confirm USB HID:**
   ```bash
   rig exposure --aec 600 --gain 4     # Optional: boosts legibility on dark boot screens
   rig snap --out /tmp/screen.jpg      # Verify boot picker icons are visible
   rig hid status                      # Must report usb_ready=1 before sending input
   ```
3. **Highlight target OS volume or `Options`, verify, then confirm:**
   ```bash
   rig hid key right                   # Or rig hid click left <x> <y> from snap
   rig snap --out /tmp/screen.jpg      # Verify desired volume or Options is highlighted
   rig hid key enter                   # Activate highlighted item
   rig snap --out /tmp/screen.jpg      # Verify Recovery / OS boot or confirmation prompt
   ```
   - *Note:* If a 1TR reinstall/confirmation prompt appears (`[Startup Disk...] [macOS Recovery]`), verify selection with `rig snap --out /tmp/screen.jpg`, then send `rig hid key enter` or click **macOS Recovery** and `snap` again.
4. **Authenticate 1TR Recovery (`<TARGET_USER>` / `<TARGET_PASS>`):**
   ```bash
   # On the user-picker screen (enter alone may not advance):
   rig hid click left 0.48 0.44        # 1) Click <TARGET_USER> card (verify coords via snap)
   rig snap --out /tmp/screen.jpg      # 2) Confirm <TARGET_USER> is selected
   rig hid click left 0.53 0.68        # 3) Click Next button (verify coords via snap)
   rig snap --out /tmp/screen.jpg      # 4) Confirm password prompt is visible and focused
   rig hid type "<TARGET_PASS>"        # 5) Type password without pressing enter yet
   rig snap --out /tmp/screen.jpg      # 6) Confirm password characters were entered
   rig hid key enter                   # 7) Submit password
   rig snap --out /tmp/screen.jpg      # 8) Verify Recovery desktop / Utilities / Terminal
   ```
5. **Drive Recovery / Terminal / OS Setup:**
   - Check `rig snap --out /tmp/screen.jpg` after each action.
   - In macOS Recovery Terminal, run `rig hid key cmd+plus` several times to enlarge font size for reliable visual reading.
   - If macOS shows **Keyboard Setup Assistant** on first HID attach, verify with `snap` and close with `rig hid key esc` or `rig hid click`.
   - Finish with `rig hid release` and `rig rest`.

## Calibration & Troubleshooting Matrix

| Symptom | Likely Cause | Exact Fix |
|---|---|---|
| No serial port detected (`cu.usbmodem*` / `cu.wchusbserial*` / `ttyACM*` / `ttyUSB*`) | Charge-only cable, plugged into `OTG` instead of `UART`, or `5V`/`GND` servo short | Plug a data USB-C cable into **`UART`** (Left USB-C port), check board power LED, unplug servo and inspect `5V`/`GND` pins |
| `hid status` shows `usb_ready=0` / `ERR usb_not_ready` | Target is off, sleeping with USB blocked, or pre-xHCI early boot | Power/wake target, wait for USB host enumeration, verify `OTG` cable is seated in target USB-C |
| macOS shows Keyboard Setup Assistant | First-time VID/PID attach on target OS | Check `snap`, dismiss with `hid key esc` or click its close button |
| `snap` image is too dark, blown out, or upside down | Auto-exposure fighting dark 1TR screen, or inverted mount | Run `exposure --aec 600 --gain 4` (or `exposure --auto` in bright room) and `flip` |
| Servo buzzes, stalls, or misses Touch ID click | Wrong `--us`, misaligned X/Y dovetail ticks, or soft PLA spring | Check mechanical baseline (`X 0` / `Y +3`), ensure `leaf_shoe` is **PETG**, calibrate incrementally from `550` via `move <us>` |
| ESP32 resets or serial drops during `press` | Weak USB cable or controller port current limit during SG90 inrush | Use a short rated USB-A-to-C cable, or power `UART` with a `5 V / 2 A+` wall brick + `--ble` (and optional `470 µF` cap across `5V`/`GND`) |
| `press --ms >2000` rejected by CLI | Built-in long-hold safety interlock | Confirm target is truly OFF (Safety Gate 1) and pass `--yes` |

## Legacy Dual-MCU Note

If you are operating an earlier dual-MCU rig (Freenove ESP32-S3 for camera/servo paired with a separate `nice!nano` BLE HID dongle), all camera and servo commands (`status`, `snap`, `flip`, `exposure`, `press`, `move`, `rest`) stay identical — only `rigctl.py hid ...` moves to the separate `nice!nano` bridge CLI.
