# Finger Robot

Single-MCU physical computer-use rig for laptops: one Freenove ESP32-S3-WROOM CAM (`FNK0085`) board acts as a live **screen camera**, **SG90 Touch ID / power-button presser**, and native **USB-OTG HID keyboard + absolute mouse** — controllable over USB-UART or BLE by humans and coding agents.

[![Interactive 3D Guide](https://img.shields.io/badge/Live_3D_Guide-sapoepsilon.github.io%2Ffinger--robot-108174?style=for-the-badge)](https://sapoepsilon.github.io/finger-robot/)
[![Agent Skill](https://img.shields.io/badge/Agent_Skill-SKILL.md-1e293b?style=for-the-badge)](skills/finger-robot/SKILL.md)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue?style=for-the-badge)](LICENSE)

> **Interactive 3D Usage & Wiring Guide:** [https://sapoepsilon.github.io/finger-robot/](https://sapoepsilon.github.io/finger-robot/)

## What It Does

| Capability | Hardware / Interface | How It Works |
|---|---|---|
| **Screen Vision** | Built-in CSI camera (`esp_camera`) | Captures single JPEG frames on demand (auto-detects GC0308 `640×480` RGB565→JPEG or OV2640/OV3660 UXGA) with manual exposure/flip controls for dark boot screens |
| **Physical Presser** | SG90 9 g servo on **`GPIO 14`** (hardware MCPWM) | Smoothly ramps (`<= 22 µs / 20 ms`) to tap or hold Touch ID / power buttons (`15 s` firmware watchdog, detached at rest, zero LEDC/TinyUSB conflict) |
| **USB HID Keyboard** | Native **`OTG`** USB-C (`GPIO 19/20`, TinyUSB) | Types strings, navigation keys, and modifier chords (`cmd+space`, `ctrl+alt+del`, `enter`, `esc`) from cold boot / Recovery / BIOS with zero target software |
| **USB HID Absolute Mouse** | Native **`OTG`** USB-C (`USBHIDAbsoluteMouse`) | Moves, clicks, double-clicks, and drags across normalized `0.0..1.0` or pixel coordinates plus scroll wheel and media controls |

## Wiring at a Glance

When viewing the **pin/header side** of the Freenove `FNK0085` with the **USB-C ports at the bottom** (mirrored from the front pinout drawing):

| Wire / Cable | From | To (`FNK0085`) | Role |
|---|---|---|---|
| **Brown** (darkest) | SG90 plug | **`GND`** — **bottom-left pin** (`GPIO 43…GPIO 19` row) | Common ground |
| **Red** (middle) | SG90 plug | **`5V`** — **bottom-right pin** (`3V3…GPIO 14` row; **never `3V3`**) | 5 V servo power |
| **Orange** (lightest) | SG90 plug | **`GPIO 14`** — **2nd pin from bottom-right**, directly above `5V` | MCPWM servo signal |
| **Controller USB-C** | Host Mac/Linux or `5 V / 2 A+` wall brick | **`UART`** — **Left USB-C port** (WCH CH343) | `115200` baud control + continuous 5 V power |
| **Target USB-C** | Target laptop USB-C / Thunderbolt port | **`OTG`** — **Right USB-C port** (Native USB-OTG) | Native USB HID keyboard, absolute mouse & media |

## Quick Start (3 Steps)

### 1. Flash the Unified Firmware

Requires [`arduino-cli`](https://arduino.github.io/arduino-cli/) with the ESP32 core installed:

```bash
./firmware/flash.sh
# Compile only, specify port, or disable unauthenticated BLE in shared spaces:
# ./firmware/flash.sh --compile-only
# ./firmware/flash.sh --port /dev/cu.usbmodem<ID> --no-ble
```

### 2. Connect & Power

1. **Unplug both USB-C cables (`UART` and `OTG`) before wiring.** Connect the 3 SG90 wires (pin side facing you, USB-C ports at bottom): **Brown** → `GND` (bottom-left), **Red** → `5V` (bottom-right), **Orange** → `GPIO 14` (2nd from bottom-right, directly above `5V`).
2. Plug **`UART`** (**Left USB-C port**) into your controller host (or a `5 V / 2 A+` wall brick for wireless `--ble` control).
3. Plug **`OTG`** (**Right USB-C port**) into a USB-C port on the target laptop.

### 3. Verify Hardware, Calibrate Off-Laptop & Check HID

Define a bash/zsh-compatible `rig` function using `FINGER_ROBOT_DIR` so it works from any working directory:

```bash
export FINGER_ROBOT_DIR="$(pwd)"    # Run from the cloned repo, or set "/path/to/finger-robot"
rig() {
  uv run --with pyserial python3 "$FINGER_ROBOT_DIR/firmware/rigctl.py" "$@"
}
# For wireless --ble control from a wall brick, add --with bleak:
# rig() { uv run --with pyserial --with bleak python3 "$FINGER_ROBOT_DIR/firmware/rigctl.py" "$@"; }

rig status                          # Firmware, camera, servo defaults, BLE state
rig hid status                      # usb_ready=0 is expected while target is off; usb_ready=1 once enumerated
rig snap --out /tmp/screen.jpg      # Capture single screen frame
```

Run your first servo calibration **off-laptop** (before mounting the presser over Touch ID / power) using small incremental steps:

```bash
rig rest                            # Home to 550 us and detach
rig move 900                        # Small step; verify direction and clearance
rig move 1400                       # Step further until stroke matches button travel
rig rest                            # Return to 550 us home pose
rig press --ms 300 --us <calibrated> # Short off-laptop test press at calibrated pulse width
```

Pass `--ble` (with `--with bleak`, optional `--ble-name` / `FINGER_ROBOT_BLE_NAME`, and `--ble-timeout`), `--port <dev>` / `FINGER_ROBOT_PORT`, or `--screen WxH` / `FINGER_ROBOT_SCREEN` as needed.

## Installing the Agent Skill

Run the global install commands from the root of the cloned `finger-robot` repo, then restart your agent and confirm `finger-robot` appears in its available skills list.

### Claude Code

```bash
mkdir -p ~/.claude/skills
ln -s "$(pwd)/skills/finger-robot" ~/.claude/skills/finger-robot
```

### Codex / OpenCode

```bash
mkdir -p ~/.codex/skills
ln -s "$(pwd)/skills/finger-robot" ~/.codex/skills/finger-robot
```

### Repo-Local (Any Agent)

Copy `skills/finger-robot/` from the cloned `finger-robot` repo into a target project (NOT into `finger-robot` itself), then restart your agent and confirm `finger-robot` is listed:

```bash
mkdir -p /path/to/your-project/.claude/skills
cp -R "$(pwd)/skills/finger-robot" /path/to/your-project/.claude/skills/finger-robot
```

## Repo Layout

| Path | Contents |
|---|---|
| [`firmware/finger_robot/finger_robot.ino`](firmware/finger_robot/finger_robot.ino) | Unified ESP32-S3 firmware (`esp_camera` + `GPIO 14` MCPWM servo + TinyUSB OTG HID + UART/BLE protocol) |
| [`firmware/flash.sh`](firmware/flash.sh) | `arduino-cli` compile & flash helper (`--compile-only`, `--port`, `--no-ble`, `-h`/`--help`) |
| [`firmware/rigctl.py`](firmware/rigctl.py) | Unified Python host CLI (`status`, `snap`, `flip`, `exposure`, `press`, `move`, `rest`, `hid status\|type\|key\|keydown\|keyup\|hold\|move\|click\|dblclick\|mousedown\|mouseup\|drag\|scroll\|media\|release`) |
| [`hardware/v4.1b/stls/`](hardware/v4.1b/stls/) | 8 print-ready V4.1b STL parts (presser + camera mount) |
| [`hardware/v4.1b/models/rig_scene.glb`](hardware/v4.1b/models/rig_scene.glb) | Full assembled 3D scene GLB |
| [`hardware/build_scene_glb.py`](hardware/build_scene_glb.py) | Reproducible Three.js scene & hotspot metadata builder |
| [`skills/finger-robot/SKILL.md`](skills/finger-robot/SKILL.md) | Coding-agent skill with wiring, full CLI table, safety gates, and 1TR runbook |
| [`docs/`](docs/) | Static files for the [interactive 3D guide](https://sapoepsilon.github.io/finger-robot/) |

## Hardware Files (`hardware/v4.1b/stls/`)

All 8 V4.1b STLs are exported in print orientation (`0.6 mm` nozzle, `0.30 mm` layers, no supports). Print structural parts in **PLA** (4 walls, 100% fill for presser parts; 3 walls, 35% gyroid for `cam_base`) and print the flexible spring arm (`leaf_shoe.stl`) in **PETG** before any powered press.

| File | Assembly | Role & Recommended Material |
|---|---|---|
| `stand.stl` | Presser | 5-point laptop-foot base with indexed Y ticks (**PLA**) |
| `slider.stl` | Presser | Y-axis dovetail block with indexed X ticks (**PLA**) |
| `carriage.stl` | Presser | SG90 cradle, roof aim grooves & mechanical pre-BDC stop (**PLA**) |
| `horn_cam.stl` | Presser | Cam wheel strapped to the stock single-arm SG90 horn (**PLA**) |
| `leaf_shoe.stl` | Presser | Compliant U-loop rocker arm + Touch ID contact pad (**PETG required for powered use**) |
| `cam_base.stl` | Camera | Weighted camera base with twin V cable-tie saddles (**PLA**) |
| `freenove_holder_v4b.stl` | Camera | Revised V4.1b board carrier clearing USB lugs & rear passives (**PLA**) |
| `usb_keeper_v4b.stl` | Camera | Snap-in bottom retention keeper for the USB-C end (**PLA**) |

## Security & Power Notes

- **Unauthenticated BLE by default:** The firmware advertises `"finger-robot"` over BLE Nordic UART without pairing (`ENABLE_BLE 1`) for frictionless bench use. Flash with `./firmware/flash.sh --no-ble` (`-DENABLE_BLE=0`) in shared offices or untrusted environments.
- **VBUS isolation check:** Verify your `FNK0085` board does not backfeed `5V` between `UART` and `OTG` when both ports connect to powered hosts; use a VBUS-blocking USB-C adapter on `OTG` if backfeed occurs.
- **Long-hold safety gates:** Always confirm the target is truly shut down (dark `snap` **and** ping/SSH timeout) before holding Touch ID; `rigctl.py press --ms > 2000` requires `--yes`, firmware caps every hold at `15 s`, and the rig must be removed before closing the laptop lid.
