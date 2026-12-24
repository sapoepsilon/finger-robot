# Finger Robot

One Freenove ESP32-S3-WROOM CAM (`FNK0085`) board gives laptops a live screen camera, an SG90 Touch ID/power presser, and a native USB-OTG keyboard and absolute mouse over USB-UART or BLE.

[![Build your own](https://img.shields.io/badge/Build_your_own-buy_%C2%B7_print_%C2%B7_assemble-047857?style=for-the-badge)](https://sapoepsilon.github.io/finger-robot/build.html)
[![Interactive 3D Guide](https://img.shields.io/badge/Live_3D_Guide-sapoepsilon.github.io%2Ffinger--robot-108174?style=for-the-badge)](https://sapoepsilon.github.io/finger-robot/)
[![3D Assembly Guide](https://img.shields.io/badge/3D_Assembly-sapoepsilon.github.io%2Ffinger--robot%2Fassemble.html-b45309?style=for-the-badge)](https://sapoepsilon.github.io/finger-robot/assemble.html)
[![Agent Skill](https://img.shields.io/badge/Agent_Skill-SKILL.md-1e293b?style=for-the-badge)](skills/finger-robot/SKILL.md)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue?style=for-the-badge)](LICENSE)

**New here? [Build your own](https://sapoepsilon.github.io/finger-robot/build.html): what to buy, the files to print, and how to put it together.**

3D wiring and usage guide: [sapoepsilon.github.io/finger-robot](https://sapoepsilon.github.io/finger-robot/) · 3D step-by-step assembly guide: [sapoepsilon.github.io/finger-robot/assemble.html](https://sapoepsilon.github.io/finger-robot/assemble.html)

## What it does

| Capability | Hardware / interface | Behavior |
|---|---|---|
| Screen camera | Built-in CSI camera (`esp_camera`) | Captures single JPEG frames on demand (auto-detects GC0308 `640×480` RGB565 to JPEG or OV2640/OV3660 UXGA); manual exposure and flip for dark screens |
| Button presser | SG90 9 g servo on `GPIO 14` (MCPWM) | Ramps (`<= 22 µs / 20 ms`) to tap or hold Touch ID/power, detaches at rest, caps holds at `15 s`, and avoids LEDC/TinyUSB conflicts |
| USB HID keyboard | Native `OTG` USB-C (`GPIO 19/20`, TinyUSB) | Types text, nav keys, and chords (`cmd+space`, `ctrl+alt+del`, `enter`, `esc`) from cold boot, Recovery, or BIOS with no target software |
| USB HID absolute mouse | Native `OTG` USB-C (`USBHIDAbsoluteMouse`) | Moves, clicks, double-clicks, and drags in `0.0..1.0` or pixel coordinates, plus scroll and media keys |

## Wiring at a glance

Hold the `FNK0085` pin side toward you with USB-C ports at the bottom (mirrored from the front pinout drawing). Unplug both USB-C cables before wiring.

| Wire / cable | From | To (`FNK0085`) | Role |
|---|---|---|---|
| Brown (darkest) | SG90 plug | `GND`, bottom-left pin (`GPIO 43…GPIO 19` row) | Common ground |
| Red (middle) | SG90 plug | `5V`, bottom-right pin (`3V3…GPIO 14` row; never `3V3`) | 5 V servo power |
| Orange (lightest) | SG90 plug | `GPIO 14`, 2nd pin from bottom-right (above `5V`) | MCPWM servo signal |
| Controller USB-C | Host Mac/Linux or `5 V / 2 A+` wall brick | `UART`, Left USB-C port (WCH CH343) | `115200` baud control and continuous 5 V power |
| Target USB-C | Target laptop USB-C / Thunderbolt port | `OTG`, Right USB-C port (native USB-OTG) | USB HID keyboard, absolute mouse, and media |

## Quick start

### 1. Flash the firmware

You need [`arduino-cli`](https://arduino.github.io/arduino-cli/) with the ESP32 core installed:

```bash
./firmware/flash.sh
# Compile only, pick a port, or disable unauthenticated BLE in shared spaces:
# ./firmware/flash.sh --compile-only
# ./firmware/flash.sh --port /dev/cu.usbmodem<ID> --no-ble
```

### 2. Connect and power

1. Unplug both USB-C cables (`UART` and `OTG`), then wire the SG90 (pin side toward you, USB-C at bottom): Brown to `GND` (bottom-left), Red to `5V` (bottom-right, never `3V3`), and Orange to `GPIO 14` (2nd from bottom-right, above `5V`).
2. Plug `UART` (Left USB-C port) into your controller host, or a `5 V / 2 A+` wall brick for wireless `--ble` control.
3. Plug `OTG` (Right USB-C port) into a USB-C port on the target laptop.

### 3. Verify, calibrate off-laptop, and check HID

Define this bash/zsh `rig` function using `FINGER_ROBOT_DIR`:

```bash
export FINGER_ROBOT_DIR="$(pwd)"    # Run from the cloned repo, or set "/path/to/finger-robot"
rig() {
  uv run --with pyserial python3 "$FINGER_ROBOT_DIR/firmware/rigctl.py" "$@"
}
# For wireless --ble control from a wall brick, add --with bleak:
# rig() { uv run --with pyserial --with bleak python3 "$FINGER_ROBOT_DIR/firmware/rigctl.py" "$@"; }

rig status                          # Firmware, camera, servo defaults, BLE state
rig hid status                      # usb_ready=0 when target is off; usb_ready=1 once enumerated
rig snap --out /tmp/screen.jpg      # Capture single screen frame
```

Calibrate the servo off-laptop before mounting it over Touch ID or power:

```bash
rig rest                            # Home to 550 us and detach
rig move 900                        # Small step; check direction and clearance
rig move 1400                       # Step further until stroke matches button travel
rig rest                            # Return to 550 us home pose
rig press --ms 300 --us <calibrated> # Short off-laptop test press at calibrated pulse width
```

Override defaults with `--ble` (needs `--with bleak`, optional `--ble-name` / `FINGER_ROBOT_BLE_NAME`, and `--ble-timeout`), `--port <dev>` / `FINGER_ROBOT_PORT`, or `--screen WxH` / `FINGER_ROBOT_SCREEN`.

## Install the agent skill

Run from the cloned `finger-robot` root, then restart your agent and check that `finger-robot` appears in its skills list.

### Global

```bash
# Claude Code
mkdir -p ~/.claude/skills
ln -s "$(pwd)/skills/finger-robot" ~/.claude/skills/finger-robot

# Codex / OpenCode
mkdir -p ~/.codex/skills
ln -s "$(pwd)/skills/finger-robot" ~/.codex/skills/finger-robot
```

### Repo-local (any agent)

Copy `skills/finger-robot/` into a target project (not into `finger-robot` itself), then restart your agent:

```bash
mkdir -p /path/to/your-project/.claude/skills
cp -R "$(pwd)/skills/finger-robot" /path/to/your-project/.claude/skills/finger-robot
```

## Repo layout

| Path | Contents |
|---|---|
| [`firmware/finger_robot/finger_robot.ino`](firmware/finger_robot/finger_robot.ino) | ESP32-S3 firmware (`esp_camera`, `GPIO 14` MCPWM servo, TinyUSB OTG HID, UART/BLE protocol) |
| [`firmware/flash.sh`](firmware/flash.sh) | `arduino-cli` compile and flash helper (`--compile-only`, `--port`, `--no-ble`, `-h`/`--help`) |
| [`firmware/rigctl.py`](firmware/rigctl.py) | Python host CLI (`status`, `snap`, `flip`, `exposure`, `press`, `move`, `rest`, `hid status\|type\|key\|keydown\|keyup\|hold\|move\|click\|dblclick\|mousedown\|mouseup\|drag\|scroll\|media\|release`) |
| [`hardware/v4.1b/stls/`](hardware/v4.1b/stls/) | 8 V4.1b STL parts (presser and camera mount) |
| [`hardware/v4.1b/models/rig_scene.glb`](hardware/v4.1b/models/rig_scene.glb) | Assembled 3D scene GLB |
| [`hardware/build_scene_glb.py`](hardware/build_scene_glb.py) | Three.js scene and hotspot metadata builder |
| [`skills/finger-robot/SKILL.md`](skills/finger-robot/SKILL.md) | Agent skill with wiring, full CLI table, safety gates, and 1TR runbook |
| [`docs/`](docs/) | Static files for the [3D guide](https://sapoepsilon.github.io/finger-robot/) |
| [`docs/build.html`](docs/build.html) | [Build your own](https://sapoepsilon.github.io/finger-robot/build.html) page: buy links, STL downloads, assembly summary |
| [`docs/downloads/`](docs/downloads/) | Copies of the 8 STLs plus a zip, served by GitHub Pages |
| [`docs/assemble.html`](docs/assemble.html) | Interactive Three.js [3D step-by-step assembly guide](https://sapoepsilon.github.io/finger-robot/assemble.html) |

## Hardware files (`hardware/v4.1b/stls/`)

The 8 V4.1b STLs ship in print orientation (`0.6 mm` nozzle, `0.30 mm` layers, no supports). Print structural parts in PLA (4 walls, 100% fill for presser parts; 3 walls, 35% gyroid for `cam_base`), and print `leaf_shoe.stl` in PETG before any powered press.

| File | Assembly | Material | Role |
|---|---|---|---|
| `stand.stl` | Presser | PLA | 5-point laptop-foot base with indexed Y ticks |
| `slider.stl` | Presser | PLA | Y-axis dovetail block with indexed X ticks |
| `carriage.stl` | Presser | PLA | SG90 cradle, roof aim grooves, and pre-BDC stop |
| `horn_cam.stl` | Presser | PLA | Cam wheel strapped to the stock single-arm SG90 horn |
| `leaf_shoe.stl` | Presser | PETG (required) | Compliant U-loop rocker arm and Touch ID pad |
| `cam_base.stl` | Camera | PLA | Weighted camera base with twin V cable-tie saddles |
| `freenove_holder_v4b.stl` | Camera | PLA | V4.1b board carrier clearing USB lugs and rear passives |
| `usb_keeper_v4b.stl` | Camera | PLA | Snap-in bottom retention keeper for the USB-C end |

## Power & security notes

- BLE (`"finger-robot"`, `ENABLE_BLE 1`) accepts unpaired connections for bench use; flash `./firmware/flash.sh --no-ble` (`-DENABLE_BLE=0`) in shared or untrusted spaces.
- Check that your `FNK0085` does not backfeed `5V` between `UART` and `OTG` when both connect to powered hosts, and put a VBUS-blocking USB-C adapter on `OTG` if it does.
- Confirm the target is off (dark `snap` and ping/SSH timeout) before holding Touch ID; `rigctl.py press --ms > 2000` requires `--yes`, firmware caps holds at `15 s`, and you must remove the rig before closing the laptop lid.
