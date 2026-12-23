#!/usr/bin/env python3
"""Unified host CLI for the single-MCU Freenove ESP32-S3 finger-robot.

Controls camera capture, hardware MCPWM SG90 servo presser, and native USB-OTG
HID (keyboard, absolute mouse, consumer media keys) over USB-UART Serial
(115200 baud) or optional BLE Nordic UART Service ("finger-robot").

Usage:
    python3 rigctl.py status
    python3 rigctl.py snap --out /tmp/frame.jpg
    python3 rigctl.py press --ms 500 [--us 2100] [--rest-us 550]
    python3 rigctl.py press --ms 5000 --yes
    python3 rigctl.py move 900
    python3 rigctl.py rest
    python3 rigctl.py flip
    python3 rigctl.py exposure --auto
    python3 rigctl.py hid status
    python3 rigctl.py hid type $'hello\n'
    python3 rigctl.py hid type --stdin < secret.txt
    python3 rigctl.py hid key cmd+space
    python3 rigctl.py hid keydown shift
    python3 rigctl.py hid keyup shift
    python3 rigctl.py hid hold cmd+r --ms 1500
    python3 rigctl.py hid move 0.5 0.5
    python3 rigctl.py hid click left 960 540 --screen 1920x1080
    python3 rigctl.py hid dblclick 0.25 0.75
    python3 rigctl.py hid drag 0.2 0.2 0.8 0.8 --steps 20
    python3 rigctl.py hid scroll -5
    python3 rigctl.py hid media volup
    python3 rigctl.py hid release
    python3 rigctl.py hid reset
"""

from __future__ import annotations

import argparse
import asyncio
import concurrent.futures
import getpass
import glob
import os
import sys
import threading
import time
from pathlib import Path
from typing import Protocol

BAUDRATE = 115200
SERVO_MIN_US = 550
SERVO_MAX_US = 2450
DEFAULT_REST_US = 550
DEFAULT_PRESS_US = 2100
MAX_HOLD_MS = 15000
HID_ABS_MAX = 32767

DEFAULT_BLE_NAME = os.environ.get("FINGER_ROBOT_BLE_NAME", "finger-robot")
NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

MOUSE_BUTTONS = {
    "left": "left",
    "l": "left",
    "right": "right",
    "r": "right",
    "middle": "middle",
    "m": "middle",
    "back": "back",
    "backward": "back",
    "forward": "forward",
}

MEDIA_KEYS = (
    "volup",
    "voldown",
    "mute",
    "play",
    "next",
    "prev",
    "brightup",
    "brightdown",
)


def describe_error(exc: BaseException) -> str:
    """Return the message, or the type name for exceptions without one (e.g. TimeoutError)."""
    return str(exc) or type(exc).__name__


class RigLink(Protocol):
    transport_name: str

    def write(self, data: bytes) -> None: ...
    def readline(self, timeout: float) -> bytes: ...
    def read_exact(
        self, size: int, deadline_s: float, stop_marker: bytes | None = None
    ) -> bytes: ...
    def flush_input(self) -> None: ...
    def close(self) -> None: ...
    def __enter__(self) -> RigLink: ...
    def __exit__(self, exc_type, exc, tb) -> None: ...


class SerialRigLink:
    """USB-UART Serial transport with DTR/RTS disabled to avoid board reset."""

    def __init__(self, port: str, timeout: float = 5.0) -> None:
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError(
                "Serial transport requires 'pyserial'. Install with: pip install pyserial"
            ) from exc

        ser = serial.Serial()
        ser.port = port
        ser.baudrate = BAUDRATE
        ser.timeout = timeout
        ser.write_timeout = 5.0
        ser.dtr = False
        ser.rts = False
        ser.open()

        time.sleep(0.15)
        if ser.in_waiting:
            _ = ser.read(ser.in_waiting)
        self._ser = ser
        self.transport_name = f"usb:{port}"

    def write(self, data: bytes) -> None:
        self._ser.write(data)
        self._ser.flush()

    def readline(self, timeout: float) -> bytes:
        self._ser.timeout = max(0.05, timeout)
        return self._ser.readline()

    def read_exact(
        self, size: int, deadline_s: float, stop_marker: bytes | None = None
    ) -> bytes:
        del stop_marker
        data = bytearray()
        end_time = time.monotonic() + deadline_s
        while len(data) < size and time.monotonic() < end_time:
            remaining = max(0.05, end_time - time.monotonic())
            self._ser.timeout = min(remaining, 2.0)
            chunk = self._ser.read(size - len(data))
            if chunk:
                data.extend(chunk)
        return bytes(data)

    def flush_input(self) -> None:
        self._ser.reset_input_buffer()

    def close(self) -> None:
        if self._ser.is_open:
            self._ser.close()

    def __enter__(self) -> SerialRigLink:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


class BleRigLink:
    """Wireless BLE Nordic UART Service transport via bleak."""

    def __init__(self, device_name: str = DEFAULT_BLE_NAME, timeout: float = 12.0) -> None:
        try:
            from bleak import BleakClient, BleakScanner  # noqa: F401
        except ImportError as exc:
            raise RuntimeError(
                "BLE transport requires 'bleak'. Install with: pip install bleak"
            ) from exc

        self._device_name = device_name
        self._timeout = timeout
        self._buf = bytearray()
        self._cond = threading.Condition()
        self._disconnected = False
        self._client = None
        self.transport_name = f"ble:{device_name}"

        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

        try:
            # Up to two attempts, each with a scan, a connect, and a subscribe step.
            fut = asyncio.run_coroutine_threadsafe(self._connect(), self._loop)
            fut.result(timeout=6 * timeout + 20.0)
        except concurrent.futures.TimeoutError as exc:
            self.close()
            raise RuntimeError(
                f"BLE connection to '{device_name}' did not finish (Bluetooth stack stuck?)"
            ) from exc
        except Exception:
            self.close()
            raise

    def _run_loop(self) -> None:
        asyncio.set_event_loop(self._loop)
        self._loop.run_forever()

    def _on_notify(self, _handle, data: bytearray) -> None:
        with self._cond:
            self._buf.extend(data)
            self._cond.notify_all()

    def _on_disconnect(self, _client) -> None:
        with self._cond:
            self._disconnected = True
            self._cond.notify_all()

    async def _connect(self) -> None:
        from bleak.exc import BleakError

        for attempt in range(2):
            try:
                await self._connect_once()
                return
            except (asyncio.TimeoutError, BleakError, OSError) as exc:
                reason = describe_error(exc)
            if attempt == 0:
                print(f"[rig] BLE connect retry (2/2): {reason}", file=sys.stderr)
                await asyncio.sleep(1.0)
        raise RuntimeError(
            f"BLE connection to '{self._device_name}' failed twice: {reason}. "
            "Try a longer --ble-timeout, another computer, or the UART cable"
        )

    async def _connect_once(self) -> None:
        from bleak import BleakClient, BleakScanner

        target = self._device_name
        rssi: int | None = None

        def _match(dev, adv) -> bool:
            nonlocal rssi
            if dev.name == target or adv.local_name == target:
                rssi = adv.rssi
                return True
            return False

        dev = await BleakScanner.find_device_by_filter(_match, timeout=self._timeout)
        if dev is None:
            raise RuntimeError(
                f"BLE device '{target}' not found within {self._timeout:.0f}s "
                "(check power, ENABLE_BLE=1, or another central connected)"
            )

        client = BleakClient(dev, disconnected_callback=self._on_disconnect)
        self._client = client  # So close() disconnects a half-open link
        try:
            await client.connect(timeout=self._timeout)
            await asyncio.wait_for(
                client.start_notify(NUS_TX_UUID, self._on_notify), self._timeout
            )
        except asyncio.TimeoutError as exc:
            await self._disconnect_async()
            raise asyncio.TimeoutError(
                f"device found ({rssi} dBm) but connecting timed out "
                f"after {self._timeout:.0f}s"
            ) from exc
        except Exception:
            await self._disconnect_async()
            raise
        self._disconnected = False

    async def _write_async(self, data: bytes) -> None:
        if self._client is None or not self._client.is_connected:
            raise RuntimeError("BLE link is not connected")
        chunk_size = 20
        try:
            chunk_size = max(20, min(240, self._client.mtu_size - 3))
        except Exception:
            pass
        for i in range(0, len(data), chunk_size):
            await self._client.write_gatt_char(
                NUS_RX_UUID, data[i : i + chunk_size], response=True
            )

    def write(self, data: bytes) -> None:
        fut = asyncio.run_coroutine_threadsafe(self._write_async(data), self._loop)
        try:
            fut.result(timeout=10.0)
        except concurrent.futures.TimeoutError as exc:
            raise RuntimeError("BLE write timed out after 10s") from exc

    def readline(self, timeout: float) -> bytes:
        end_time = time.monotonic() + max(0.05, timeout)
        with self._cond:
            while True:
                idx = self._buf.find(b"\n")
                if idx != -1:
                    line = bytes(self._buf[: idx + 1])
                    del self._buf[: idx + 1]
                    return line
                if self._disconnected:
                    if self._buf:
                        line = bytes(self._buf)
                        self._buf.clear()
                        return line
                    return b""
                remaining = end_time - time.monotonic()
                if remaining <= 0:
                    return b""
                self._cond.wait(timeout=remaining)

    def read_exact(
        self, size: int, deadline_s: float, stop_marker: bytes | None = None
    ) -> bytes:
        end_time = time.monotonic() + max(0.1, deadline_s)
        with self._cond:
            while len(self._buf) < size:
                if stop_marker and stop_marker in self._buf:
                    idx = self._buf.find(stop_marker)
                    out = bytes(self._buf[:idx])
                    del self._buf[: idx + len(stop_marker)]
                    return out
                if self._disconnected:
                    break
                remaining = end_time - time.monotonic()
                if remaining <= 0:
                    break
                self._cond.wait(timeout=min(remaining, 0.5))
            take = min(size, len(self._buf))
            out = bytes(self._buf[:take])
            del self._buf[:take]
            return out

    def flush_input(self) -> None:
        with self._cond:
            self._buf.clear()

    async def _disconnect_async(self) -> None:
        if self._client is not None:
            try:
                if self._client.is_connected:
                    await self._client.disconnect()
            except Exception:
                pass
            self._client = None

    def close(self) -> None:
        if self._loop.is_running():
            try:
                fut = asyncio.run_coroutine_threadsafe(
                    self._disconnect_async(), self._loop
                )
                fut.result(timeout=5.0)
            except Exception:
                pass
            self._loop.call_soon_threadsafe(self._loop.stop)
            self._thread.join(timeout=3.0)

    def __enter__(self) -> BleRigLink:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


# ----------------------------------------------------------------------------
# Pure Helpers (Port Detection, Coords, Escaping, Protocol Formatting)
# ----------------------------------------------------------------------------
def candidate_serial_ports(
    explicit_port: str | None = None, platform: str | None = None
) -> list[str]:
    """Return ordered candidate serial devices across macOS and Linux."""
    if explicit_port:
        return [explicit_port]
    env_port = os.environ.get("FINGER_ROBOT_PORT")
    if env_port:
        return [env_port]

    plat = platform or sys.platform
    if plat == "darwin":
        patterns = ("/dev/cu.usbmodem*", "/dev/cu.wchusbserial*", "/dev/cu.usbserial*")
    else:
        patterns = ("/dev/ttyACM*", "/dev/ttyUSB*")

    found: list[str] = []
    for pat in patterns:
        for path in sorted(glob.glob(pat)):
            if path not in found:
                found.append(path)
    return found


def detect_serial_port(explicit_port: str | None = None) -> str | None:
    ports = candidate_serial_ports(explicit_port=explicit_port)
    return ports[0] if ports else None


def parse_screen_size(screen_str: str | None) -> tuple[int, int] | None:
    raw = screen_str or os.environ.get("FINGER_ROBOT_SCREEN", "")
    if not raw:
        return None
    parts = raw.lower().split("x")
    if len(parts) != 2:
        raise ValueError(f"Invalid --screen format {raw!r}; expected WxH (e.g. 1920x1080)")
    w, h = int(parts[0]), int(parts[1])
    if w <= 0 or h <= 0:
        raise ValueError(f"Screen dimensions must be positive, got {w}x{h}")
    return w, h


def coord_to_abs(value: float | str, axis_size: int | None) -> int:
    """Convert normalized (0.0..1.0) or pixel (>1 with axis_size) coordinate to 0..32767."""
    f = float(value)
    if f < 0.0:
        raise ValueError(f"Coordinate must be >= 0, got {f}")
    if f <= 1.0:
        norm = f
    else:
        if axis_size is None:
            raise ValueError(
                f"Pixel coordinate {f:g} (> 1) requires --screen WxH or FINGER_ROBOT_SCREEN"
            )
        # Aim at pixel center so integer truncation on target OS lands on intended pixel
        norm = min((f + 0.5) / float(axis_size), 1.0)
    return min(HID_ABS_MAX, max(0, int(norm * HID_ABS_MAX + 0.5)))


def coords_to_abs(
    x: float | str, y: float | str, screen: tuple[int, int] | None
) -> tuple[int, int]:
    sw = screen[0] if screen else None
    sh = screen[1] if screen else None
    return coord_to_abs(x, sw), coord_to_abs(y, sh)


def escape_hid_text(text: str) -> str:
    """Escape backslashes, newlines, and tabs for the single-line HT protocol."""
    return text.replace("\\", "\\\\").replace("\n", "\\n").replace("\t", "\\t")


def parse_btn_xy_args(
    args: list[str], screen: tuple[int, int] | None
) -> tuple[str, tuple[int, int] | None]:
    btn = "left"
    rest = list(args)
    if rest and rest[0].lower() in MOUSE_BUTTONS:
        btn = MOUSE_BUTTONS[rest[0].lower()]
        rest = rest[1:]
    if len(rest) == 0:
        return btn, None
    if len(rest) == 2:
        return btn, coords_to_abs(rest[0], rest[1], screen)
    raise ValueError(
        f"Expected [btn] or [btn] <x> <y>, got unexpected arguments: {' '.join(args)}"
    )


# ----------------------------------------------------------------------------
# Link I/O Helpers
# ----------------------------------------------------------------------------
def read_line_matching(
    link: RigLink,
    prefixes: tuple[str, ...],
    deadline_s: float = 8.0,
    echo_other: bool = False,
) -> str:
    end_time = time.monotonic() + deadline_s
    while time.monotonic() < end_time:
        remaining = max(0.05, end_time - time.monotonic())
        raw = link.readline(min(remaining, 1.0))
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            continue
        if any(line.startswith(p) for p in prefixes):
            return line
        if echo_other:
            print(f"[rig] {line}", file=sys.stderr)
    raise TimeoutError(
        f"Timed out after {deadline_s:.1f}s waiting for one of: {', '.join(prefixes)}"
    )


def send_and_expect(link: RigLink, cmd_line: str, deadline_s: float = 8.0) -> str:
    link.write((cmd_line + "\n").encode("utf-8"))
    return read_line_matching(link, ("OK", "ERR"), deadline_s=deadline_s)


def ensure_ready(link: RigLink) -> str:
    """Send S and wait for OK status (re-querying if boot banner OK READY arrived)."""
    for attempt in range(2):
        link.write(b"S\n")
        try:
            line = read_line_matching(
                link, ("OK status", "OK READY", "ERR"), deadline_s=4.0
            )
            if line.startswith("OK READY"):
                link.write(b"S\n")
                return read_line_matching(link, ("OK status", "ERR"), deadline_s=4.0)
            return line
        except TimeoutError:
            if attempt == 1:
                raise
            time.sleep(0.5)
    raise RuntimeError("Unreachable")


def open_rig_link(args: argparse.Namespace) -> RigLink:
    if args.port:
        return SerialRigLink(args.port)
    if args.ble:
        return BleRigLink(device_name=args.ble_name, timeout=args.ble_timeout)

    for port in candidate_serial_ports():
        try:
            link = SerialRigLink(port)
            try:
                ensure_ready(link)
                return link
            except Exception:
                link.close()
        except Exception:
            pass

    return BleRigLink(device_name=args.ble_name, timeout=args.ble_timeout)


# ----------------------------------------------------------------------------
# Command Handlers
# ----------------------------------------------------------------------------
def cmd_status(link: RigLink, _args: argparse.Namespace) -> int:
    line = ensure_ready(link)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_snap(link: RigLink, args: argparse.Namespace) -> int:
    is_ble = isinstance(link, BleRigLink)
    max_attempts = 3 if is_ble else 1
    last_err: str | None = None

    for attempt in range(max_attempts):
        if attempt > 0:
            print(
                f"[rig] BLE snap retry ({attempt + 1}/{max_attempts}): {last_err}",
                file=sys.stderr,
            )
            time.sleep(0.15)
            link.flush_input()

        ensure_ready(link)
        link.write(b"C\n")

        frame_info = ""
        end_time = time.monotonic() + 12.0
        jpg_len: int | None = None

        while time.monotonic() < end_time:
            raw = link.readline(min(1.0, max(0.05, end_time - time.monotonic())))
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            if line.startswith("CAM_FRAME "):
                frame_info = line
            elif line.startswith("JPEG_BEGIN "):
                jpg_len = int(line.split()[1])
                break
            elif line.startswith("ERR"):
                raise RuntimeError(f"Camera error: {line}")

        if jpg_len is None:
            raise TimeoutError("Timed out waiting for JPEG_BEGIN")

        payload_deadline = max(20.0, jpg_len / 2000.0 + 10.0)
        data = link.read_exact(
            jpg_len,
            deadline_s=payload_deadline,
            stop_marker=b"\nJPEG_END\n" if is_ble else None,
        )

        if len(data) != jpg_len:
            last_err = f"Short JPEG read: got {len(data)} of {jpg_len} bytes"
            if attempt + 1 < max_attempts:
                continue
            raise RuntimeError(last_err)

        try:
            read_line_matching(link, ("JPEG_END",), deadline_s=3.0)
        except TimeoutError:
            pass

        if len(data) < 4 or data[0:2] != b"\xff\xd8" or data[-2:] != b"\xff\xd9":
            last_err = (
                f"Invalid JPEG markers (len={len(data)}, "
                f"head={data[:2].hex()}, tail={data[-2:].hex()})"
            )
            if attempt + 1 < max_attempts:
                continue
            raise RuntimeError(last_err)

        out_path = Path(args.out)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_bytes(data)
        extra = f" ({frame_info})" if frame_info else ""
        print(f"Saved {len(data)} bytes to {out_path}{extra} [{link.transport_name}]")
        return 0

    raise RuntimeError(last_err or "Snap failed")


def cmd_flip(link: RigLink, _args: argparse.Namespace) -> int:
    ensure_ready(link)
    line = send_and_expect(link, "F", deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_exposure(link: RigLink, args: argparse.Namespace) -> int:
    if args.auto:
        aec_en, aec_val, agc_en, agc_gain = 1, 0, 1, 0
    else:
        if args.aec is None and args.gain is None:
            raise ValueError("Pass --auto or at least one of --aec / --gain")
        aec_en = 0 if args.aec is not None else 1
        aec_val = args.aec if args.aec is not None else 0
        agc_en = 0 if args.gain is not None else 1
        agc_gain = args.gain if args.gain is not None else 0

    ensure_ready(link)
    line = send_and_expect(
        link, f"E {aec_en} {aec_val} {agc_en} {agc_gain}", deadline_s=5.0
    )
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_press(link: RigLink, args: argparse.Namespace) -> int:
    hold_ms = args.ms
    if hold_ms < 100 or hold_ms > MAX_HOLD_MS:
        raise ValueError(f"--ms must be between 100 and {MAX_HOLD_MS}")
    if hold_ms > 2000 and not args.yes:
        raise ValueError(
            f"Refusing hold > 2000 ms ({hold_ms} ms) without --yes safety flag"
        )
    if not (SERVO_MIN_US <= args.us <= SERVO_MAX_US):
        raise ValueError(f"--us must be between {SERVO_MIN_US} and {SERVO_MAX_US}")
    if not (SERVO_MIN_US <= args.rest_us <= SERVO_MAX_US):
        raise ValueError(f"--rest-us must be between {SERVO_MIN_US} and {SERVO_MAX_US}")

    ensure_ready(link)
    link.write(f"P {hold_ms} {args.us} {args.rest_us}\n".encode("ascii"))

    start_line = read_line_matching(
        link, ("OK press_start", "ERR"), deadline_s=5.0, echo_other=True
    )
    print(start_line)
    if start_line.startswith("ERR"):
        return 1

    done_line = read_line_matching(
        link,
        ("OK press_done", "ERR"),
        deadline_s=(hold_ms / 1000.0) + 15.0,
        echo_other=True,
    )
    print(done_line)
    return 0 if done_line.startswith("OK") else 1


def cmd_move(link: RigLink, args: argparse.Namespace) -> int:
    if not (SERVO_MIN_US <= args.us <= SERVO_MAX_US):
        raise ValueError(f"us must be between {SERVO_MIN_US} and {SERVO_MAX_US}")
    ensure_ready(link)
    line = send_and_expect(link, f"M {args.us}", deadline_s=8.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_rest(link: RigLink, _args: argparse.Namespace) -> int:
    ensure_ready(link)
    line = send_and_expect(link, "R", deadline_s=8.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_status(link: RigLink, _args: argparse.Namespace) -> int:
    line = send_and_expect(link, "HS", deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def read_secret_text() -> str:
    """Read text from stdin without echo, minus the newline most tools append."""
    if sys.stdin.isatty():
        return getpass.getpass("Text to type (hidden): ")
    return sys.stdin.read().removesuffix("\n").removesuffix("\r")


def cmd_hid_type(link: RigLink, args: argparse.Namespace) -> int:
    text = args.secret if args.stdin else " ".join(args.text)
    if not text:
        raise ValueError("Text to type cannot be empty")
    escaped = escape_hid_text(text)
    deadline = max(8.0, len(escaped) * 0.05 + 5.0)
    line = send_and_expect(link, f"HT {escaped}", deadline_s=deadline)
    if args.stdin:
        # The board reports the length, and echoes a command it could not parse.
        if line.startswith("OK"):
            line = "OK type"
        elif line.startswith("ERR unknown_cmd"):
            line = "ERR unknown_cmd"
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_key(link: RigLink, args: argparse.Namespace) -> int:
    for combo in args.combos:
        line = send_and_expect(link, f"HK {combo}", deadline_s=5.0)
        print(line)
        if not line.startswith("OK"):
            return 1
        if len(args.combos) > 1:
            time.sleep(0.02)
    return 0


def cmd_hid_keydown(link: RigLink, args: argparse.Namespace) -> int:
    line = send_and_expect(link, f"HD {args.combo}", deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_keyup(link: RigLink, args: argparse.Namespace) -> int:
    line = send_and_expect(link, f"HU {args.combo}", deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_hold(link: RigLink, args: argparse.Namespace) -> int:
    if args.ms < 10 or args.ms > MAX_HOLD_MS:
        raise ValueError(f"--ms must be between 10 and {MAX_HOLD_MS}")
    line = send_and_expect(
        link, f"HH {args.combo} {args.ms}", deadline_s=(args.ms / 1000.0) + 8.0
    )
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_move(link: RigLink, args: argparse.Namespace) -> int:
    screen = parse_screen_size(args.screen or getattr(args, "top_screen", None))
    ax, ay = coords_to_abs(args.x, args.y, screen)
    line = send_and_expect(link, f"HM {ax} {ay}", deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def _cmd_hid_click_count(link: RigLink, args: argparse.Namespace, count: int) -> int:
    screen = parse_screen_size(args.screen or getattr(args, "top_screen", None))
    btn, xy = parse_btn_xy_args(args.target, screen)
    cmd = f"HC {btn} {count}"
    if xy is not None:
        cmd += f" {xy[0]} {xy[1]}"
    line = send_and_expect(link, cmd, deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_click(link: RigLink, args: argparse.Namespace) -> int:
    return _cmd_hid_click_count(link, args, 1)


def cmd_hid_dblclick(link: RigLink, args: argparse.Namespace) -> int:
    return _cmd_hid_click_count(link, args, 2)


def cmd_hid_mousedown(link: RigLink, args: argparse.Namespace) -> int:
    screen = parse_screen_size(args.screen or getattr(args, "top_screen", None))
    btn, xy = parse_btn_xy_args(args.target, screen)
    cmd = f"HMD {btn}" + (f" {xy[0]} {xy[1]}" if xy is not None else "")
    line = send_and_expect(link, cmd, deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_mouseup(link: RigLink, args: argparse.Namespace) -> int:
    screen = parse_screen_size(args.screen or getattr(args, "top_screen", None))
    btn, xy = parse_btn_xy_args(args.target, screen)
    cmd = f"HMU {btn}" + (f" {xy[0]} {xy[1]}" if xy is not None else "")
    line = send_and_expect(link, cmd, deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_drag(link: RigLink, args: argparse.Namespace) -> int:
    if args.steps < 1 or args.steps > 200:
        raise ValueError("--steps must be between 1 and 200")
    screen = parse_screen_size(args.screen or getattr(args, "top_screen", None))
    x1, y1 = coords_to_abs(args.x1, args.y1, screen)
    x2, y2 = coords_to_abs(args.x2, args.y2, screen)
    deadline = max(8.0, args.steps * 0.03 + 5.0)
    line = send_and_expect(
        link, f"HMG {x1} {y1} {x2} {y2} {args.steps}", deadline_s=deadline
    )
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_scroll(link: RigLink, args: argparse.Namespace) -> int:
    line = send_and_expect(link, f"HW {args.delta}", deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_media(link: RigLink, args: argparse.Namespace) -> int:
    line = send_and_expect(link, f"HMED {args.name}", deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_release(link: RigLink, _args: argparse.Namespace) -> int:
    line = send_and_expect(link, "HR", deadline_s=5.0)
    print(line)
    return 0 if line.startswith("OK") else 1


def cmd_hid_reset(link: RigLink, _args: argparse.Namespace) -> int:
    line = send_and_expect(link, "HX", deadline_s=8.0)
    print(line)
    return 0 if line.startswith("OK") else 1


# ----------------------------------------------------------------------------
# Argument Parser
# ----------------------------------------------------------------------------
def _add_screen_arg(p: argparse.ArgumentParser) -> None:
    p.add_argument(
        "--screen",
        default=None,
        help="Target screen resolution WxH for pixel coords > 1 (or set FINGER_ROBOT_SCREEN)",
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Unified CLI for Freenove ESP32-S3 finger-robot (Camera + Servo + USB HID)"
    )
    parser.add_argument(
        "--port",
        default=None,
        help="Serial port device (default: FINGER_ROBOT_PORT or auto-detect, else BLE)",
    )
    parser.add_argument(
        "--ble",
        action="store_true",
        help="Force wireless BLE Nordic UART transport",
    )
    parser.add_argument(
        "--ble-name",
        default=DEFAULT_BLE_NAME,
        help=f"BLE advertised device name (default: {DEFAULT_BLE_NAME})",
    )
    parser.add_argument(
        "--ble-timeout",
        type=float,
        default=12.0,
        help="BLE scan/connect timeout in seconds (default: 12.0)",
    )
    parser.add_argument(
        "--screen",
        dest="top_screen",
        default=None,
        help="Target screen resolution WxH for pixel coords > 1 (or set FINGER_ROBOT_SCREEN)",
    )

    sub = parser.add_subparsers(dest="command", required=True)

    p_status = sub.add_parser("status", help="Query firmware, camera, servo, and HID status")
    p_status.set_defaults(func=cmd_status)

    p_snap = sub.add_parser("snap", help="Capture a JPEG frame")
    p_snap.add_argument("--out", required=True, help="Output JPEG file path")
    p_snap.set_defaults(func=cmd_snap)

    p_flip = sub.add_parser("flip", help="Toggle camera vertical flip + horizontal mirror")
    p_flip.set_defaults(func=cmd_flip)

    p_exp = sub.add_parser("exposure", help="Configure camera exposure and gain")
    p_exp.add_argument("--auto", action="store_true", help="Enable auto exposure and auto gain")
    p_exp.add_argument("--aec", type=int, default=None, help="Manual exposure value (0..1200)")
    p_exp.add_argument("--gain", type=int, default=None, help="Manual AGC gain (0..30)")
    p_exp.set_defaults(func=cmd_exposure)

    p_press = sub.add_parser("press", help="Execute one smooth servo press stroke")
    p_press.add_argument("--ms", type=int, required=True, help=f"Hold duration in ms (100..{MAX_HOLD_MS})")
    p_press.add_argument(
        "--us",
        type=int,
        default=DEFAULT_PRESS_US,
        help=f"Press pulse width in us ({SERVO_MIN_US}..{SERVO_MAX_US}, default {DEFAULT_PRESS_US})",
    )
    p_press.add_argument(
        "--rest-us",
        type=int,
        default=DEFAULT_REST_US,
        help=f"Rest pulse width in us ({SERVO_MIN_US}..{SERVO_MAX_US}, default {DEFAULT_REST_US})",
    )
    p_press.add_argument(
        "--yes",
        action="store_true",
        help="Required safety confirmation for holds > 2000 ms",
    )
    p_press.set_defaults(func=cmd_press)

    p_move = sub.add_parser("move", help="Move servo directly to target pulse width and detach")
    p_move.add_argument("us", type=int, help=f"Target pulse width in us ({SERVO_MIN_US}..{SERVO_MAX_US})")
    p_move.set_defaults(func=cmd_move)

    p_rest = sub.add_parser("rest", help=f"Return servo to {DEFAULT_REST_US} us rest pose and detach")
    p_rest.set_defaults(func=cmd_rest)

    # HID subgroup
    p_hid = sub.add_parser("hid", help="USB-OTG HID keyboard, mouse, and media control")
    hid_sub = p_hid.add_subparsers(dest="hid_command", required=True)

    p_hs = hid_sub.add_parser("status", help="Query USB-OTG HID readiness (usb_ready=0|1)")
    p_hs.set_defaults(func=cmd_hid_status)

    p_ht = hid_sub.add_parser("type", help="Type text over USB HID keyboard")
    p_ht.add_argument("text", nargs="*", help="Text to type")
    p_ht.add_argument(
        "--stdin",
        action="store_true",
        help="Read the text from stdin (hidden prompt on a terminal) so it stays out of "
        "the process list and output; drops one trailing newline",
    )
    p_ht.set_defaults(func=cmd_hid_type)

    p_hk = hid_sub.add_parser("key", help="Tap key or +-joined combo (e.g. cmd+space)")
    p_hk.add_argument("combos", nargs="+", help="Key combo(s) to tap in sequence")
    p_hk.set_defaults(func=cmd_hid_key)

    p_hd = hid_sub.add_parser("keydown", help="Press and hold a key or combo")
    p_hd.add_argument("combo", help="Key or +-joined combo")
    p_hd.set_defaults(func=cmd_hid_keydown)

    p_hu = hid_sub.add_parser("keyup", help="Release a held key or combo")
    p_hu.add_argument("combo", help="Key or +-joined combo")
    p_hu.set_defaults(func=cmd_hid_keyup)

    p_hh = hid_sub.add_parser("hold", help="Hold a key/combo for --ms ms then release")
    p_hh.add_argument("combo", help="Key or +-joined combo")
    p_hh.add_argument("--ms", type=int, default=1000, help=f"Hold duration in ms (10..{MAX_HOLD_MS}, default 1000)")
    p_hh.set_defaults(func=cmd_hid_hold)

    p_hm = hid_sub.add_parser("move", help="Move absolute mouse pointer (0..1 or pixel coords)")
    p_hm.add_argument("x", help="X coordinate (0.0..1.0 normalized, or pixel > 1)")
    p_hm.add_argument("y", help="Y coordinate (0.0..1.0 normalized, or pixel > 1)")
    _add_screen_arg(p_hm)
    p_hm.set_defaults(func=cmd_hid_move)

    p_hc = hid_sub.add_parser("click", help="Click mouse button [left|right|middle] at optional [x y]")
    p_hc.add_argument("target", nargs="*", metavar="[btn] [x y]", help="Optional button and/or x y")
    _add_screen_arg(p_hc)
    p_hc.set_defaults(func=cmd_hid_click)

    p_hcc = hid_sub.add_parser("dblclick", help="Double-click mouse button [left|right|middle] at optional [x y]")
    p_hcc.add_argument("target", nargs="*", metavar="[btn] [x y]", help="Optional button and/or x y")
    _add_screen_arg(p_hcc)
    p_hcc.set_defaults(func=cmd_hid_dblclick)

    p_hmd = hid_sub.add_parser("mousedown", help="Press mouse button [left|right|middle] at optional [x y]")
    p_hmd.add_argument("target", nargs="*", metavar="[btn] [x y]", help="Optional button and/or x y")
    _add_screen_arg(p_hmd)
    p_hmd.set_defaults(func=cmd_hid_mousedown)

    p_hmu = hid_sub.add_parser("mouseup", help="Release mouse button [left|right|middle] at optional [x y]")
    p_hmu.add_argument("target", nargs="*", metavar="[btn] [x y]", help="Optional button and/or x y")
    _add_screen_arg(p_hmu)
    p_hmu.set_defaults(func=cmd_hid_mouseup)

    p_hmg = hid_sub.add_parser("drag", help="Interpolated left-button drag from (x1, y1) to (x2, y2)")
    p_hmg.add_argument("x1", help="Start X (0.0..1.0 or pixel > 1)")
    p_hmg.add_argument("y1", help="Start Y (0.0..1.0 or pixel > 1)")
    p_hmg.add_argument("x2", help="End X (0.0..1.0 or pixel > 1)")
    p_hmg.add_argument("y2", help="End Y (0.0..1.0 or pixel > 1)")
    p_hmg.add_argument("--steps", type=int, default=20, help="Interpolation steps (1..200, default 20)")
    _add_screen_arg(p_hmg)
    p_hmg.set_defaults(func=cmd_hid_drag)

    p_hw = hid_sub.add_parser("scroll", help="Scroll mouse wheel (positive=up, negative=down)")
    p_hw.add_argument("delta", type=int, help="Signed wheel scroll delta")
    p_hw.set_defaults(func=cmd_hid_scroll)

    p_hmed = hid_sub.add_parser("media", help="Send consumer media key")
    p_hmed.add_argument("name", choices=MEDIA_KEYS, help="Media key name")
    p_hmed.set_defaults(func=cmd_hid_media)

    p_hr = hid_sub.add_parser("release", help="Release all held keyboard keys and mouse buttons")
    p_hr.set_defaults(func=cmd_hid_release)

    p_hx = hid_sub.add_parser("reset", help="Detach and re-attach the USB keyboard/mouse so the target enumerates it again")
    p_hx.set_defaults(func=cmd_hid_reset)

    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    if args.command == "hid" and args.hid_command == "type" and bool(args.text) == args.stdin:
        parser.error("hid type needs either text or --stdin")
    try:
        if getattr(args, "stdin", False):
            args.secret = read_secret_text()  # Before connecting, so a prompt holds no link
        with open_rig_link(args) as link:
            return args.func(link, args)
    except Exception as exc:
        print(f"ERROR: {describe_error(exc)}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
