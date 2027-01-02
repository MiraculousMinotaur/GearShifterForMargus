#!/usr/bin/env python3
"""Automated Linux build, upload, fftest, serial, and evdev verifier for GearShifterForMargus."""

from __future__ import annotations

import argparse
import csv
import dataclasses
import datetime
import errno
import fcntl
import json
import os
import platform
import pty
import re
import select
import shutil
import signal
import statistics
import struct
import subprocess
import sys
import termios
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple


FIRMWARE_TARGET_VERSION = "1.1.0"
ARDUINO_VIDS = {"2341", "2a03"}
DEFAULT_SKETCH_DIR = "main_sketch_GearStickForMargus"
DEFAULT_BUILD_DIR = "build"
ACS_SHUTOFF_DELTA = 300
SELFCENTER_DEADZONE = 20
ENCODER_MIN_VALUE = -3600
ENCODER_MAX_VALUE = 3600
ENDSTOP_SHALLOW_TICKS = 9  # -3609..-3601 checks Wheel.cpp negative min-force clamp
DEFAULT_ENDPOINTS_WINDOW_S = 12.0

# fftest effect indices in linuxconsoleutils fftest.c
FFTEST_EFFECTS: Dict[int, Dict[str, Any]] = {
    0: {"key": "sine", "name": "Sine vibration", "ff_type": "FF_PERIODIC/FF_SINE", "required": True},
    1: {"key": "constant", "name": "Constant Force", "ff_type": "FF_CONSTANT", "required": True},
    2: {"key": "spring", "name": "Spring Condition", "ff_type": "FF_SPRING", "required": True},
    3: {"key": "damper", "name": "Damping Condition", "ff_type": "FF_DAMPER", "required": True},
    4: {"key": "strong_rumble", "name": "Strong Rumble", "ff_type": "FF_RUMBLE", "required": False},
    5: {"key": "weak_rumble", "name": "Weak Rumble", "ff_type": "FF_RUMBLE", "required": False},
}

# Run Constant before Spring so physical displacement excites Spring restoring force
FFTEST_RUN_ORDER = [1, 2, 0, 3, 4, 5]

TELEMETRY_RE = re.compile(
    r"^WHEEL,(-?\d+),"
    r"ACS,(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),"
    r"PEDALS,(-?\d+),(-?\d+),(-?\d+),"
    r"MCP,0x([01]+)$"
)
BANNER_RE = re.compile(r"Serial started - v([^\s\r\n]+)")

# Linux evdev constants
EV_SYN = 0x00
EV_KEY = 0x01
EV_ABS = 0x03
ABS_X = 0x00
ABS_Z = 0x02
ABS_RX = 0x03
ABS_RY = 0x04
EVIOCGABS_BASE = 0x80184540  # _IOR('E', 0x40 + axis, struct input_absinfo[24B])
INPUT_EVENT_FMT = "llHHi"
INPUT_EVENT_SIZE = struct.calcsize(INPUT_EVENT_FMT)
ABSINFO_FMT = "iiiiii"


@dataclasses.dataclass
class TelemetrySample:
    t_mono: float
    t_utc: str
    wheel_position: int
    acs_raw_adc: int
    acs_delta: int
    acs_target: int
    acs_current_duty: int
    acs_kp_q8: int
    acs_ki_q8: int
    acs_kd_q8: int
    pedals_accel: int
    pedals_brake: int
    pedals_clutch: int
    mcp_bits: str
    mcp_value: int


@dataclasses.dataclass
class CheckResult:
    name: str
    status: str  # PASS, FAIL, WARN, SKIP
    summary: str
    metrics: Dict[str, Any] = dataclasses.field(default_factory=dict)


def utc_now_iso() -> str:
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")


def parse_telemetry_line(line: str, t_mono: float, t_utc: str) -> Optional[TelemetrySample]:
    match = TELEMETRY_RE.match(line.strip())
    if not match:
        return None
    groups = match.groups()
    mcp_bits = groups[11]
    return TelemetrySample(
        t_mono=t_mono,
        t_utc=t_utc,
        wheel_position=int(groups[0]),
        acs_raw_adc=int(groups[1]),
        acs_delta=int(groups[2]),
        acs_target=int(groups[3]),
        acs_current_duty=int(groups[4]),
        acs_kp_q8=int(groups[5]),
        acs_ki_q8=int(groups[6]),
        acs_kd_q8=int(groups[7]),
        pedals_accel=int(groups[8]),
        pedals_brake=int(groups[9]),
        pedals_clutch=int(groups[10]),
        mcp_bits=mcp_bits,
        mcp_value=int(mcp_bits, 2),
    )


def parse_build_memory(output: str) -> Dict[str, Any]:
    stats: Dict[str, Any] = {}
    flash_match = re.search(
        r"Sketch uses (\d+) bytes \((\d+)%\) of program storage space\. Maximum is (\d+) bytes",
        output,
    )
    if flash_match:
        stats["flash_bytes"] = int(flash_match.group(1))
        stats["flash_percent"] = int(flash_match.group(2))
        stats["flash_max_bytes"] = int(flash_match.group(3))

    ram_match = re.search(
        r"Global variables use (\d+) bytes \((\d+)%\) of dynamic memory.*?Maximum is (\d+) bytes",
        output,
        re.DOTALL,
    )
    if ram_match:
        stats["sram_bytes"] = int(ram_match.group(1))
        stats["sram_percent"] = int(ram_match.group(2))
        stats["sram_max_bytes"] = int(ram_match.group(3))
    return stats


def parse_fftest_probe_output(output: str) -> Tuple[Dict[int, bool], Dict[int, str], List[str]]:
    """Parse fftest startup upload output to determine supported vs errored effect IDs."""
    supported: Dict[int, bool] = {idx: True for idx in FFTEST_EFFECTS}
    errors: Dict[int, str] = {}
    lines = [line.strip() for line in output.splitlines() if line.strip()]

    err_keywords = ("error", "invalid argument", "function not implemented", "not supported", "failed", "cannot")
    last_seen_idx: Optional[int] = None

    def infer_indices(low_line: str) -> List[int]:
        idx_match = re.search(r"effects?\[(\d+)\]|effect\s*#?(\d+)", low_line)
        if idx_match:
            idx = int(idx_match.group(1) or idx_match.group(2))
            return [idx] if idx in supported else []
        if "rumble" in low_line:
            return [4, 5]
        if "sine" in low_line or "periodic" in low_line:
            return [0]
        if "constant" in low_line:
            return [1]
        if "spring" in low_line:
            return [2]
        if "damper" in low_line or "damping" in low_line:
            return [3]
        return []

    for line in lines:
        low = line.lower()
        inferred = infer_indices(low)
        if len(inferred) == 1:
            last_seen_idx = inferred[0]

        has_error = any(k in low for k in err_keywords)
        has_ok = bool(re.search(r"\bok\b\s*(\(id\s*-?\d+\))?", low))

        if has_ok and not has_error and last_seen_idx is not None:
            last_seen_idx = None
            continue

        if has_error:
            targets = inferred if inferred else ([last_seen_idx] if last_seen_idx is not None else [])
            for idx in targets:
                supported[idx] = False
                errors.setdefault(idx, line)
            last_seen_idx = None

    return supported, errors, lines


def run_cmd(
    cmd: List[str],
    cwd: Optional[str] = None,
    timeout: Optional[int] = None,
    check: bool = False,
) -> subprocess.CompletedProcess:
    proc = subprocess.run(
        cmd,
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=timeout,
    )
    if check and proc.returncode != 0:
        raise RuntimeError(f"Command failed ({proc.returncode}): {' '.join(cmd)}\n{proc.stdout}")
    return proc


def read_text_file(path: str) -> str:
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            return fh.read().strip()
    except OSError:
        return ""


def get_os_pretty_name() -> str:
    os_release = read_text_file("/etc/os-release")
    for line in os_release.splitlines():
        if line.startswith("PRETTY_NAME="):
            return line.split("=", 1)[1].strip().strip('"')
    return platform.platform()


def parse_gitmodules(repo_root: str) -> List[Dict[str, str]]:
    path = os.path.join(repo_root, ".gitmodules")
    if not os.path.isfile(path):
        return []
    modules: List[Dict[str, str]] = []
    current: Optional[Dict[str, str]] = None
    with open(path, "r", encoding="utf-8") as fh:
        for raw in fh:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            m = re.match(r'^\[submodule\s+"([^"]+)"\]$', line)
            if m:
                current = {"name": m.group(1)}
                modules.append(current)
            elif "=" in line and current is not None:
                k, v = [p.strip() for p in line.split("=", 1)]
                current[k] = v
    return modules


def get_gitlink_commit(repo_root: str, sub_path: str) -> Optional[str]:
    proc = run_cmd(["git", "ls-tree", "HEAD", sub_path], cwd=repo_root)
    if proc.returncode != 0:
        return None
    for line in proc.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 4 and parts[1] == "commit":
            return parts[2]
    return None


def verify_and_align_submodules(
    repo_root: str,
    fix_submodules: bool,
) -> Tuple[CheckResult, Dict[str, Any]]:
    modules = parse_gitmodules(repo_root)
    details: Dict[str, Any] = {}
    problems: List[str] = []

    if fix_submodules:
        run_cmd(["git", "submodule", "sync", "--recursive"], cwd=repo_root, check=True)
        run_cmd(["git", "submodule", "update", "--init", "--recursive"], cwd=repo_root, check=True)

    for mod in modules:
        sub_path = mod.get("path", "")
        full_path = os.path.join(repo_root, sub_path)
        expected = get_gitlink_commit(repo_root, sub_path)
        info: Dict[str, Any] = {
            "expected": expected,
            "configured_branch": mod.get("branch"),
        }
        if not os.path.isdir(full_path) or not os.path.exists(os.path.join(full_path, ".git")):
            problems.append(f"{sub_path}: not initialized")
            info["actual"] = None
            details[sub_path] = info
            continue

        head_proc = run_cmd(["git", "-C", full_path, "rev-parse", "HEAD"])
        actual = head_proc.stdout.strip() if head_proc.returncode == 0 else None
        status_proc = run_cmd(["git", "-C", full_path, "status", "--porcelain"])
        dirty = bool(status_proc.stdout.strip())
        info["actual"] = actual
        info["dirty"] = dirty

        if expected and actual != expected:
            problems.append(f"{sub_path}: HEAD {actual or 'unknown'} != expected {expected}")
        if dirty:
            problems.append(f"{sub_path}: working tree has uncommitted changes")

        if sub_path == "lib/ArduinoJoystickWithFFBLibrary":
            ver = read_text_file(os.path.join(full_path, "version.info"))
            ffb_desc = read_text_file(os.path.join(full_path, "src", "FFBDescriptor.h"))
            has_start_delay = "ENABLE_START_DELAY 1" in ffb_desc
            info["version_info"] = ver
            info["has_start_delay"] = has_start_delay
            if not has_start_delay:
                problems.append(f"{sub_path}: ENABLE_START_DELAY 1 missing in src/FFBDescriptor.h")
            if ver and ver != f"v{FIRMWARE_TARGET_VERSION}":
                problems.append(f"{sub_path}: version.info is '{ver}', expected 'v{FIRMWARE_TARGET_VERSION}'")

        details[sub_path] = info

    if problems:
        return (
            CheckResult(
                name="Submodule Verification",
                status="FAIL",
                summary="; ".join(problems) + " (re-run with --fix-submodules or run git submodule update --init --recursive)",
                metrics=details,
            ),
            details,
        )

    return (
        CheckResult(
            name="Submodule Verification",
            status="PASS",
            summary=f"All {len(modules)} submodules match expected commits and ArduinoJoystickWithFFBLibrary is v{FIRMWARE_TARGET_VERSION} with StartDelay.",
            metrics=details,
        ),
        details,
    )


def find_usb_device_root(sys_dev_path: str) -> Optional[str]:
    """Walk sysfs parent chain from a tty or input device to its USB device directory (containing idVendor)."""
    cur = os.path.realpath(sys_dev_path)
    for _ in range(10):
        if os.path.isfile(os.path.join(cur, "idVendor")) and os.path.isfile(os.path.join(cur, "idProduct")):
            return cur
        parent = os.path.dirname(cur)
        if parent == cur:
            break
        cur = parent
    return None


def list_arduino_serial_candidates() -> List[Dict[str, str]]:
    candidates: List[Dict[str, str]] = []
    tty_dir = "/sys/class/tty"
    if not os.path.isdir(tty_dir):
        return candidates
    for name in sorted(os.listdir(tty_dir)):
        if not (name.startswith("ttyACM") or name.startswith("ttyUSB")):
            continue
        dev_node = f"/dev/{name}"
        sys_dev = os.path.join(tty_dir, name, "device")
        usb_root = find_usb_device_root(sys_dev)
        vid = read_text_file(os.path.join(usb_root, "idVendor")).lower() if usb_root else ""
        pid = read_text_file(os.path.join(usb_root, "idProduct")).lower() if usb_root else ""
        product = read_text_file(os.path.join(usb_root, "product")) if usb_root else ""
        if vid in ARDUINO_VIDS or "leonardo" in product.lower():
            candidates.append(
                {
                    "port": dev_node,
                    "vid": vid,
                    "pid": pid,
                    "product": product,
                    "usb_root": usb_root or "",
                }
            )
    return candidates


def list_ff_input_candidates(preferred_usb_root: Optional[str] = None) -> List[Dict[str, Any]]:
    candidates: List[Dict[str, Any]] = []
    input_dir = "/sys/class/input"
    if not os.path.isdir(input_dir):
        return candidates
    for name in sorted(os.listdir(input_dir)):
        if not name.startswith("event"):
            continue
        sys_input_dev = os.path.join(input_dir, name, "device")
        ff_caps = read_text_file(os.path.join(sys_input_dev, "capabilities", "ff"))
        if not ff_caps:
            continue
        try:
            ff_val = int(ff_caps.replace(" ", ""), 16)
        except ValueError:
            ff_val = 0
        if ff_val == 0:
            continue
        vid = read_text_file(os.path.join(sys_input_dev, "id", "vendor")).lower()
        pid = read_text_file(os.path.join(sys_input_dev, "id", "product")).lower()
        dev_name = read_text_file(os.path.join(sys_input_dev, "name"))
        usb_root = find_usb_device_root(sys_input_dev) or ""
        score = 0
        if preferred_usb_root and usb_root == preferred_usb_root:
            score += 100
        if vid in ARDUINO_VIDS:
            score += 50
        if "leonardo" in dev_name.lower() or "arduino" in dev_name.lower():
            score += 20
        candidates.append(
            {
                "event": f"/dev/input/{name}",
                "name": dev_name,
                "vid": vid,
                "pid": pid,
                "ff_caps": ff_caps,
                "abs_caps": read_text_file(os.path.join(sys_input_dev, "capabilities", "abs")),
                "key_caps": read_text_file(os.path.join(sys_input_dev, "capabilities", "key")),
                "usb_root": usb_root,
                "score": score,
            }
        )
    candidates.sort(key=lambda item: item["score"], reverse=True)
    return candidates


def wait_for_devices(
    explicit_port: Optional[str],
    explicit_event: Optional[str],
    require_event: bool = True,
    timeout_s: float = 15.0,
) -> Tuple[str, Optional[Dict[str, Any]]]:
    deadline = time.monotonic() + timeout_s
    last_port: Optional[str] = None
    last_usb_root: Optional[str] = None
    last_event_cand: Optional[Dict[str, Any]] = None

    while time.monotonic() < deadline:
        if explicit_port:
            if os.path.exists(explicit_port):
                last_port = explicit_port
                tty_name = os.path.basename(explicit_port)
                last_usb_root = find_usb_device_root(f"/sys/class/tty/{tty_name}/device")
        else:
            serials = list_arduino_serial_candidates()
            if serials:
                last_port = serials[0]["port"]
                last_usb_root = serials[0]["usb_root"] or None

        if last_port and os.path.exists(last_port):
            port_rw = os.access(last_port, os.R_OK | os.W_OK)
            if not require_event:
                if port_rw or (deadline - time.monotonic()) < 1.0:
                    return last_port, None
                time.sleep(0.2)
                continue

            if explicit_event:
                if os.path.exists(explicit_event):
                    cands = [c for c in list_ff_input_candidates() if c["event"] == explicit_event]
                    if cands:
                        last_event_cand = cands[0]
            else:
                cands = list_ff_input_candidates(last_usb_root)
                matching = [
                    c for c in cands
                    if (last_usb_root and c["usb_root"] == last_usb_root)
                    or c["vid"] in ARDUINO_VIDS
                ]
                if matching:
                    last_event_cand = matching[0]

            if last_event_cand is not None:
                ev_rw = os.access(last_event_cand["event"], os.R_OK | os.W_OK)
                # Allow udev a brief window to apply dialout/input permissions after node creation
                if (port_rw and ev_rw) or (deadline - time.monotonic()) < 1.5:
                    return last_port, last_event_cand
        time.sleep(0.25)

    if not last_port:
        raise RuntimeError(f"Timed out waiting for Arduino Leonardo serial port ({explicit_port or '/dev/ttyACM*'}).")
    raise RuntimeError(
        f"Serial port {last_port} is present, but timed out waiting for FF-capable input event node "
        f"({explicit_event or 'matching Arduino Leonardo with non-zero capabilities/ff'})."
    )


def ensure_rw_access(path: str, group_hint: str) -> None:
    if not os.access(path, os.R_OK | os.W_OK):
        raise PermissionError(
            f"Insufficient R/W permissions for {path}. "
            f"Add your user to the '{group_hint}' group (e.g. sudo usermod -aG {group_hint} $USER) "
            f"and re-login, or adjust udev permissions."
        )


class SerialMonitor:
    """Background 115200 8N1 raw CDC serial reader using Python stdlib termios."""

    def __init__(self, port: str, raw_log_path: str, csv_log_path: str) -> None:
        self.port = port
        self.raw_log_path = raw_log_path
        self.csv_log_path = csv_log_path
        self._fd: Optional[int] = None
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self.samples: List[TelemetrySample] = []
        self.raw_lines: List[Tuple[float, str, str]] = []
        self.banner_version: Optional[str] = None
        self.read_error: Optional[str] = None

    def start(self) -> None:
        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        # Raw 8N1, 115200 baud, no hardware/software flow control
        attrs[0] &= ~(
            termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
            | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON | termios.IXOFF
        )
        attrs[1] &= ~termios.OPOST
        attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
        attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
        attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIFLUSH)
        # Explicitly assert DTR/RTS so ATmega32U4 USB CDC knows host is connected
        try:
            dtr_rts = struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS)
            fcntl.ioctl(fd, termios.TIOCMBIS, dtr_rts)
        except OSError:
            pass

        self._fd = fd
        self._thread = threading.Thread(target=self._run, name="SerialMonitor", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        assert self._fd is not None
        buf = bytearray()
        with open(self.raw_log_path, "w", encoding="utf-8") as raw_fh, open(
            self.csv_log_path, "w", encoding="utf-8", newline=""
        ) as csv_fh:
            writer = csv.writer(csv_fh)
            writer.writerow([
                "t_mono", "t_utc", "wheel_position", "acs_raw_adc", "acs_delta",
                "acs_target", "acs_current_duty", "acs_kp_q8", "acs_ki_q8",
                "acs_kd_q8", "pedals_accel", "pedals_brake", "pedals_clutch",
                "mcp_bits", "mcp_value",
            ])
            raw_fh.flush()
            csv_fh.flush()

            while not self._stop_event.is_set():
                try:
                    rlist, _, _ = select.select([self._fd], [], [], 0.1)
                except OSError as exc:
                    self.read_error = str(exc)
                    break
                if not rlist:
                    continue
                try:
                    chunk = os.read(self._fd, 4096)
                except OSError as exc:
                    if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                        continue
                    self.read_error = str(exc)
                    break
                if not chunk:
                    time.sleep(0.05)
                    continue
                buf.extend(chunk)
                while b"\n" in buf:
                    raw_line, _, rest = buf.partition(b"\n")
                    buf = bytearray(rest)
                    line = raw_line.decode("utf-8", errors="replace").rstrip("\r")
                    t_mono = time.monotonic()
                    t_utc = utc_now_iso()
                    raw_fh.write(f"{t_utc} [{t_mono:.3f}] {line}\n")
                    raw_fh.flush()

                    banner_m = BANNER_RE.search(line)
                    sample = parse_telemetry_line(line, t_mono, t_utc)
                    with self._lock:
                        self.raw_lines.append((t_mono, t_utc, line))
                        if banner_m:
                            self.banner_version = banner_m.group(1)
                        if sample is not None:
                            self.samples.append(sample)
                    if sample is not None:
                        writer.writerow([
                            f"{sample.t_mono:.6f}", sample.t_utc, sample.wheel_position,
                            sample.acs_raw_adc, sample.acs_delta, sample.acs_target,
                            sample.acs_current_duty, sample.acs_kp_q8, sample.acs_ki_q8,
                            sample.acs_kd_q8, sample.pedals_accel, sample.pedals_brake,
                            sample.pedals_clutch, sample.mcp_bits, sample.mcp_value,
                        ])
                        csv_fh.flush()

    def snapshot_samples(self, t_start: float, t_end: Optional[float] = None) -> List[TelemetrySample]:
        with self._lock:
            return [
                s for s in self.samples
                if s.t_mono >= t_start and (t_end is None or s.t_mono <= t_end)
            ]

    def latest_sample(self) -> Optional[TelemetrySample]:
        with self._lock:
            return self.samples[-1] if self.samples else None

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = None


class EvdevMonitor:
    """Non-blocking Linux evdev reader + EVIOCGABS snapshot helper using stdlib struct/ioctl."""

    def __init__(self, event_path: str) -> None:
        self.event_path = event_path
        self._fd: Optional[int] = None
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self.abs_events: List[Tuple[float, int, int]] = []  # (t_mono, code, value)
        self.key_events: List[Tuple[float, int, int]] = []  # (t_mono, code, value)
        self.latest_abs: Dict[int, int] = {}
        self.latest_keys: Dict[int, int] = {}
        self.read_error: Optional[str] = None

    def start(self) -> None:
        self._fd = os.open(self.event_path, os.O_RDONLY | os.O_NONBLOCK)
        for code in (ABS_X, ABS_Z, ABS_RX, ABS_RY):
            info = self.get_abs_info(code)
            if info is not None:
                self.latest_abs[code] = info["value"]
        self._thread = threading.Thread(target=self._run, name="EvdevMonitor", daemon=True)
        self._thread.start()

    def get_abs_info(self, axis_code: int) -> Optional[Dict[str, int]]:
        if self._fd is None:
            return None
        buf = bytearray(struct.calcsize(ABSINFO_FMT))
        try:
            fcntl.ioctl(self._fd, EVIOCGABS_BASE + axis_code, buf)
        except OSError:
            return None
        val, minimum, maximum, fuzz, flat, res = struct.unpack(ABSINFO_FMT, buf)
        return {
            "value": val,
            "min": minimum,
            "max": maximum,
            "fuzz": fuzz,
            "flat": flat,
            "resolution": res,
        }

    def _run(self) -> None:
        assert self._fd is not None
        while not self._stop_event.is_set():
            try:
                rlist, _, _ = select.select([self._fd], [], [], 0.1)
            except OSError as exc:
                self.read_error = str(exc)
                break
            if not rlist:
                continue
            try:
                data = os.read(self._fd, INPUT_EVENT_SIZE * 64)
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    continue
                self.read_error = str(exc)
                break
            t_mono = time.monotonic()
            for offset in range(0, len(data) - (len(data) % INPUT_EVENT_SIZE), INPUT_EVENT_SIZE):
                _, _, ev_type, code, value = struct.unpack_from(INPUT_EVENT_FMT, data, offset)
                with self._lock:
                    if ev_type == EV_ABS:
                        self.latest_abs[code] = value
                        self.abs_events.append((t_mono, code, value))
                    elif ev_type == EV_KEY:
                        self.latest_keys[code] = value
                        self.key_events.append((t_mono, code, value))

    def snapshot_abs(self, axis_code: int, t_start: float, t_end: Optional[float] = None) -> List[int]:
        with self._lock:
            vals = [
                v for (t, c, v) in self.abs_events
                if c == axis_code and t >= t_start and (t_end is None or t <= t_end)
            ]
        if not vals:
            info = self.get_abs_info(axis_code)
            if info is not None:
                vals.append(info["value"])
        return vals

    def snapshot_keys(self, t_start: float, t_end: Optional[float] = None) -> List[Tuple[int, int]]:
        with self._lock:
            return [
                (c, v) for (t, c, v) in self.key_events
                if t >= t_start and (t_end is None or t <= t_end)
            ]

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._fd is not None:
            try:
                os.close(self._fd)
            except OSError:
                pass
            self._fd = None


class FftestPtySession:
    """Drives interactive fftest inside a pseudo-terminal so prompts/errors flush immediately."""

    def __init__(self, event_path: str) -> None:
        self.event_path = event_path
        self.proc: Optional[subprocess.Popen] = None
        self.master_fd: Optional[int] = None
        self.output_chunks: List[str] = []

    def start(self) -> None:
        master_fd, slave_fd = pty.openpty()
        # Disable echo on PTY slave to keep output clean
        attrs = termios.tcgetattr(slave_fd)
        attrs[3] &= ~termios.ECHO
        termios.tcsetattr(slave_fd, termios.TCSANOW, attrs)

        self.master_fd = master_fd
        self.proc = subprocess.Popen(
            ["fftest", self.event_path],
            stdin=slave_fd,
            stdout=slave_fd,
            stderr=slave_fd,
            close_fds=True,
        )
        os.close(slave_fd)

    def read_until(
        self,
        needle: str,
        timeout_s: float = 5.0,
        case_insensitive: bool = False,
    ) -> Tuple[str, bool]:
        assert self.master_fd is not None
        deadline = time.monotonic() + timeout_s
        buf = ""
        target = needle.lower() if case_insensitive else needle

        def matched(text: str) -> bool:
            return (target in text.lower()) if case_insensitive else (target in text)

        while time.monotonic() < deadline:
            remaining = max(0.05, deadline - time.monotonic())
            rlist, _, _ = select.select([self.master_fd], [], [], min(0.15, remaining))
            if rlist:
                try:
                    chunk = os.read(self.master_fd, 4096)
                except OSError as exc:
                    if exc.errno == errno.EIO:
                        break
                    raise
                if not chunk:
                    break
                text = chunk.decode("utf-8", errors="replace")
                buf += text
                self.output_chunks.append(text)
                if matched(buf):
                    return buf, True
            if self.proc is not None and self.proc.poll() is not None:
                # Drain any remaining bytes
                while True:
                    r2, _, _ = select.select([self.master_fd], [], [], 0.05)
                    if not r2:
                        break
                    try:
                        chunk = os.read(self.master_fd, 4096)
                    except OSError:
                        break
                    if not chunk:
                        break
                    text = chunk.decode("utf-8", errors="replace")
                    buf += text
                    self.output_chunks.append(text)
                return buf, matched(buf)
        return buf, matched(buf)

    def send_line(self, text: str) -> None:
        assert self.master_fd is not None
        os.write(self.master_fd, (text + "\n").encode("utf-8"))

    def close(self) -> int:
        rc = -1
        try:
            if self.proc is not None and self.proc.poll() is None and self.master_fd is not None:
                try:
                    self.send_line("-1")
                    rc = self.proc.wait(timeout=3.0)
                except Exception:
                    self.proc.terminate()
                    try:
                        rc = self.proc.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        self.proc.kill()
                        rc = self.proc.wait(timeout=2.0)
            elif self.proc is not None:
                rc = self.proc.returncode
        finally:
            if self.master_fd is not None:
                # Drain final output
                try:
                    while True:
                        rlist, _, _ = select.select([self.master_fd], [], [], 0.05)
                        if not rlist:
                            break
                        chunk = os.read(self.master_fd, 4096)
                        if not chunk:
                            break
                        self.output_chunks.append(chunk.decode("utf-8", errors="replace"))
                except OSError:
                    pass
                try:
                    os.close(self.master_fd)
                except OSError:
                    pass
                self.master_fd = None
        return rc

    def full_output(self) -> str:
        return "".join(self.output_chunks)


def summarize_samples(samples: List[TelemetrySample], zero_adc: int) -> Dict[str, Any]:
    if not samples:
        return {"count": 0}
    positions = [s.wheel_position for s in samples]
    targets = [s.acs_target for s in samples]
    duties = [s.acs_current_duty for s in samples]
    deltas = [s.acs_delta for s in samples]
    raws = [s.acs_raw_adc for s in samples]
    target_offsets = [abs(t - zero_adc) for t in targets]
    return {
        "count": len(samples),
        "wheel_min": min(positions),
        "wheel_max": max(positions),
        "wheel_span": max(positions) - min(positions),
        "wheel_max_abs": max(abs(p) for p in positions),
        "acs_raw_min": min(raws),
        "acs_raw_max": max(raws),
        "acs_delta_min": min(deltas),
        "acs_delta_max": max(deltas),
        "acs_delta_max_abs": max(abs(d) for d in deltas),
        "acs_target_min": min(targets),
        "acs_target_max": max(targets),
        "acs_target_span": max(targets) - min(targets),
        "acs_target_max_offset_from_zero": max(target_offsets),
        "acs_duty_min": min(duties),
        "acs_duty_max": max(duties),
        "acs_duty_max_abs": max(abs(d) for d in duties),
    }


def evaluate_effect_run(
    effect_id: int,
    active_samples: List[TelemetrySample],
    settle_samples: List[TelemetrySample],
    abs_x_values: List[int],
    zero_adc: int,
    expect_motor_power: bool,
    fftest_rc: int,
    fftest_out: str,
) -> CheckResult:
    meta = FFTEST_EFFECTS[effect_id]
    stats = summarize_samples(active_samples, zero_adc)
    settle_stats = summarize_samples(settle_samples, zero_adc)
    abs_span = (max(abs_x_values) - min(abs_x_values)) if abs_x_values else 0

    metrics: Dict[str, Any] = {
        "effect_id": effect_id,
        "effect_name": meta["name"],
        "ff_type": meta["ff_type"],
        "fftest_exit_code": fftest_rc,
        "active": stats,
        "settle": settle_stats,
        "evdev_abs_x_samples": len(abs_x_values),
        "evdev_abs_x_span": abs_span,
    }

    failures: List[str] = []
    warnings: List[str] = []

    if fftest_rc != 0:
        failures.append(f"fftest exited with {fftest_rc}")
    if "now playing" not in fftest_out.lower():
        warnings.append("did not observe 'Now Playing' confirmation in fftest output")

    if stats.get("count", 0) < 3:
        failures.append(f"insufficient serial telemetry frames during active window ({stats.get('count', 0)})")
        return CheckResult(name=f"FFB Effect {effect_id}: {meta['name']}", status="FAIL", summary="; ".join(failures), metrics=metrics)

    if stats["acs_delta_max_abs"] >= ACS_SHUTOFF_DELTA:
        failures.append(f"ACS overcurrent shutoff threshold reached (|delta|={stats['acs_delta_max_abs']} >= {ACS_SHUTOFF_DELTA})")

    # Verify clean stop after fftest -1 (accounting for active virtual endstops)
    if settle_stats.get("count", 0) == 0:
        warnings.append("no serial samples captured during post-effect settle window")
    else:
        last_settle = settle_samples[-1]
        if last_settle.wheel_position > ENCODER_MAX_VALUE:
            if last_settle.acs_target <= zero_adc:
                failures.append(
                    f"wheel settled past +endstop ({last_settle.wheel_position} > {ENCODER_MAX_VALUE}) "
                    f"but acs_target did not apply positive pushback ({last_settle.acs_target} vs {zero_adc})"
                )
            else:
                warnings.append(
                    f"wheel settled past +endstop ({last_settle.wheel_position} > {ENCODER_MAX_VALUE}); "
                    "virtual endstop restoring force active"
                )
        elif last_settle.wheel_position < ENCODER_MIN_VALUE:
            if last_settle.acs_target >= zero_adc:
                failures.append(
                    f"wheel settled past -endstop ({last_settle.wheel_position} < {ENCODER_MIN_VALUE}) "
                    f"but acs_target did not apply negative pushback ({last_settle.acs_target} vs {zero_adc})"
                )
            else:
                warnings.append(
                    f"wheel settled past -endstop ({last_settle.wheel_position} < {ENCODER_MIN_VALUE}); "
                    "virtual endstop restoring force active"
                )
        else:
            if settle_stats["acs_duty_max_abs"] != 0 and last_settle.acs_current_duty != 0:
                failures.append(f"motor duty did not return to 0 after stopping effect (last={last_settle.acs_current_duty})")
            if abs(last_settle.acs_target - zero_adc) > 2:
                failures.append(
                    f"acs_target did not return to baseline zeroADC ({last_settle.acs_target} vs {zero_adc})"
                )

    if effect_id == 1:  # Constant Force
        if stats["acs_target_max_offset_from_zero"] < 20:
            failures.append(
                f"acs_target did not shift from zeroADC={zero_adc} "
                f"(max offset={stats['acs_target_max_offset_from_zero']})"
            )
        if stats["acs_duty_max_abs"] == 0:
            failures.append("acs_current_duty remained 0 during Constant Force")
        if expect_motor_power:
            if stats["wheel_span"] < 20:
                failures.append(f"wheel encoder span too small ({stats['wheel_span']} ticks < 20)")
            if abs_span <= 0:
                failures.append("Linux evdev ABS_X did not change during Constant Force")
            if stats["acs_delta_max_abs"] <= 5:
                warnings.append(f"ACS current delta stayed within noise deadband ({stats['acs_delta_max_abs']} <= 5)")
    elif effect_id == 0:  # Sine Vibration
        if stats["acs_target_span"] < 20:
            failures.append(f"acs_target spread too small for Sine ({stats['acs_target_span']} < 20)")
        if stats["acs_duty_max_abs"] == 0:
            failures.append("acs_current_duty remained 0 during Sine Vibration")
        if expect_motor_power and stats["wheel_span"] < 10 and stats["acs_delta_max_abs"] <= 5:
            warnings.append("no measurable encoder oscillation or current delta observed during Sine")
    elif effect_id == 2:  # Spring Condition
        if stats["wheel_max_abs"] <= SELFCENTER_DEADZONE:
            warnings.append(
                f"wheel remained near center (max |pos|={stats['wheel_max_abs']} <= {SELFCENTER_DEADZONE}); "
                "Spring restoring torque could not be excited"
            )
        else:
            if stats["acs_target_max_offset_from_zero"] < 5:
                failures.append(
                    f"wheel displaced (max |pos|={stats['wheel_max_abs']}) but acs_target stayed at zeroADC"
                )
            if stats["acs_duty_max_abs"] == 0:
                failures.append("wheel displaced during Spring but acs_current_duty remained 0")
    elif effect_id == 3:  # Damping Condition
        # In v1.1.0, Wheel.cpp leaves damperVelocity=0, so 0 torque is expected.
        metrics["note"] = "v1.1.0 Wheel.cpp does not populate damperVelocity; 0 torque is expected."

    if failures:
        status = "FAIL"
        summary = "; ".join(failures + warnings)
    elif warnings:
        status = "WARN"
        summary = "; ".join(warnings)
    else:
        status = "PASS"
        summary = (
            f"target=[{stats['acs_target_min']}..{stats['acs_target_max']}], "
            f"duty=[{stats['acs_duty_min']}..{stats['acs_duty_max']}], "
            f"wheel_span={stats['wheel_span']} ticks, evdev_ABS_X_span={abs_span}"
        )

    return CheckResult(name=f"FFB Effect {effect_id}: {meta['name']}", status=status, summary=summary, metrics=metrics)


def evaluate_endpoints_samples(
    samples: List[TelemetrySample],
    abs_x_values: List[int],
    zero_adc: int,
    expect_motor_power: bool,
) -> CheckResult:
    """Evaluate software virtual endstops (+/-3600) from idle serial telemetry and evdev ABS_X."""
    if not samples:
        return CheckResult(
            name="Software Endpoints (+/-3600)",
            status="FAIL",
            summary="No serial telemetry samples captured during software endpoints window.",
        )

    pos_over = [s for s in samples if s.wheel_position > ENCODER_MAX_VALUE]
    neg_over = [s for s in samples if s.wheel_position < ENCODER_MIN_VALUE]
    neg_shallow = [
        s for s in samples
        if (ENCODER_MIN_VALUE - ENDSTOP_SHALLOW_TICKS) <= s.wheel_position < ENCODER_MIN_VALUE
    ]
    inside = [s for s in samples if ENCODER_MIN_VALUE <= s.wheel_position <= ENCODER_MAX_VALUE]

    max_delta_abs = max(abs(s.acs_delta) for s in samples)
    pos_min = min(s.wheel_position for s in samples)
    pos_max = max(s.wheel_position for s in samples)
    abs_x_min = min(abs_x_values) if abs_x_values else None
    abs_x_max = max(abs_x_values) if abs_x_values else None

    metrics: Dict[str, Any] = {
        "sample_count": len(samples),
        "wheel_min": pos_min,
        "wheel_max": pos_max,
        "inside_count": len(inside),
        "pos_over_count": len(pos_over),
        "neg_over_count": len(neg_over),
        "neg_shallow_count": len(neg_shallow),
        "neg_shallow_min_target_offset": min((s.acs_target - zero_adc for s in neg_shallow), default=None),
        "neg_shallow_max_target_offset": max((s.acs_target - zero_adc for s in neg_shallow), default=None),
        "pos_max_target_offset": max((s.acs_target - zero_adc for s in pos_over), default=None),
        "neg_min_target_offset": min((s.acs_target - zero_adc for s in neg_over), default=None),
        "pos_max_duty_abs": max((abs(s.acs_current_duty) for s in pos_over), default=0),
        "neg_max_duty_abs": max((abs(s.acs_current_duty) for s in neg_over), default=0),
        "acs_delta_max_abs": max_delta_abs,
        "evdev_abs_x_min": abs_x_min,
        "evdev_abs_x_max": abs_x_max,
        "evdev_abs_x_samples": len(abs_x_values),
    }

    failures: List[str] = []
    warnings: List[str] = []

    if max_delta_abs >= ACS_SHUTOFF_DELTA:
        failures.append(f"ACS overcurrent shutoff threshold reached (|delta|={max_delta_abs} >= {ACS_SHUTOFF_DELTA})")

    if abs_x_max is not None and abs_x_max > ENCODER_MAX_VALUE:
        failures.append(f"evdev ABS_X exceeded +{ENCODER_MAX_VALUE} (max={abs_x_max}); HID clamping failed")
    if abs_x_min is not None and abs_x_min < ENCODER_MIN_VALUE:
        failures.append(f"evdev ABS_X dropped below {ENCODER_MIN_VALUE} (min={abs_x_min}); HID clamping failed")

    if inside:
        inside_max_offset = max(abs(s.acs_target - zero_adc) for s in inside)
        metrics["inside_max_target_offset"] = inside_max_offset
        if inside_max_offset > 2:
            warnings.append(
                f"acs_target shifted by up to {inside_max_offset} ADC counts while inside [{ENCODER_MIN_VALUE}, {ENCODER_MAX_VALUE}]"
            )

    if not pos_over:
        warnings.append(f"positive endstop (> {ENCODER_MAX_VALUE}) not reached (max={pos_max})")
    else:
        if max(s.acs_target - zero_adc for s in pos_over) <= 0:
            failures.append(
                f"wheel exceeded +{ENCODER_MAX_VALUE} (max={pos_max}) but acs_target did not shift positive"
            )
        if expect_motor_power and max(abs(s.acs_current_duty) for s in pos_over) == 0:
            failures.append(f"wheel exceeded +{ENCODER_MAX_VALUE} but acs_current_duty remained 0")
        if abs_x_max is not None and abs_x_max != ENCODER_MAX_VALUE:
            warnings.append(f"wheel exceeded +{ENCODER_MAX_VALUE} but evdev ABS_X max was {abs_x_max}")

    if not neg_over:
        warnings.append(f"negative endstop (< {ENCODER_MIN_VALUE}) not reached (min={pos_min})")
    else:
        if min(s.acs_target - zero_adc for s in neg_over) >= 0:
            failures.append(
                f"wheel dropped below {ENCODER_MIN_VALUE} (min={pos_min}) but acs_target did not shift negative"
            )
        if expect_motor_power and max(abs(s.acs_current_duty) for s in neg_over) == 0:
            failures.append(f"wheel dropped below {ENCODER_MIN_VALUE} but acs_current_duty remained 0")
        if abs_x_min is not None and abs_x_min != ENCODER_MIN_VALUE:
            warnings.append(f"wheel dropped below {ENCODER_MIN_VALUE} but evdev ABS_X min was {abs_x_min}")
        if neg_shallow:
            # Record for verifying Wheel.cpp:96 negative minimum-force clamp (-3609..-3601)
            metrics["note"] = (
                "Captured shallow negative endstop ticks (-3609..-3601); inspect "
                "neg_shallow_max_target_offset to verify minimum-force clamp symmetry vs +3601..+3609."
            )

    if failures:
        status = "FAIL"
        summary = "; ".join(failures + warnings)
    elif warnings:
        status = "WARN"
        summary = "; ".join(warnings)
    else:
        status = "PASS"
        summary = (
            f"wheel=[{pos_min}..{pos_max}], ABS_X=[{abs_x_min}..{abs_x_max}], "
            f"+target_offset={metrics['pos_max_target_offset']}, "
            f"-target_offset={metrics['neg_min_target_offset']}"
        )

    return CheckResult(name="Software Endpoints (+/-3600)", status=status, summary=summary, metrics=metrics)


def run_interactive_endpoints_check(
    serial_mon: SerialMonitor,
    evdev_mon: EvdevMonitor,
    zero_adc: int,
    expect_motor_power: bool,
    window_s: float = DEFAULT_ENDPOINTS_WINDOW_S,
) -> CheckResult:
    print("\n==> Interactive Software Endpoints Check (+/-3600 ticks)")
    print(f"Rotate wheel past both +{ENCODER_MAX_VALUE} and {ENCODER_MIN_VALUE} ticks, then return near center.")
    input(f"Press ENTER when ready to start a {window_s:.0f}-second capture window...")
    t0 = time.monotonic()
    print(f"Capturing endpoints for {window_s:.0f} seconds — test both soft limits now...")
    time.sleep(window_s)
    t1 = time.monotonic()

    samples = serial_mon.snapshot_samples(t0, t1)
    abs_x = evdev_mon.snapshot_abs(ABS_X, t0, t1)
    return evaluate_endpoints_samples(samples, abs_x, zero_adc, expect_motor_power)


def run_interactive_inputs_check(
    serial_mon: SerialMonitor,
    evdev_mon: EvdevMonitor,
) -> CheckResult:
    print("\n==> Interactive Pedals & Shifter Check")
    print("Exercise Accelerator, Brake, Clutch pedals and shift through gears/toggles.")
    input("Press ENTER when ready to start a 10-second capture window...")
    t0 = time.monotonic()
    print("Capturing inputs for 10 seconds — move all pedals and toggle gears now...")
    time.sleep(10.0)
    t1 = time.monotonic()

    samples = serial_mon.snapshot_samples(t0, t1)
    key_events = evdev_mon.snapshot_keys(t0, t1)
    abs_rx = evdev_mon.snapshot_abs(ABS_RX, t0, t1)
    abs_ry = evdev_mon.snapshot_abs(ABS_RY, t0, t1)
    abs_z = evdev_mon.snapshot_abs(ABS_Z, t0, t1)

    if not samples:
        return CheckResult(
            name="Interactive Pedals & Shifter",
            status="FAIL",
            summary="No serial telemetry samples captured during input window.",
        )

    accel_span = max(s.pedals_accel for s in samples) - min(s.pedals_accel for s in samples)
    brake_span = max(s.pedals_brake for s in samples) - min(s.pedals_brake for s in samples)
    clutch_span = max(s.pedals_clutch for s in samples) - min(s.pedals_clutch for s in samples)
    mcp_values = {s.mcp_value for s in samples}

    rx_span = (max(abs_rx) - min(abs_rx)) if abs_rx else 0
    ry_span = (max(abs_ry) - min(abs_ry)) if abs_ry else 0
    z_span = (max(abs_z) - min(abs_z)) if abs_z else 0
    pressed_btns = sorted({code for code, val in key_events if val == 1})

    metrics = {
        "serial_accel_span": accel_span,
        "serial_brake_span": brake_span,
        "serial_clutch_span": clutch_span,
        "serial_distinct_mcp_states": len(mcp_values),
        "evdev_rx_span": rx_span,
        "evdev_ry_span": ry_span,
        "evdev_z_span": z_span,
        "evdev_pressed_buttons": pressed_btns,
    }
    warnings: List[str] = []
    if min(accel_span, brake_span, clutch_span) == 0:
        warnings.append("at least one pedal axis showed zero span in serial")
    if len(mcp_values) <= 1 or not pressed_btns:
        warnings.append("no shifter switch transitions detected")

    status = "WARN" if warnings else "PASS"
    summary = (
        f"Pedal spans (accel={accel_span}, brake={brake_span}, clutch={clutch_span}), "
        f"MCP states={len(mcp_values)}, evdev buttons pressed={len(pressed_btns)}"
    )
    if warnings:
        summary += " (" + "; ".join(warnings) + ")"
    return CheckResult(name="Interactive Pedals & Shifter", status=status, summary=summary, metrics=metrics)


def write_reports(out_dir: str, report_data: Dict[str, Any]) -> Tuple[str, str]:
    json_path = os.path.join(out_dir, "report.json")
    md_path = os.path.join(out_dir, "report.md")

    with open(json_path, "w", encoding="utf-8") as fh:
        json.dump(report_data, fh, indent=2)

    checks = report_data["checks"]
    counts = {
        s: sum(1 for c in checks if c["status"] == s)
        for s in ("PASS", "FAIL", "WARN", "SKIP")
    }
    overall = report_data["overall_status"]

    lines = [
        f"# GearShifterForMargus Linux Test Report (`v{FIRMWARE_TARGET_VERSION}`)",
        "",
        f"- **Overall Result**: **{overall}** (`PASS={counts['PASS']}`, `FAIL={counts['FAIL']}`, `WARN={counts['WARN']}`, `SKIP={counts['SKIP']}`)",
        f"- **Timestamp (UTC)**: `{report_data['timestamp_utc']}`",
        f"- **Git Commit**: `{report_data['git']['branch']}` @ `{report_data['git']['head']}`",
        f"- **Host OS / Kernel**: `{report_data['host']['os']}` / `{report_data['host']['kernel']}`",
        f"- **Tools**: `arduino-cli={report_data['host']['arduino_cli']}`, `fftest={report_data['host']['fftest']}`",
        f"- **Devices**: Serial `{report_data['devices'].get('port', 'N/A')}`, Event `{report_data['devices'].get('event', 'N/A')}` (`{report_data['devices'].get('event_name', 'N/A')}`)",
        "",
        "## Submodules",
        "",
        "| Submodule | Expected | Actual | Clean | Notes |",
        "|---|---|---|---|---|",
    ]
    for path, info in report_data.get("submodules", {}).items():
        notes = []
        if info.get("version_info"):
            notes.append(f"version={info['version_info']}")
        if "has_start_delay" in info:
            notes.append(f"StartDelay={info['has_start_delay']}")
        lines.append(
            f"| `{path}` | `{(info.get('expected') or '')[:10]}` | `{(info.get('actual') or '')[:10]}` | "
            f"{not info.get('dirty', True)} | {', '.join(notes) or '-'} |"
        )

    build_mem = report_data.get("build", {}).get("memory", {})
    if build_mem:
        lines.extend([
            "",
            "## Build Resource Usage",
            "",
            f"- **Flash**: {build_mem.get('flash_bytes', '?')} / {build_mem.get('flash_max_bytes', '?')} bytes ({build_mem.get('flash_percent', '?')}%)",
            f"- **SRAM**: {build_mem.get('sram_bytes', '?')} / {build_mem.get('sram_max_bytes', '?')} bytes ({build_mem.get('sram_percent', '?')}%)",
        ])

    lines.extend([
        "",
        "## Check Results",
        "",
        "| Check | Status | Summary |",
        "|---|---|---|",
    ])
    for chk in checks:
        lines.append(f"| {chk['name']} | **{chk['status']}** | {chk['summary']} |")

    lines.extend([
        "",
        "## Artifacts",
        "",
        "- `report.json`",
        "- `build.log`",
        "- `serial_raw.log`",
        "- `serial_telemetry.csv`",
        "- `fftest_output.log`",
        "",
    ])

    with open(md_path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines))

    return md_path, json_path


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Build, flash, and run automated fftest + serial + evdev verification for GearShifterForMargus v1.1.0."
    )
    parser.add_argument("--repo-root", default=os.getcwd(), help="Repository root path")
    parser.add_argument("--port", default=None, help="Arduino serial port (auto-detected if omitted)")
    parser.add_argument("--event", default=None, help="Linux input event node (auto-detected if omitted)")
    parser.add_argument("--duration", type=float, default=2.5, help="Active seconds per fftest effect (default: 2.5)")
    parser.add_argument("--csv-interval-ms", type=int, default=37, help="DebugManager CSV interval in ms (default: 37)")
    parser.add_argument("--no-build", action="store_true", help="Skip arduino-cli compile")
    parser.add_argument("--no-upload", action="store_true", help="Skip arduino-cli upload")
    parser.add_argument("--no-motor-power", action="store_true", help="Do not fail if wheel encoder/current stay idle")
    parser.add_argument("--with-endpoints", action="store_true", help="Run interactive software endpoints (+/-3600) verification")
    parser.add_argument("--endpoints-window-s", type=float, default=DEFAULT_ENDPOINTS_WINDOW_S, help="Capture seconds for --with-endpoints (default: 12)")
    parser.add_argument("--with-inputs", action="store_true", help="Run interactive pedal & shifter verification")
    parser.add_argument("--fix-submodules", action="store_true", help="Sync and update submodules before checks")
    parser.add_argument("--yes", action="store_true", help="Skip physical wheel-motion safety prompt")
    parser.add_argument("--out-dir", default=None, help="Output directory for report and logs")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    repo_root = os.path.abspath(args.repo_root)
    sketch_dir = os.path.join(repo_root, DEFAULT_SKETCH_DIR)
    build_dir = os.path.join(repo_root, DEFAULT_BUILD_DIR)

    ts = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%d_%H%M%SZ")
    out_dir = os.path.abspath(args.out_dir or os.path.join(repo_root, "test_results", f"{ts}_v{FIRMWARE_TARGET_VERSION}"))
    os.makedirs(out_dir, exist_ok=True)

    build_log_path = os.path.join(out_dir, "build.log")
    serial_raw_path = os.path.join(out_dir, "serial_raw.log")
    serial_csv_path = os.path.join(out_dir, "serial_telemetry.csv")
    fftest_log_path = os.path.join(out_dir, "fftest_output.log")

    checks: List[CheckResult] = []
    report_data: Dict[str, Any] = {
        "timestamp_utc": utc_now_iso(),
        "firmware_target_version": FIRMWARE_TARGET_VERSION,
        "git": {},
        "host": {
            "os": get_os_pretty_name(),
            "kernel": platform.release(),
            "python": platform.python_version(),
            "arduino_cli": "unavailable",
            "fftest": shutil.which("fftest") or "unavailable",
        },
        "submodules": {},
        "devices": {},
        "build": {},
        "checks": [],
        "overall_status": "FAIL",
    }

    git_head = run_cmd(["git", "rev-parse", "HEAD"], cwd=repo_root).stdout.strip()
    git_branch = run_cmd(["git", "rev-parse", "--abbrev-ref", "HEAD"], cwd=repo_root).stdout.strip()
    report_data["git"] = {"head": git_head, "branch": git_branch}

    serial_mon: Optional[SerialMonitor] = None
    evdev_mon: Optional[EvdevMonitor] = None
    active_fftest: Optional[FftestPtySession] = None
    fftest_logs: List[str] = []
    aborted = False

    def handle_signal(signum: int, _frame: Any) -> None:
        nonlocal aborted
        aborted = True
        print(f"\n[!] Received signal {signum}; stopping fftest and cleaning up...", file=sys.stderr)
        if active_fftest is not None:
            active_fftest.close()
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    try:
        # 1. Tooling preflight
        print("==> 1/6 Checking prerequisites and submodules...")
        if not shutil.which("fftest"):
            raise RuntimeError("'fftest' not found in PATH (install linuxconsoletools / joystick).")
        if not args.no_build or not args.no_upload:
            if not shutil.which("arduino-cli"):
                raise RuntimeError("'arduino-cli' not found in PATH.")
            acli_ver = run_cmd(["arduino-cli", "version"]).stdout.strip().splitlines()[0]
            report_data["host"]["arduino_cli"] = acli_ver
            cores_proc = run_cmd(["arduino-cli", "core", "list"])
            if "arduino:avr" not in cores_proc.stdout:
                raise RuntimeError("arduino:avr core is not installed (run 'make setup' or 'arduino-cli core install arduino:avr').")

        sub_check, sub_details = verify_and_align_submodules(repo_root, args.fix_submodules)
        checks.append(sub_check)
        report_data["submodules"] = sub_details
        print(f"    Submodules: {sub_check.status} - {sub_check.summary}")
        if sub_check.status == "FAIL":
            raise RuntimeError(sub_check.summary)

        # Check wheel safety before touching motor/upload
        if not args.yes:
            print("\n[SAFETY WARNING] This test uploads firmware and drives the steering wheel motor via fftest.")
            print("Ensure the wheel is centered, cables are clear, and hands/objects are clear of rotation.")
            resp = input("Type 'y' or press ENTER to continue (Ctrl+C to abort): ").strip().lower()
            if resp not in ("", "y", "yes"):
                raise RuntimeError("Aborted by user at safety confirmation.")

        # 2. Build firmware
        if args.no_build:
            checks.append(CheckResult("Firmware Build", "SKIP", "Skipped via --no-build"))
        else:
            print("==> 2/6 Compiling firmware with DEBUG=1...")
            extra_flags = f"-DDEBUG=1 -DCSV_OUTPUT_INTERVAL_MS={args.csv_interval_ms}"
            build_cmd = [
                "arduino-cli", "compile",
                "--clean",
                "--build-path", build_dir,
                "--build-property", f"compiler.cpp.extra_flags={extra_flags}",
                "--build-property", f"compiler.c.extra_flags={extra_flags}",
                sketch_dir,
            ]
            bproc = run_cmd(build_cmd, cwd=repo_root)
            with open(build_log_path, "w", encoding="utf-8") as fh:
                fh.write("$ " + " ".join(build_cmd) + "\n\n" + bproc.stdout)
            mem_stats = parse_build_memory(bproc.stdout)
            report_data["build"] = {"command": build_cmd, "returncode": bproc.returncode, "memory": mem_stats}
            if bproc.returncode != 0:
                checks.append(CheckResult("Firmware Build", "FAIL", f"arduino-cli compile failed (see {build_log_path})", mem_stats))
                raise RuntimeError("Firmware compilation failed.")
            checks.append(
                CheckResult(
                    "Firmware Build",
                    "PASS",
                    f"Compiled cleanly (Flash {mem_stats.get('flash_percent', '?')}%, SRAM {mem_stats.get('sram_percent', '?')}%)",
                    mem_stats,
                )
            )
            print(f"    Build OK: Flash {mem_stats.get('flash_bytes', '?')}B ({mem_stats.get('flash_percent', '?')}%), SRAM {mem_stats.get('sram_bytes', '?')}B ({mem_stats.get('sram_percent', '?')}%)")

        # 3. Upload & USB enumeration
        if args.no_upload:
            print("==> 3/6 Skipping upload (--no-upload); discovering devices...")
            port, event_info = wait_for_devices(args.port, args.event, require_event=True, timeout_s=10.0)
            checks.append(CheckResult("Firmware Upload", "SKIP", f"Skipped via --no-upload; detected {port} and {event_info['event']}"))
        else:
            print("==> 3/6 Detecting board and uploading firmware...")
            upload_port, _ = wait_for_devices(args.port, None, require_event=False, timeout_s=10.0)
            ensure_rw_access(upload_port, "dialout")
            upload_cmd = [
                "arduino-cli", "upload",
                "-p", upload_port,
                "--fqbn", "arduino:avr:leonardo",
                "--input-dir", build_dir,
                sketch_dir,
            ]
            uproc = run_cmd(upload_cmd, cwd=repo_root)
            with open(build_log_path, "a", encoding="utf-8") as fh:
                fh.write("\n\n$ " + " ".join(upload_cmd) + "\n\n" + uproc.stdout)
            if uproc.returncode != 0:
                checks.append(CheckResult("Firmware Upload", "FAIL", f"arduino-cli upload failed on {upload_port}"))
                raise RuntimeError(f"Firmware upload failed on {upload_port}.")
            print("    Upload succeeded; waiting for USB CDC + HID re-enumeration...")
            time.sleep(1.5)
            port, event_info = wait_for_devices(args.port, args.event, require_event=True, timeout_s=15.0)
            checks.append(CheckResult("Firmware Upload", "PASS", f"Uploaded via {upload_port}; enumerated {port} and {event_info['event']}"))

        assert event_info is not None
        event_path = event_info["event"]
        ensure_rw_access(port, "dialout")
        ensure_rw_access(event_path, "input")
        report_data["devices"] = {
            "port": port,
            "event": event_path,
            "event_name": event_info["name"],
            "vid": event_info["vid"],
            "pid": event_info["pid"],
            "ff_caps": event_info["ff_caps"],
            "abs_caps": event_info["abs_caps"],
            "key_caps": event_info["key_caps"],
        }
        print(f"    Serial: {port} | Input: {event_path} ({event_info['name']})")

        # 4. Open serial + evdev monitors & capture idle baseline
        print("==> 4/6 Capturing serial boot & idle baseline (2.0 s)...")
        serial_mon = SerialMonitor(port, serial_raw_path, serial_csv_path)
        serial_mon.start()
        evdev_mon = EvdevMonitor(event_path)
        evdev_mon.start()

        t_base_start = time.monotonic()
        time.sleep(2.2)
        t_base_end = time.monotonic()
        base_samples = serial_mon.snapshot_samples(t_base_start, t_base_end)

        if serial_mon.banner_version and serial_mon.banner_version != FIRMWARE_TARGET_VERSION:
            checks.append(
                CheckResult(
                    "Serial Boot & Baseline",
                    "FAIL",
                    f"Boot banner version '{serial_mon.banner_version}' != expected '{FIRMWARE_TARGET_VERSION}'",
                )
            )
            raise RuntimeError("Firmware version mismatch in serial banner.")

        if len(base_samples) < 5:
            checks.append(
                CheckResult(
                    "Serial Boot & Baseline",
                    "FAIL",
                    f"Too few telemetry frames in idle baseline ({len(base_samples)} < 5); ensure DEBUG=1 firmware is flashed",
                )
            )
            raise RuntimeError("Serial telemetry stream unavailable.")

        zero_adc = int(round(statistics.median(s.acs_target for s in base_samples)))
        base_stats = summarize_samples(base_samples, zero_adc)
        banner_note = (
            f"banner=v{serial_mon.banner_version}"
            if serial_mon.banner_version
            else "banner=not observed (already past 5s boot window)"
        )
        if base_stats["acs_delta_max_abs"] >= ACS_SHUTOFF_DELTA:
            checks.append(
                CheckResult(
                    "Serial Boot & Baseline",
                    "FAIL",
                    f"ACS delta {base_stats['acs_delta_max_abs']} >= shutoff threshold {ACS_SHUTOFF_DELTA} at idle",
                    base_stats,
                )
            )
            raise RuntimeError("ACS shutoff triggered during baseline.")

        base_status = "WARN" if base_stats["acs_duty_max_abs"] != 0 else "PASS"
        checks.append(
            CheckResult(
                "Serial Boot & Baseline",
                base_status,
                f"{len(base_samples)} frames, {banner_note}, zeroADC={zero_adc}, "
                f"wheel_pos={base_samples[-1].wheel_position}, duty_max_abs={base_stats['acs_duty_max_abs']}",
                base_stats,
            )
        )
        print(f"    Baseline OK: zeroADC={zero_adc}, wheel_pos={base_samples[-1].wheel_position}, frames={len(base_samples)}")

        # 5. Probe fftest capabilities & execute each effect
        print("==> 5/6 Probing fftest effect uploads...")
        probe_sess = FftestPtySession(event_path)
        active_fftest = probe_sess
        probe_sess.start()
        probe_out, saw_prompt = probe_sess.read_until("Enter effect number", timeout_s=6.0)
        probe_rc = probe_sess.close()
        active_fftest = None
        fftest_logs.append("=== PROBE RUN ===\n" + probe_sess.full_output())
        supported_map, upload_errors, _ = parse_fftest_probe_output(probe_sess.full_output())

        missing_required = [
            f"{idx}:{FFTEST_EFFECTS[idx]['name']}"
            for idx, meta in FFTEST_EFFECTS.items()
            if meta["required"] and not supported_map.get(idx, False)
        ]
        probe_metrics = {"supported": supported_map, "errors": upload_errors, "saw_prompt": saw_prompt, "rc": probe_rc}
        if not saw_prompt or missing_required:
            checks.append(
                CheckResult(
                    "fftest Capability & Effect Upload",
                    "FAIL",
                    f"Prompt={saw_prompt}; missing required effects={missing_required}; errors={upload_errors}",
                    probe_metrics,
                )
            )
            if not saw_prompt:
                raise RuntimeError(f"fftest failed to reach interactive prompt on {event_path} (see {fftest_log_path}).")
        else:
            supported_names = [FFTEST_EFFECTS[i]["name"] for i in sorted(FFTEST_EFFECTS) if supported_map.get(i)]
            checks.append(
                CheckResult(
                    "fftest Capability & Effect Upload",
                    "PASS",
                    f"Uploaded cleanly: {', '.join(supported_names)}",
                    probe_metrics,
                )
            )
            print(f"    Uploaded effects: {', '.join(supported_names)}")

        print("==> 6/6 Running fftest effects while verifying serial & evdev...")
        for eff_id in FFTEST_RUN_ORDER:
            meta = FFTEST_EFFECTS[eff_id]
            if not supported_map.get(eff_id, False):
                checks.append(
                    CheckResult(
                        f"FFB Effect {eff_id}: {meta['name']}",
                        "SKIP",
                        f"Not supported/uploaded by driver ({upload_errors.get(eff_id, 'skipped')})",
                    )
                )
                continue

            print(f"    Running effect {eff_id} ({meta['name']}) for {args.duration:.1f}s...")
            sess = FftestPtySession(event_path)
            active_fftest = sess
            sess.start()
            _, got_prompt = sess.read_until("Enter effect number", timeout_s=6.0)
            if not got_prompt:
                rc = sess.close()
                active_fftest = None
                fftest_logs.append(f"\n=== EFFECT {eff_id} ({meta['name']}) ===\n" + sess.full_output())
                checks.append(
                    CheckResult(f"FFB Effect {eff_id}: {meta['name']}", "FAIL", "fftest did not reach interactive prompt")
                )
                continue

            t_eff_start = time.monotonic()
            sess.send_line(str(eff_id))
            sess.read_until("playing", timeout_s=0.5, case_insensitive=True)
            remaining = args.duration - (time.monotonic() - t_eff_start)
            if remaining > 0:
                time.sleep(remaining)
            t_eff_end = time.monotonic()

            rc = sess.close()
            active_fftest = None
            t_settle_start = time.monotonic()
            time.sleep(1.2)
            t_settle_end = time.monotonic()

            eff_out = sess.full_output()
            fftest_logs.append(f"\n=== EFFECT {eff_id} ({meta['name']}) ===\n" + eff_out)

            active_samples = serial_mon.snapshot_samples(t_eff_start, t_eff_end)
            settle_samples = serial_mon.snapshot_samples(t_settle_start, t_settle_end)
            abs_x_vals = evdev_mon.snapshot_abs(ABS_X, t_eff_start, t_eff_end)

            res = evaluate_effect_run(
                effect_id=eff_id,
                active_samples=active_samples,
                settle_samples=settle_samples,
                abs_x_values=abs_x_vals,
                zero_adc=zero_adc,
                expect_motor_power=not args.no_motor_power,
                fftest_rc=rc,
                fftest_out=eff_out,
            )
            checks.append(res)
            print(f"      -> {res.status}: {res.summary}")

        if args.with_endpoints:
            checks.append(
                run_interactive_endpoints_check(
                    serial_mon,
                    evdev_mon,
                    zero_adc=zero_adc,
                    expect_motor_power=not args.no_motor_power,
                    window_s=args.endpoints_window_s,
                )
            )

        if args.with_inputs:
            checks.append(run_interactive_inputs_check(serial_mon, evdev_mon))

    except KeyboardInterrupt:
        checks.append(CheckResult("Execution", "FAIL", "Interrupted by user/signal"))
    except Exception as exc:
        checks.append(CheckResult("Runner Error", "FAIL", str(exc)))
        print(f"[ERROR] {exc}", file=sys.stderr)
    finally:
        if active_fftest is not None:
            active_fftest.close()
        if evdev_mon is not None:
            evdev_mon.stop()
        if serial_mon is not None:
            serial_mon.stop()
        with open(fftest_log_path, "w", encoding="utf-8") as fh:
            fh.write("\n".join(fftest_logs))

    report_data["checks"] = [dataclasses.asdict(c) for c in checks]
    has_fail = aborted or any(c.status == "FAIL" for c in checks) or not checks
    report_data["overall_status"] = "FAIL" if has_fail else "PASS"

    md_path, json_path = write_reports(out_dir, report_data)
    print(f"\n==> Test run complete: {report_data['overall_status']}")
    print(f"    Markdown report: {md_path}")
    print(f"    JSON report:     {json_path}")
    return 1 if has_fail else 0


if __name__ == "__main__":
    sys.exit(main())
