# Linux Test Plan (`test/linux-1.1.0`)

Test plan for verifying **GearShifterForMargus `v1.1.0`** on Linux using `arduino-cli`, `fftest`, USB CDC serial telemetry, and Linux `evdev`.

---

## 1. Scope & Constraints

### ATmega32U4 Memory Budget
- **Release (`DEBUG=0`):** ~23,790 / 28,672 bytes Flash (**82%**), ~1,804 / 2,560 bytes SRAM (**70%**)
- **Test build (`DEBUG=1 -DCSV_OUTPUT_INTERVAL_MS=37`):** ~24,946 / 28,672 bytes Flash (**87%**), ~1,868 / 2,560 bytes SRAM (**72%**)

Because of limited Flash/SRAM on the Arduino Leonardo, **not all USB HID PID effects are implemented or required in `v1.1.0`**. Full effect coverage is intentionally deferred to **`v1.3`**.

### In Scope (`v1.1.0`)
- Cross-platform build & submodule verification (`ArduinoJoystickWithFFBLibrary` at `v1.1.0` with `ENABLE_START_DELAY 1`).
- USB CDC serial + FF-capable Linux `evdev` enumeration (`hid-pidff`).
- Idle baseline & ACS712 current telemetry check.
- `fftest` effect upload probe and runtime verification for core effects:
  - **Constant Force (`1`)**
  - **Spring Condition (`2`)**
  - **Sine Vibration (`0`)**
- **Software virtual endpoints (`-3600` / `+3600` ticks)** — HID axis clamping, restoring force polarity, motor drive, and return-to-baseline behavior (via `--with-endpoints`).
- Optional interactive **Pedals & Shifter** input verification (via `--with-inputs`).

### Deferred to `v1.3`
- Behavioral verification of **Damper Condition (`3`)** (`Wheel.cpp` currently leaves `damperVelocity = 0`, so 0 torque is expected in `v1.1.0`).
- **Strong Rumble (`4`)** and **Weak Rumble (`5`)** behavioral assertions (upload probe only when supported).
- Additional PID effect types beyond the ATmega32U4 `v1.1.0` budget.

---

## 2. Prerequisites

```bash
# Install system tools (Ubuntu/Debian)
sudo apt install make joystick

# Grant serial and input device access (log out/in or run newgrp afterward)
sudo usermod -aG dialout,input "$USER"

# Ensure arduino-cli and AVR core are installed
make setup
```

Verify submodules match the expected commits:
```bash
git submodule status
```

---

## 3. Running Tests

### Offline Unit Tests (no hardware required)
```bash
python3 -m unittest discover -s scripts -p "test_*.py" -v
```

### Hardware Test Suite (Arduino Leonardo connected)
```bash
# Core FFB + serial + evdev checks
make test-linux

# Include software endpoints (+/-3600) and pedals/shifter checks
./scripts/linux_ffb_test.sh --with-endpoints --with-inputs
```

Useful flags in [scripts/linux_ffb_runner.py](../scripts/linux_ffb_runner.py):
- `--no-build` / `--no-upload`: reuse already-flashed `DEBUG=1` firmware.
- `--no-motor-power`: allow running without motor supply power (disables encoder-motion failures).
- `--with-endpoints`: run the interactive `±3600` virtual endstop capture window.
- `--endpoints-window-s <sec>`: capture duration for `--with-endpoints` (default: `12`).
- `--with-inputs`: run the 10-second interactive pedal & shifter capture window.
- `--port <dev>` / `--event <dev>`: override auto-detection.
- `--yes`: skip interactive wheel-motion safety confirmation.

---

## 4. Automated Test Steps (`linux_ffb_runner.py`)

1. **Preflight & Submodules:** Verify `fftest`, `arduino-cli`, `arduino:avr` core, gitlink commits for all 4 submodules, and `ArduinoJoystickWithFFBLibrary` `v1.1.0` + `ENABLE_START_DELAY 1`. Prompt for physical wheel safety confirmation.
2. **Firmware Build:** Clean compile with `-DDEBUG=1 -DCSV_OUTPUT_INTERVAL_MS=37` into `build/`, recording Flash/SRAM usage.
3. **Upload & Enumeration:** Auto-detect Leonardo (`VID 2341`/`2a03`), check R/W permissions, upload, wait for USB CDC serial and FF-capable `/dev/input/event*`.
4. **Serial Boot & Idle Baseline (2.2s):** Read `115200 8N1` CDC stream, check optional boot banner version `v1.1.0`, require `>= 5` frames, compute `zeroADC = median(acs_target)`, verify `|acs_delta| < 300`, warn if `duty != 0`.
5. **Capability Probe:** Drive `fftest` via PTY and parse upload results for effects `0..5`. Effects `0..3` are checked as required uploads; `4..5` are optional.
6. **Effect Execution (`[1, 2, 0, 3, 4, 5]`):**
   - Run **Constant (`1`)** before **Spring (`2`)** so displacement can excite Spring restoring torque.
   - Each effect runs for `--duration` (default `2.5s`) followed by a `1.2s` settle window.
   - **Constant (`1`):** `acs_target` offset `>= 20`, `duty != 0`, and (with motor power) `wheel_span >= 20` and `evdev ABS_X` changes.
   - **Sine (`0`):** `acs_target_span >= 20`, `duty != 0`, warn if no motion/current delta observed.
   - **Spring (`2`):** Warn if wheel stays within `SELFCENTER_DEADZONE` (`20`); otherwise require `acs_target` shift `>= 5` and `duty != 0`.
   - **Damper (`3`), Rumble (`4`, `5`):** Run for upload/stability/settle verification; full behavioral validation deferred to `v1.3`.
   - **Settle check:** If wheel ends inside `[-3600, 3600]`, require `duty == 0` and `|acs_target - zeroADC| <= 2`. If parked past either virtual endstop, verify restoring force points back toward center and emit a `WARN` rather than a false `FAIL`.

---

## 5. Software Endpoints Verification (`--with-endpoints`)

Validates `ENCODER_MIN_VALUE = -3600` and `ENCODER_MAX_VALUE = 3600` from [Wheel.h](../main_sketch_GearStickForMargus/Wheel.h) and [Wheel.cpp](../main_sketch_GearStickForMargus/Wheel.cpp):

| Condition | Expected HID `evdev ABS_X` | Expected `acs_target` vs `zeroADC` | Expected Motor Duty |
|---|---|---|---|
| `-3600 <= pos <= +3600` (idle, `SELFCENTER_ON=0`) | Tracks `pos` 1:1 | `within ±2` ADC counts | `0` |
| `pos > +3600` | Clamped at `+3600` | Shifts **positive** (saturates at `+MAX_FORCES = +250` around `+3650`) | Non-zero (pushes CCW) |
| `pos < -3600` | Clamped at `-3600` | Shifts **negative** (saturates at `-MAX_FORCES = -250` around `-3650`) | Non-zero (pushes CW) |
| Any sample | — | — | Overcurrent guard: `\|acs_delta\| < 300` |

### Known Asymmetry to Verify on Hardware
In [Wheel.cpp](../main_sketch_GearStickForMargus/Wheel.cpp#L96), the negative endstop minimum-force clamp is currently written as:
```cpp
if (stopForce > (MAX_ENDPOINT_FORCES / 10)) stopForce = -(MAX_ENDPOINT_FORCES / 10);
```
Comparison of endstop force output (`MAX_ENDPOINT_FORCES = 500`, `ENDSTOP_WIDTH_TICKS = 100`, `MAX_FORCES = 250`):

| Overshoot (ticks) | Positive (`+3600 + d`) | Negative current (`-3600 - d`) | Negative with `-(MAX_ENDPOINT_FORCES / 10)` |
|---:|---:|---:|---:|
| 1 | `+50` | `-5` | `-50` |
| 5 | `+50` | `-25` | `-50` |
| 9 | `+50` | `-45` | `-50` |
| 10 | `+50` | `-50` | `-50` |
| 20 | `+100` | `-100` | `-100` |
| 50+ | `+250` | `-250` | `-250` |

This explains why normal travel past `-3610` works identically, while only the shallow band `-3609..-3601` lacks the minimum kick. When `--with-endpoints` captures samples in `-3609..-3601`, `report.json` records `neg_shallow_count`, `neg_shallow_min_target_offset`, and `neg_shallow_max_target_offset` for inspection.

---

## 6. Test Artifacts

Each run creates `test_results/<timestamp>_v1.1.0/` containing:
- `report.md` — human-readable summary and per-check table
- `report.json` — structured metrics and statuses (`PASS` / `FAIL` / `WARN` / `SKIP`)
- `build.log` — `arduino-cli` compile and upload output
- `serial_raw.log` — timestamped raw serial lines
- `serial_telemetry.csv` — parsed telemetry frames
- `fftest_output.log` — full PTY logs from probe and effect runs

---

## 7. Known Gaps / Follow-ups
- Release (`DEBUG=0`) firmware is not automatically re-flashed at the end of a `DEBUG=1` test run.
- `DebugManager.cpp` emits MCP bits as `0x` + unpadded binary (`Serial.print(..., BIN)`); the runner handles this with `0x([01]+)`.
- Full `hid-pidff` `dmesg` inspection and Damper/Rumble behavioral checks remain candidates for `v1.3`.
