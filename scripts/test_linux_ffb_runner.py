#!/usr/bin/env python3
"""Unit tests for linux_ffb_runner.py (runs without physical Arduino/Linux hardware)."""

import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import linux_ffb_runner as runner  # noqa: E402


class TestLinuxFfbRunner(unittest.TestCase):
    def test_parse_telemetry_line_binary_mcp(self) -> None:
        line = "WHEEL,-1245,ACS,515,3,580,-120,600,104,208,PEDALS,8500,2000,3000,MCP,0x1111111111111011"
        sample = runner.parse_telemetry_line(line, 10.5, "2026-12-28T12:00:00Z")
        self.assertIsNotNone(sample)
        assert sample is not None
        self.assertEqual(sample.wheel_position, -1245)
        self.assertEqual(sample.acs_raw_adc, 515)
        self.assertEqual(sample.acs_delta, 3)
        self.assertEqual(sample.acs_target, 580)
        self.assertEqual(sample.acs_current_duty, -120)
        self.assertEqual(sample.pedals_accel, 8500)
        self.assertEqual(sample.mcp_bits, "1111111111111011")
        self.assertEqual(sample.mcp_value, 0b1111111111111011)

    def test_parse_build_memory(self) -> None:
        sample_out = (
            "Sketch uses 21456 bytes (74%) of program storage space. Maximum is 28672 bytes.\n"
            "Global variables use 1420 bytes (55%) of dynamic memory, leaving 1140 bytes for local variables. Maximum is 2560 bytes.\n"
        )
        mem = runner.parse_build_memory(sample_out)
        self.assertEqual(mem["flash_bytes"], 21456)
        self.assertEqual(mem["flash_percent"], 74)
        self.assertEqual(mem["sram_bytes"], 1420)
        self.assertEqual(mem["sram_percent"], 55)

    def test_parse_fftest_probe_single_and_split_lines(self) -> None:
        output = "\n".join([
            "Device /dev/input/event12 opened",
            "Uploading effect #0 (Periodic sinusoidal) ... OK (id 0)",
            "Uploading effect #1 (Constant) ... OK (id 1)",
            "Uploading effect #2 (Spring) ... OK (id 2)",
            "Uploading effect #3 (Damper) ... OK (id 3)",
            "Uploading effect #4 (Strong rumble) ...",
            "Error: Invalid argument",
            "Upload effects[5]: Function not implemented",
            "Enter effect number, -1 to exit",
        ])
        supported, errors, _ = runner.parse_fftest_probe_output(output)
        self.assertTrue(supported[0])
        self.assertTrue(supported[1])
        self.assertTrue(supported[2])
        self.assertTrue(supported[3])
        self.assertFalse(supported[4])
        self.assertFalse(supported[5])
        self.assertIn(4, errors)
        self.assertIn(5, errors)

    def test_evaluate_constant_force_pass_and_fail(self) -> None:
        active = [
            runner.TelemetrySample(1.0 + i * 0.04, "t", i * 80, 520, 12, 580, 90, 600, 104, 208, 8500, 2000, 3000, "1111", 15)
            for i in range(10)
        ]
        settle = [
            runner.TelemetrySample(2.0 + i * 0.04, "t", 720, 513, 0, 513, 0, 600, 104, 208, 8500, 2000, 3000, "1111", 15)
            for i in range(4)
        ]
        ok = runner.evaluate_effect_run(
            effect_id=1,
            active_samples=active,
            settle_samples=settle,
            abs_x_values=[0, 200, 720],
            zero_adc=513,
            expect_motor_power=True,
            fftest_rc=0,
            fftest_out="Now Playing: Constant Force",
        )
        self.assertEqual(ok.status, "PASS")

        no_motion = runner.evaluate_effect_run(
            effect_id=1,
            active_samples=[
                runner.TelemetrySample(1.0 + i * 0.04, "t", 0, 513, 0, 580, 90, 600, 104, 208, 8500, 2000, 3000, "1111", 15)
                for i in range(6)
            ],
            settle_samples=settle,
            abs_x_values=[0, 0],
            zero_adc=513,
            expect_motor_power=True,
            fftest_rc=0,
            fftest_out="Now Playing: Constant Force",
        )
        self.assertEqual(no_motion.status, "FAIL")

    def test_evaluate_effect_settle_past_endstops(self) -> None:
        active = [
            runner.TelemetrySample(1.0 + i * 0.04, "t", 3500 + i * 24, 520, 12, 580, 90, 600, 104, 208, 8500, 2000, 3000, "1111", 15)
            for i in range(6)
        ]
        # Parked past +3600 with positive pushback active should WARN, not FAIL
        settle_pos = [
            runner.TelemetrySample(2.0 + i * 0.04, "t", 3620, 520, 10, 600, 80, 600, 104, 208, 8500, 2000, 3000, "1111", 15)
            for i in range(4)
        ]
        res_pos = runner.evaluate_effect_run(
            effect_id=1,
            active_samples=active,
            settle_samples=settle_pos,
            abs_x_values=[3500, 3600],
            zero_adc=513,
            expect_motor_power=True,
            fftest_rc=0,
            fftest_out="Now Playing: Constant Force",
        )
        self.assertEqual(res_pos.status, "WARN")
        self.assertIn("+endstop", res_pos.summary)

        # Parked past -3600 with WRONG (positive) pushback target should FAIL
        settle_neg_bad = [
            runner.TelemetrySample(2.0 + i * 0.04, "t", -3620, 520, 10, 600, 80, 600, 104, 208, 8500, 2000, 3000, "1111", 15)
            for i in range(4)
        ]
        res_neg_bad = runner.evaluate_effect_run(
            effect_id=1,
            active_samples=active,
            settle_samples=settle_neg_bad,
            abs_x_values=[3500, 3600],
            zero_adc=513,
            expect_motor_power=True,
            fftest_rc=0,
            fftest_out="Now Playing: Constant Force",
        )
        self.assertEqual(res_neg_bad.status, "FAIL")

    def test_evaluate_effect_sine_spring_and_overcurrent(self) -> None:
        settle_idle = [
            runner.TelemetrySample(2.0 + i * 0.04, "t", 0, 513, 0, 513, 0, 600, 104, 208, 8500, 2000, 3000, "1111", 15)
            for i in range(3)
        ]
        sine_active = [
            runner.TelemetrySample(1.0 + i * 0.04, "t", i * 5, 515, 6, 513 + (40 if i % 2 == 0 else -40), 50 if i % 2 == 0 else -50, 600, 104, 208, 8500, 2000, 3000, "1111", 15)
            for i in range(6)
        ]
        self.assertEqual(
            runner.evaluate_effect_run(0, sine_active, settle_idle, [0, 25], 513, True, 0, "Now Playing").status,
            "PASS",
        )
        spring_centered = [
            runner.TelemetrySample(1.0 + i * 0.04, "t", 5, 513, 0, 513, 0, 600, 104, 208, 8500, 2000, 3000, "1111", 15)
            for i in range(6)
        ]
        self.assertEqual(
            runner.evaluate_effect_run(2, spring_centered, settle_idle, [5], 513, True, 0, "Now Playing").status,
            "WARN",
        )
        overcurrent = [
            runner.TelemetrySample(1.0 + i * 0.04, "t", i * 20, 820, 307, 700, 150, 600, 104, 208, 8500, 2000, 3000, "1111", 15)
            for i in range(5)
        ]
        self.assertEqual(
            runner.evaluate_effect_run(1, overcurrent, settle_idle, [0, 80], 513, True, 0, "Now Playing").status,
            "FAIL",
        )

    def test_evaluate_endpoints_pass_warn_and_fail(self) -> None:
        def mk(t: float, pos: int, target: int, duty: int, delta: int = 10) -> runner.TelemetrySample:
            return runner.TelemetrySample(t, "t", pos, 513 + delta, delta, target, duty, 600, 104, 208, 8500, 2000, 3000, "1111", 15)

        full_pass = [
            mk(1.0, 0, 513, 0, 0),
            mk(1.2, 3620, 613, 90, 15),
            mk(1.4, -3605, 488, -30, -8),  # shallow negative sample captured
            mk(1.6, -3630, 363, -110, -20),
        ]
        ok = runner.evaluate_endpoints_samples(full_pass, [-3600, 0, 3600], zero_adc=513, expect_motor_power=True)
        self.assertEqual(ok.status, "PASS")
        self.assertEqual(ok.metrics["neg_shallow_count"], 1)
        self.assertEqual(ok.metrics["neg_shallow_max_target_offset"], -25)

        only_pos = [mk(1.0, 0, 513, 0, 0), mk(1.2, 3620, 613, 90, 15)]
        warn = runner.evaluate_endpoints_samples(only_pos, [0, 3600], zero_adc=513, expect_motor_power=True)
        self.assertEqual(warn.status, "WARN")
        self.assertIn("negative endstop", warn.summary)

        unclamped = runner.evaluate_endpoints_samples(full_pass, [-3650, 0, 3620], zero_adc=513, expect_motor_power=True)
        self.assertEqual(unclamped.status, "FAIL")
        self.assertIn("clamping failed", unclamped.summary)

        wrong_polarity = [
            mk(1.0, 0, 513, 0, 0),
            mk(1.2, 3620, 413, -90, -15),  # inverted on +endstop
            mk(1.4, -3620, 363, -90, -15),
        ]
        bad_pol = runner.evaluate_endpoints_samples(wrong_polarity, [-3600, 0, 3600], zero_adc=513, expect_motor_power=True)
        self.assertEqual(bad_pol.status, "FAIL")
        self.assertIn("did not shift positive", bad_pol.summary)

        oc = [mk(1.0, 3620, 613, 150, 305)]
        bad_oc = runner.evaluate_endpoints_samples(oc, [3600], zero_adc=513, expect_motor_power=True)
        self.assertEqual(bad_oc.status, "FAIL")
        self.assertIn("overcurrent", bad_oc.summary)

    def test_write_reports(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            report_data = {
                "timestamp_utc": "2026-12-28T12:00:00Z",
                "firmware_target_version": "1.1.0",
                "git": {"branch": "test/linux-1.1.0", "head": "abcdef123456"},
                "host": {"os": "Ubuntu 24.04", "kernel": "6.8.0", "arduino_cli": "1.0.0", "fftest": "/usr/bin/fftest"},
                "submodules": {"lib/ArduinoJoystickWithFFBLibrary": {"expected": "9e92959", "actual": "9e92959", "dirty": False, "version_info": "v1.1.0", "has_start_delay": True}},
                "devices": {"port": "/dev/ttyACM0", "event": "/dev/input/event5", "event_name": "Arduino Leonardo"},
                "build": {"memory": {"flash_bytes": 21000, "flash_max_bytes": 28672, "flash_percent": 73, "sram_bytes": 1400, "sram_max_bytes": 2560, "sram_percent": 54}},
                "checks": [{"name": "Submodule Verification", "status": "PASS", "summary": "OK", "metrics": {}}],
                "overall_status": "PASS",
            }
            md_path, json_path = runner.write_reports(tmp, report_data)
            self.assertTrue(os.path.isfile(md_path))
            self.assertTrue(os.path.isfile(json_path))


if __name__ == "__main__":
    unittest.main()
