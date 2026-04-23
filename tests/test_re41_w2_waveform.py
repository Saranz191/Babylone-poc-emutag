import importlib.util
import math
import sys
import types
import unittest
from pathlib import Path


def load_module():
    serial_stub = types.ModuleType("serial")
    serial_stub.EIGHTBITS = 8
    serial_stub.PARITY_NONE = "N"
    serial_stub.STOPBITS_ONE = 1

    class DummySerial:
        pass

    serial_stub.Serial = DummySerial
    sys.modules.setdefault("serial", serial_stub)

    module_path = Path(__file__).resolve().parents[1] / "re41_m2k_reqa_atqa_sync.py"
    spec = importlib.util.spec_from_file_location("re41_m2k_reqa_atqa_sync", module_path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


MODULE = load_module()


class Re41W2WaveformTests(unittest.TestCase):
    def test_resolve_tag_response_timing_uses_iso14443a_106k_values(self) -> None:
        timing = MODULE.resolve_tag_response_timing(106_000)
        self.assertEqual(timing.samples_per_bit, 128)
        self.assertEqual(timing.samples_per_half_bit, 64)
        self.assertEqual(timing.samples_per_subcarrier_cycle, 16)
        self.assertEqual(timing.subcarrier_cycles_per_half_bit, 4)
        self.assertEqual(timing.subcarrier_cycles_per_bit, 8)
        self.assertAlmostEqual(timing.bit_time_us, (128 / MODULE.CARRIER_FREQUENCY_HZ) * 1e6)

    def test_payload_bits_are_lsb_first_with_odd_parity_per_byte(self) -> None:
        payload_bits = MODULE.bits_with_odd_parity_lsb_first(bytes([0x04, 0x00]))
        self.assertEqual(
            payload_bits,
            [0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1],
        )

    def test_explicit_binary_payload_and_parity_keep_cli_bit_order(self) -> None:
        framed_bits = MODULE.build_tag_response_framed_bits_from_binary("1011000011110000", "10")
        self.assertEqual(
            framed_bits,
            [1, 0, 1, 1, 0, 0, 0, 0, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0],
        )

    def test_settings_from_args_rejects_invalid_binary_tag_payload(self) -> None:
        args = MODULE.parse_args(
            [
                "--mode",
                MODULE.MODE_TAG,
                "--tag-response-payload-binary",
                "1011000011110002",
                "--tag-response-parity-binary",
                "10",
            ]
        )
        with self.assertRaisesRegex(
            ValueError,
            "--tag-response-payload-binary must contain only 0 and 1 characters.",
        ):
            MODULE.settings_from_args(args)

    def test_settings_from_args_rejects_wrong_binary_parity_length(self) -> None:
        args = MODULE.parse_args(
            [
                "--mode",
                MODULE.MODE_TAG,
                "--tag-response-payload-binary",
                "1011000011110000",
                "--tag-response-parity-binary",
                "101",
            ]
        )
        with self.assertRaisesRegex(
            ValueError,
            "--tag-response-parity-binary must be exactly 2 bits long.",
        ):
            MODULE.settings_from_args(args)

    def test_settings_from_args_requires_both_binary_options(self) -> None:
        args = MODULE.parse_args(
            [
                "--mode",
                MODULE.MODE_TAG,
                "--tag-response-payload-binary",
                "1011000011110000",
            ]
        )
        with self.assertRaisesRegex(
            ValueError,
            "Binary tag-response mode requires both --tag-response-payload-binary and --tag-response-parity-binary.",
        ):
            MODULE.settings_from_args(args)

    def test_gate_pattern_contains_dft_sof_payload_and_eof(self) -> None:
        timing = MODULE.resolve_tag_response_timing(106_000)
        payload_bits, gate_levels, gate_pattern = MODULE.build_tag_response_gate_pattern(
            bytes([0x04, 0x00]),
            timing,
            MODULE.DEFAULT_FRAME_DELAY_FC,
        )

        self.assertEqual(payload_bits, MODULE.bits_with_odd_parity_lsb_first(bytes([0x04, 0x00])))
        self.assertEqual(gate_levels[:2], [1, 0])
        self.assertEqual(gate_levels[-2:], [0, 0])
        self.assertEqual(gate_pattern[: MODULE.DEFAULT_FRAME_DELAY_FC], [0] * MODULE.DEFAULT_FRAME_DELAY_FC)

        sof_start = MODULE.DEFAULT_FRAME_DELAY_FC
        sof_high = gate_pattern[sof_start: sof_start + timing.samples_per_half_bit]
        sof_low = gate_pattern[
            sof_start + timing.samples_per_half_bit: sof_start + (2 * timing.samples_per_half_bit)
        ]
        self.assertEqual(sof_high, [1] * timing.samples_per_half_bit)
        self.assertEqual(sof_low, [0] * timing.samples_per_half_bit)

        eof_samples = 2 * timing.samples_per_half_bit
        self.assertEqual(gate_pattern[-eof_samples:], [0] * eof_samples)

    def test_waveform_starts_sof_with_exact_four_cycle_burst(self) -> None:
        timing = MODULE.resolve_tag_response_timing(106_000)
        waveform = MODULE.generate_tag_response(
            bytes([0x04, 0x00]),
            106_000,
            frame_delay_fc=MODULE.DEFAULT_FRAME_DELAY_FC,
            gap_us=0.0,
        )
        sof_start = MODULE.DEFAULT_FRAME_DELAY_FC
        sof_burst = waveform[sof_start: sof_start + timing.samples_per_half_bit]
        sof_silence = waveform[
            sof_start + timing.samples_per_half_bit: sof_start + (2 * timing.samples_per_half_bit)
        ]
        self.assertEqual(
            sof_burst,
            MODULE.generate_square_subcarrier(
                timing.samples_per_half_bit,
                timing.samples_per_subcarrier_cycle,
            ),
        )
        self.assertEqual(sof_silence, [0] * timing.samples_per_half_bit)

    def test_default_frame_delay_is_nearest_carrier_count_to_86p4us(self) -> None:
        actual_dft_us = (MODULE.DEFAULT_FRAME_DELAY_FC / MODULE.CARRIER_FREQUENCY_HZ) * 1e6
        self.assertEqual(MODULE.DEFAULT_FRAME_DELAY_FC, 1172)
        self.assertTrue(math.isclose(actual_dft_us, 86.4, abs_tol=0.05))

    def test_noniso_w2_rate_uses_nearest_timing_instead_of_128_sample_bits(self) -> None:
        waveform = MODULE.generate_tag_response(
            bytes([0x04, 0x00]),
            106_000,
            frame_delay_fc=MODULE.DEFAULT_FRAME_DELAY_FC,
            gap_us=0.0,
            output_sample_rate_hz=7_500_000,
            allow_noniso_timing=True,
        )
        expected_dft_samples = round((MODULE.DEFAULT_FRAME_DELAY_FC / MODULE.CARRIER_FREQUENCY_HZ) * 7_500_000)
        self.assertEqual(waveform[:expected_dft_samples], [0] * expected_dft_samples)
        self.assertNotEqual(expected_dft_samples, MODULE.DEFAULT_FRAME_DELAY_FC)
        target_half_samples = (64 / MODULE.CARRIER_FREQUENCY_HZ) * 7_500_000
        self.assertTrue(math.isclose(target_half_samples, 35.39823, rel_tol=0, abs_tol=0.01))

    def test_default_w2_rate_prefers_75mhz_bench_path(self) -> None:
        self.assertEqual(MODULE.DEFAULT_W2_SAMPLE_RATE_HZ, 75_000_000)
        waveform = MODULE.generate_tag_response(
            bytes([0x04, 0x00]),
            106_000,
            frame_delay_fc=MODULE.DEFAULT_FRAME_DELAY_FC,
            gap_us=0.0,
            output_sample_rate_hz=MODULE.DEFAULT_W2_SAMPLE_RATE_HZ,
        )
        expected_dft_samples = round(
            (MODULE.DEFAULT_FRAME_DELAY_FC / MODULE.CARRIER_FREQUENCY_HZ) * MODULE.DEFAULT_W2_SAMPLE_RATE_HZ
        )
        self.assertEqual(waveform[:expected_dft_samples], [0] * expected_dft_samples)
        self.assertEqual(expected_dft_samples, 6482)

    def test_build_tag_pattern_uses_explicit_binary_path_without_hex_parity_generation(self) -> None:
        settings = MODULE.SyncSettings(
            mode=MODULE.MODE_TAG,
            tag_bytes_hex="not used in binary mode",
            tag_response_payload_binary="1011000011110000",
            tag_response_parity_binary="10",
            w2_sample_rate_hz=MODULE.CARRIER_FREQUENCY_HZ,
        )
        timing, pattern = MODULE.build_tag_pattern(settings, include_frame_delay=False)
        expected_bits = MODULE.build_tag_response_framed_bits_from_binary("1011000011110000", "10")
        _, gate_levels, _ = MODULE.build_tag_response_gate_pattern_from_framed_bits(
            expected_bits,
            timing,
            0,
        )
        observed_gate_levels = [
            pattern[level_index * timing.samples_per_half_bit]
            for level_index in range(len(gate_levels))
        ]
        self.assertEqual(observed_gate_levels, gate_levels)
        self.assertEqual(len(pattern), len(gate_levels) * timing.samples_per_half_bit)

    def test_build_device2_worker_command_preserves_binary_tag_response_options(self) -> None:
        settings = MODULE.SyncSettings(
            mode=MODULE.MODE_TAG,
            tag_response_payload_binary="1011000011110000",
            tag_response_parity_binary="10",
        )
        command = MODULE.build_device2_worker_command(settings)
        self.assertIn("--tag-response-payload-binary", command)
        self.assertIn("1011000011110000", command)
        self.assertIn("--tag-response-parity-binary", command)
        self.assertIn("10", command)


if __name__ == "__main__":
    unittest.main()
