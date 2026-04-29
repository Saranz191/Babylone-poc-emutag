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

    def test_resolve_tag_response_timing_uses_reference_212k_values(self) -> None:
        timing = MODULE.resolve_tag_response_timing(212_000)
        self.assertEqual(timing.samples_per_bit, 64)
        self.assertEqual(timing.samples_per_half_bit, 32)
        self.assertEqual(timing.samples_per_subcarrier_cycle, 16)
        self.assertEqual(timing.subcarrier_cycles_per_half_bit, 2)
        self.assertEqual(timing.subcarrier_cycles_per_bit, 4)
        self.assertAlmostEqual(timing.subcarrier_freq_hz, 847_500.0)
        self.assertAlmostEqual(timing.effective_data_rate_hz, 211_875.0)
        self.assertAlmostEqual(timing.bit_time_us, (64 / MODULE.CARRIER_FREQUENCY_HZ) * 1e6)

    def test_resolve_tag_response_timing_uses_bpsk_cycles_for_424k_and_848k(self) -> None:
        expected_values = {
            424_000: (32, 2, 423_750.0),
            848_000: (16, 1, 847_500.0),
        }
        for data_rate_hz, (samples_per_bit, cycles_per_bit, effective_rate_hz) in expected_values.items():
            with self.subTest(data_rate_hz=data_rate_hz):
                timing = MODULE.resolve_tag_response_timing(data_rate_hz)
                self.assertEqual(timing.samples_per_bit, samples_per_bit)
                self.assertEqual(timing.samples_per_subcarrier_cycle, 16)
                self.assertEqual(timing.subcarrier_cycles_per_bit, cycles_per_bit)
                self.assertAlmostEqual(timing.subcarrier_freq_hz, 847_500.0)
                self.assertAlmostEqual(timing.effective_data_rate_hz, effective_rate_hz)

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

    def test_settings_from_args_accepts_arbitrary_binary_stream(self) -> None:
        args = MODULE.parse_args(
            [
                "--mode",
                MODULE.MODE_TAG,
                "--tag-response-binary",
                "100010001100010001",
            ]
        )
        settings = MODULE.settings_from_args(args)
        self.assertEqual(settings.tag_response_binary, "100010001100010001")

    def test_settings_from_args_accepts_embedded_collision_symbol(self) -> None:
        args = MODULE.parse_args(
            [
                "--mode",
                MODULE.MODE_TAG,
                "--tag-response-binary",
                "10001C001100010001",
            ]
        )
        settings = MODULE.settings_from_args(args)
        self.assertEqual(settings.tag_response_binary, "10001C001100010001")

    def test_settings_from_args_rejects_invalid_arbitrary_binary_stream(self) -> None:
        args = MODULE.parse_args(
            [
                "--mode",
                MODULE.MODE_TAG,
                "--tag-response-binary",
                "10001000X",
            ]
        )
        with self.assertRaisesRegex(
            ValueError,
            "--tag-response-binary must contain only 0, 1, or C characters.",
        ):
            MODULE.settings_from_args(args)

    def test_settings_from_args_rejects_mixing_binary_stream_with_payload_parity_path(self) -> None:
        args = MODULE.parse_args(
            [
                "--mode",
                MODULE.MODE_TAG,
                "--tag-response-binary",
                "1010",
                "--tag-response-payload-binary",
                "1011000011110000",
                "--tag-response-parity-binary",
                "10",
            ]
        )
        with self.assertRaisesRegex(
            ValueError,
            "Use either --tag-response-binary or the --tag-response-payload-binary/--tag-response-parity-binary pair, not both.",
        ):
            MODULE.settings_from_args(args)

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

    def test_bpsk_waveform_payload_1001_uses_phase_per_bit(self) -> None:
        expected_cycles = {212_000: 4, 424_000: 2, 848_000: 1}
        for data_rate_hz, cycles_per_bit in expected_cycles.items():
            with self.subTest(data_rate_hz=data_rate_hz):
                timing = MODULE.resolve_tag_response_timing(data_rate_hz)
                waveform = MODULE.generate_tag_response_from_framed_bits(
                    MODULE.bits_from_binary_string("1001"),
                    data_rate_hz,
                    frame_delay_fc=0,
                    gap_us=0.0,
                )
                preamble = MODULE.generate_square_subcarrier(
                    MODULE.BPSK_SOF_PREAMBLE_SUBCARRIER_CYCLES * timing.samples_per_subcarrier_cycle,
                    timing.samples_per_subcarrier_cycle,
                )
                one_bit = MODULE.generate_square_subcarrier(
                    timing.samples_per_bit,
                    timing.samples_per_subcarrier_cycle,
                )
                zero_bit = MODULE.invert_waveform_levels(one_bit)

                self.assertEqual(timing.subcarrier_cycles_per_bit, cycles_per_bit)
                self.assertEqual(len(preamble), 512)
                self.assertEqual(waveform[: len(preamble)], preamble)
                sync_start = len(preamble)
                sync_end = sync_start + timing.samples_per_bit
                self.assertEqual(waveform[sync_start:sync_end], zero_bit)

                payload_start = sync_end
                payload_end = payload_start + (4 * timing.samples_per_bit)
                self.assertEqual(waveform[payload_start:payload_end], one_bit + zero_bit + zero_bit + one_bit)
                self.assertEqual(len(one_bit), timing.samples_per_bit)
                self.assertEqual(zero_bit, MODULE.invert_waveform_levels(one_bit))

    def test_bpsk_default_w2_rate_builds_phase_per_bit_pattern(self) -> None:
        for data_rate_hz, cycles_per_bit in ((212_000, 4), (424_000, 2), (848_000, 1)):
            with self.subTest(data_rate_hz=data_rate_hz):
                settings = MODULE.SyncSettings(
                    mode=MODULE.MODE_TAG,
                    tag_response_binary="1001",
                    data_rate_hz=data_rate_hz,
                    frame_delay_fc=2189,
                )
                timing, pattern = MODULE.build_tag_pattern(settings, include_frame_delay=True)
                expected_dft_samples = round((settings.frame_delay_fc / timing.sample_rate_hz) * settings.w2_sample_rate_hz)

                self.assertEqual(timing.subcarrier_cycles_per_bit, cycles_per_bit)
                self.assertEqual(pattern[:expected_dft_samples], [0] * expected_dft_samples)
                self.assertIn(1, pattern[expected_dft_samples:])

    def test_default_frame_delay_constant_is_positive(self) -> None:
        actual_dft_us = (MODULE.DEFAULT_FRAME_DELAY_FC / MODULE.CARRIER_FREQUENCY_HZ) * 1e6
        self.assertGreater(MODULE.DEFAULT_FRAME_DELAY_FC, 0)
        self.assertGreater(actual_dft_us, 0.0)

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
        self.assertGreater(expected_dft_samples, 0)

    def test_collision_symbol_uses_full_subcarrier_for_its_bit_only(self) -> None:
        timing = MODULE.resolve_tag_response_timing(106_000)
        framed_bits = MODULE.symbols_from_binary_string("10C")
        _, gate_levels, _ = MODULE.build_tag_response_gate_pattern_from_framed_bits(
            framed_bits,
            timing,
            0,
        )
        self.assertEqual(gate_levels, [1, 0, 1, 0, 0, 1, 1, 1, 0, 0])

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

    def test_build_tag_pattern_uses_arbitrary_binary_stream_without_auto_parity(self) -> None:
        settings = MODULE.SyncSettings(
            mode=MODULE.MODE_TAG,
            tag_response_binary="100010001100010001",
            w2_sample_rate_hz=MODULE.CARRIER_FREQUENCY_HZ,
        )
        timing, pattern = MODULE.build_tag_pattern(settings, include_frame_delay=False)
        _, gate_levels, _ = MODULE.build_tag_response_gate_pattern_from_framed_bits(
            MODULE.bits_from_binary_string("100010001100010001"),
            timing,
            0,
        )
        observed_gate_levels = [
            pattern[level_index * timing.samples_per_half_bit]
            for level_index in range(len(gate_levels))
        ]
        self.assertEqual(observed_gate_levels, gate_levels)

    def test_build_tag_pattern_uses_mixed_collision_symbols(self) -> None:
        settings = MODULE.SyncSettings(
            mode=MODULE.MODE_TAG,
            tag_response_binary="10001C001100010001",
            w2_sample_rate_hz=MODULE.CARRIER_FREQUENCY_HZ,
        )
        timing, pattern = MODULE.build_tag_pattern(settings, include_frame_delay=False)
        _, gate_levels, _ = MODULE.build_tag_response_gate_pattern_from_framed_bits(
            MODULE.symbols_from_binary_string("10001C001100010001"),
            timing,
            0,
        )
        observed_gate_levels = [
            pattern[level_index * timing.samples_per_half_bit]
            for level_index in range(len(gate_levels))
        ]
        self.assertEqual(observed_gate_levels, gate_levels)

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

    def test_build_device2_worker_command_preserves_arbitrary_binary_stream_symbols(self) -> None:
        settings = MODULE.SyncSettings(
            mode=MODULE.MODE_TAG,
            tag_response_binary="100010001100010001C",
        )
        command = MODULE.build_device2_worker_command(settings)
        self.assertIn("--tag-response-binary", command)
        self.assertIn("100010001100010001C", command)

    def test_build_device2_worker_command_preserves_212_timing_options(self) -> None:
        settings = MODULE.SyncSettings(
            mode=MODULE.MODE_TAG,
            tag_response_binary="1001",
            data_rate_hz=212_000,
            frame_delay_fc=2189,
            gap_us=3.5,
        )
        command = MODULE.build_device2_worker_command(settings)
        self.assertEqual(command[command.index("--data-rate") + 1], "212000")
        self.assertEqual(command[command.index("--frame-delay-fc") + 1], "2189")
        self.assertEqual(command[command.index("--gap-us") + 1], "3.5")


if __name__ == "__main__":
    unittest.main()
