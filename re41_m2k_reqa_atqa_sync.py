#!/usr/bin/env python3
"""Single-file RE41 + ADALM2000 REQA/ATQA synchronization CLI."""

from __future__ import annotations

import argparse
import ctypes
import math
import os
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Sequence

try:
    import serial
except ImportError:
    print("pyserial is required. Install it with: py -3.11 -m pip install pyserial")
    raise SystemExit(1)


CARRIER_FREQUENCY_HZ = 13_560_000
TAG_ANALOG_OUTPUT_CHANNEL = 1
BIAS_ANALOG_OUTPUT_CHANNEL = 0
DEFAULT_PORT = "COM3"
DEFAULT_SERIAL_TIMEOUT_S = 1.0
DEFAULT_COMMAND_DELAY_S = 0.05
DEFAULT_LOOP_DELAY_S = 0.5
DEFAULT_PORT_OPEN_DELAY_S = 0.3
DEFAULT_SETUP_SETTLE_DELAY_S = 0.5
DEFAULT_TRIGGER_ARM_SETTLE_S = 0.002
DEFAULT_W2_AMPLITUDE_V = 3.3
DEFAULT_W1_BIAS_VOLTAGE_V = 1.5
DEFAULT_VPLUS_VOLTAGE_V = 3.3
DEFAULT_W2_SAMPLE_RATE_HZ = 75_000_000
DEFAULT_DEVICE2_W1_IDLE_VOLTAGE_V = 3.3
DEVICE2_W1_IDLE_PAD_SAMPLES = 4
DEFAULT_TAG_RESPONSE_HEX = "44 03"
ISO14443A_PICC_RESPONSE_DFT_US = 86.4
ISO14443A_PICC_SOF_GATE_LEVELS = (1, 0)
ISO14443A_PICC_EOF_GATE_LEVELS = (0, 0)
# DEFAULT_FRAME_DELAY_FC = round(CARRIER_FREQUENCY_HZ * (ISO14443A_PICC_RESPONSE_DFT_US * 1e-6))
DEFAULT_FRAME_DELAY_FC = 3000
DEFAULT_TRIGGER_TIMEOUT_S = 5.0
DEFAULT_TRIGGER_INPUT_SAMPLE_RATE_HZ = CARRIER_FREQUENCY_HZ
DEFAULT_TRIGGER_CHUNK_SAMPLES = 256
DEFAULT_M2K_SERIAL = "1044734a420b0013fcff2a00b7e368b754"
DEFAULT_M2K_DEVICE_1_SERIAL = DEFAULT_M2K_SERIAL
DEFAULT_M2K_DEVICE_2_SERIAL = "1044734a420b0007f1ff2e00622768339d"
MODE_READER = "reader"
MODE_TAG = "tag"
MODE_COMBINED = "combined"
TAG_OUTPUT_ONESHOT = "oneshot"
TAG_OUTPUT_CYCLIC = "cyclic"
TAG_DEVICES_DEVICE_1 = "adalm_device_1"
TAG_DEVICES_DEVICE_2 = "adalm_device_2"
TAG_DEVICES_BOTH = "both"
DEFAULT_DEVICE2_W1_HIGH_VOLTAGE_V = 3.3
DEFAULT_DEVICE2_W1_LOW_VOLTAGE_V = 0.0
DEFAULT_DEVICE2_W1_HIGH_SAMPLES = 60_000
DEFAULT_DEVICE2_W1_LOW_SAMPLES = 500_000
LIBM2K_VERSION = "0.9.0"
_DLL_HANDLES = []
_DEVICE2_CTRL_HANDLER = None


def configure_libm2k_dll_search_path() -> List[Path]:
    configured_paths: List[Path] = []

    if os.name != "nt" or not hasattr(os, "add_dll_directory"):
        return configured_paths

    script_dir = Path(__file__).resolve().parent
    downloads_dir = Path.home() / "Downloads"
    versioned_runtime_dir = downloads_dir / f"libm2k-{LIBM2K_VERSION}-windows" / f"libm2k-{LIBM2K_VERSION}-windows"

    candidate_dirs = [
        Path(os.environ["LIBM2K_DLL_DIR"]) if os.environ.get("LIBM2K_DLL_DIR") else None,
        script_dir / "libm2k_runtime" / "Windows-VS-2022-x64",
        script_dir / "libm2k_runtime" / "Windows-VS-2019-x64",
        versioned_runtime_dir / "Windows-VS-2022-x64",
        versioned_runtime_dir / "Windows-VS-2019-x64",
        Path(r"C:\Program Files\Analog Devices\Scopy"),
    ]

    for candidate in candidate_dirs:
        if candidate is None or not candidate.exists() or not (candidate / "libm2k.dll").exists():
            continue
        _DLL_HANDLES.append(os.add_dll_directory(str(candidate)))
        configured_paths.append(candidate)
        break

    return configured_paths


CONFIGURED_DLL_PATHS = configure_libm2k_dll_search_path()

try:
    import libm2k
except ImportError as exc:  # pragma: no cover - depends on machine setup
    libm2k = None
    LIBM2K_IMPORT_ERROR = exc
else:
    LIBM2K_IMPORT_ERROR = None


def ensure_libm2k_available() -> None:
    if libm2k is not None:
        return

    details = [
        "libm2k is not available or its native DLL dependencies are missing.",
        f"Current Python: {sys.version.split()[0]} ({sys.executable})",
        "Recommended Python: 3.11",
        "Try running with: py -3.11 re41_m2k_reqa_atqa_sync.py",
    ]
    if CONFIGURED_DLL_PATHS:
        details.append("Configured DLL search paths:")
        details.extend(f"  - {dll_path}" for dll_path in CONFIGURED_DLL_PATHS)
    if LIBM2K_IMPORT_ERROR is not None:
        details.append(f"Original import error: {LIBM2K_IMPORT_ERROR}")
    raise RuntimeError("\n".join(details))


@dataclass(frozen=True)
class TagResponseTiming:
    requested_data_rate_hz: int
    effective_data_rate_hz: float
    subcarrier_divisor: int
    subcarrier_freq_hz: float
    sample_rate_hz: int
    samples_per_bit: int
    samples_per_half_bit: int
    samples_per_subcarrier_cycle: int

    @property
    def bit_time_us(self) -> float:
        return (self.samples_per_bit / self.sample_rate_hz) * 1e6

    @property
    def half_bit_time_us(self) -> float:
        return (self.samples_per_half_bit / self.sample_rate_hz) * 1e6

    @property
    def subcarrier_cycles_per_half_bit(self) -> int:
        return self.samples_per_half_bit // self.samples_per_subcarrier_cycle

    @property
    def subcarrier_cycles_per_bit(self) -> int:
        return self.samples_per_bit // self.samples_per_subcarrier_cycle


@dataclass
class SyncSettings:
    mode: str = MODE_COMBINED
    port: str = DEFAULT_PORT
    serial_timeout_s: float = DEFAULT_SERIAL_TIMEOUT_S
    reader_setup_command: str = "a -setup"
    reader_command: str = "a -reqa"
    reader_command_delay_s: float = DEFAULT_COMMAND_DELAY_S
    loop: bool = False
    loop_delay_s: float = DEFAULT_LOOP_DELAY_S
    tag_bytes_hex: str = DEFAULT_TAG_RESPONSE_HEX
    tag_response_binary: str | None = None
    tag_response_payload_binary: str | None = None
    tag_response_parity_binary: str | None = None
    data_rate_hz: int = 106_000
    frame_delay_fc: int = DEFAULT_FRAME_DELAY_FC
    gap_us: float = 0.0
    trigger_timeout_s: float = DEFAULT_TRIGGER_TIMEOUT_S
    trigger_input_sample_rate_hz: int = DEFAULT_TRIGGER_INPUT_SAMPLE_RATE_HZ
    trigger_chunk_samples: int = DEFAULT_TRIGGER_CHUNK_SAMPLES
    trigger_arm_settle_s: float = DEFAULT_TRIGGER_ARM_SETTLE_S
    w1_bias_voltage_v: float = DEFAULT_W1_BIAS_VOLTAGE_V
    w2_amplitude_v: float = DEFAULT_W2_AMPLITUDE_V
    w2_sample_rate_hz: int = DEFAULT_W2_SAMPLE_RATE_HZ
    allow_noniso_w2_rate: bool = False
    tag_direct_output: bool = False
    vplus_voltage_v: float = DEFAULT_VPLUS_VOLTAGE_V
    tag_output_mode: str = TAG_OUTPUT_CYCLIC
    tag_devices: str = TAG_DEVICES_DEVICE_1
    device2_w1_high_voltage_v: float = DEFAULT_DEVICE2_W1_HIGH_VOLTAGE_V
    device2_w1_low_voltage_v: float = DEFAULT_DEVICE2_W1_LOW_VOLTAGE_V
    device2_w1_high_samples: int = DEFAULT_DEVICE2_W1_HIGH_SAMPLES
    device2_w1_low_samples: int = DEFAULT_DEVICE2_W1_LOW_SAMPLES
    dry_run: bool = False


TAG_RESPONSE_SUBCARRIER_DIVISORS = {
    106_000: 16,
    212_000: 16,
    424_000: 16,
    848_000: 16,
    1_700_000: 8,
    3_390_000: 4,
    6_780_000: 2,
}

TAG_RESPONSE_BIT_DIVISORS = {
    106_000: 128,
    212_000: 64,
    424_000: 32,
    848_000: 16,
    1_700_000: 8,
    3_390_000: 4,
    6_780_000: 2,
}

BPSK_TAG_RESPONSE_CYCLES_PER_BIT = {
    212_000: 4,
    424_000: 2,
    848_000: 1,
}
BPSK_SOF_PREAMBLE_SUBCARRIER_CYCLES = 32


def validate_positive_float(value: float, label: str) -> None:
    if value <= 0:
        raise ValueError(f"{label} must be > 0.")


def validate_positive_int(value: int, label: str) -> None:
    if value <= 0:
        raise ValueError(f"{label} must be > 0.")


def validate_nonnegative_float(value: float, label: str) -> None:
    if value < 0:
        raise ValueError(f"{label} must be >= 0.")


def validate_reader_command_text(command: str) -> None:
    cleaned = command.strip()
    if not cleaned:
        raise ValueError("reader_command must not be empty.")
    if "<" in cleaned or ">" in cleaned:
        raise ValueError("reader_command still looks like a placeholder. Replace it with the real RE41 command.")
    lowered = cleaned.lower()
    if "unknown command" in lowered:
        raise ValueError("reader_command must be the command to send, not an example error string.")


def reader_response_indicates_error(raw_response: str) -> bool:
    lowered = raw_response.strip().lower()
    if not lowered:
        return False
    error_markers = (
        "error:",
        "unknown command",
        "invalid command",
        "syntax error",
        "unsupported command",
    )
    return any(marker in lowered for marker in error_markers)


def reader_response_status(raw_response: str) -> str:
    cleaned = raw_response.strip()
    if not cleaned:
        return "empty"
    if reader_response_indicates_error(cleaned):
        return "error"
    return "ok"


def print_reader_response(label: str, raw_response: str) -> None:
    print(f"RE41 {label} status   : {reader_response_status(raw_response)}")
    print(f"RE41 {label} response :")
    if raw_response.strip():
        print(raw_response)
    else:
        print("<empty>")


def normalize_hex_bytes(raw_hex: str) -> str:
    cleaned = raw_hex.replace(",", " ").replace("_", " ").strip()
    if not cleaned:
        raise ValueError("Hex byte string must not be empty.")
    return " ".join(cleaned.split())


def parse_hex_bytes(raw_hex: str) -> bytes:
    normalized = normalize_hex_bytes(raw_hex)
    tokens = normalized.split()

    if len(tokens) == 1:
        compact = tokens[0]
        if compact.lower().startswith("0x"):
            compact = compact[2:]
        if len(compact) % 2 != 0:
            raise ValueError("Compact hex byte strings must contain an even number of hex digits.")
        tokens = [compact[index:index + 2] for index in range(0, len(compact), 2)]

    return bytes(int(token.replace("0x", "").replace("0X", ""), 16) for token in tokens)


def normalize_binary_bits(raw_bits: str, expected_length: int, option_name: str) -> str:
    normalized = raw_bits.strip()
    if len(normalized) != expected_length:
        raise ValueError(f"{option_name} must be exactly {expected_length} bits long.")
    if any(bit not in "01" for bit in normalized):
        raise ValueError(f"{option_name} must contain only 0 and 1 characters.")
    return normalized


def normalize_tag_response_stream_binary(raw_bits: str | None) -> str | None:
    if raw_bits is None:
        return None

    normalized = raw_bits.strip()
    if not normalized:
        raise ValueError("--tag-response-binary must not be empty.")

    normalized = normalized.upper()
    if any(bit not in "01C" for bit in normalized):
        raise ValueError("--tag-response-binary must contain only 0, 1, or C characters.")
    return normalized


def normalize_tag_response_binary_args(
    payload_binary: str | None,
    parity_binary: str | None,
) -> tuple[str | None, str | None]:
    if payload_binary is None and parity_binary is None:
        return None, None
    if payload_binary is None or parity_binary is None:
        raise ValueError(
            "Binary tag-response mode requires both --tag-response-payload-binary and "
            "--tag-response-parity-binary."
        )
    return (
        normalize_binary_bits(payload_binary, 16, "--tag-response-payload-binary"),
        normalize_binary_bits(parity_binary, 2, "--tag-response-parity-binary"),
    )


def bits_from_binary_string(raw_bits: str) -> List[int]:
    return [int(bit) for bit in raw_bits]


def symbols_from_binary_string(raw_bits: str) -> List[str]:
    return list(raw_bits)


def build_tag_response_framed_bits_from_binary(
    payload_binary: str,
    parity_binary: str,
) -> List[int]:
    """Keep CLI bit order exactly: payload[0] is the first transmitted payload bit."""
    payload_bits = bits_from_binary_string(payload_binary)
    parity_bits = bits_from_binary_string(parity_binary)
    return payload_bits[:8] + [parity_bits[0]] + payload_bits[8:] + [parity_bits[1]]


def bits_with_odd_parity_lsb_first(data: Iterable[int]) -> List[int]:
    framed_bits: List[int] = []
    for byte in data:
        byte_bits = [(byte >> shift) & 0x1 for shift in range(8)]
        parity_bit = 0 if (sum(byte_bits) % 2) else 1
        framed_bits.extend(byte_bits)
        framed_bits.append(parity_bit)
    return framed_bits


def manchester_gate_levels(bits: Sequence[int]) -> List[int]:
    gate_levels: List[int] = []
    for bit in bits:
        if bit not in (0, 1):
            raise ValueError(f"Manchester input bits must be 0 or 1, got {bit!r}")
        gate_levels.extend((1, 0) if bit else (0, 1))
    return gate_levels


def build_tag_response_gate_levels_from_framed_bits(
    framed_bits: Sequence[int | str],
) -> List[int]:
    sof_gate_levels = list(ISO14443A_PICC_SOF_GATE_LEVELS)
    payload_gate_levels: List[int] = []
    for bit in framed_bits:
        if bit in (1, "1"):
            payload_gate_levels.extend((1, 0))
        elif bit in (0, "0"):
            payload_gate_levels.extend((0, 1))
        elif bit in ("C", "c"):
            payload_gate_levels.extend((1, 1))
        else:
            raise ValueError(f"Tag response input bits must be 0, 1, or C, got {bit!r}")
    eof_gate_levels = list(ISO14443A_PICC_EOF_GATE_LEVELS)
    return sof_gate_levels + payload_gate_levels + eof_gate_levels


def build_tag_response_gate_levels(data_bytes: Iterable[int]) -> List[int]:
    return build_tag_response_gate_levels_from_framed_bits(bits_with_odd_parity_lsb_first(data_bytes))


def resolve_tag_response_timing(data_rate_hz: int) -> TagResponseTiming:
    if data_rate_hz not in TAG_RESPONSE_SUBCARRIER_DIVISORS:
        supported = ", ".join(str(rate) for rate in TAG_RESPONSE_SUBCARRIER_DIVISORS)
        raise ValueError(f"Unsupported data rate {data_rate_hz}. Supported rates: {supported}")

    bit_divisor = TAG_RESPONSE_BIT_DIVISORS[data_rate_hz]
    subcarrier_divisor = TAG_RESPONSE_SUBCARRIER_DIVISORS[data_rate_hz]
    return TagResponseTiming(
        requested_data_rate_hz=data_rate_hz,
        effective_data_rate_hz=CARRIER_FREQUENCY_HZ / bit_divisor,
        subcarrier_divisor=subcarrier_divisor,
        subcarrier_freq_hz=CARRIER_FREQUENCY_HZ / subcarrier_divisor,
        sample_rate_hz=CARRIER_FREQUENCY_HZ,
        samples_per_bit=bit_divisor,
        samples_per_half_bit=bit_divisor // 2,
        samples_per_subcarrier_cycle=subcarrier_divisor,
    )


def gap_samples_from_us(gap_us: float, sample_rate_hz: int) -> int:
    if gap_us < 0:
        raise ValueError("gap_us must be >= 0.")
    return round((gap_us * 1e-6) * sample_rate_hz)


def frame_delay_samples_from_fc(frame_delay_fc: int) -> int:
    if frame_delay_fc < 0:
        raise ValueError("frame_delay_fc must be >= 0.")
    return frame_delay_fc


def oversample_levels(levels: Sequence[int], samples_per_level: int) -> List[int]:
    if samples_per_level <= 0:
        raise ValueError("samples_per_level must be > 0.")
    return [level for level in levels for _ in range(samples_per_level)]


def allocate_nearest_sample_counts(level_count: int, target_samples_per_level: float) -> List[int]:
    if level_count <= 0:
        return []
    if target_samples_per_level <= 0:
        raise ValueError("target_samples_per_level must be > 0.")

    counts: List[int] = []
    error_samples = 0.0
    for _ in range(level_count):
        exact_samples = target_samples_per_level + error_samples
        count = max(1, int(math.floor(exact_samples + 0.5)))
        error_samples = exact_samples - count
        counts.append(count)
    return counts


def generate_square_subcarrier(sample_count: int, samples_per_cycle: int) -> List[int]:
    if sample_count <= 0:
        return []
    if samples_per_cycle < 2 or (samples_per_cycle % 2):
        raise ValueError("Subcarrier cycle must have an even number of samples and be >= 2.")
    half_cycle = samples_per_cycle // 2
    return [1 if (index % samples_per_cycle) < half_cycle else 0 for index in range(sample_count)]


def generate_subcarrier_burst(samples_per_half_bit: int, samples_per_cycle: int) -> List[int]:
    return generate_square_subcarrier(samples_per_half_bit, samples_per_cycle)


def invert_waveform_levels(samples: Sequence[int]) -> List[int]:
    return [0 if sample else 1 for sample in samples]


def generate_phase_subcarrier_burst(
    sample_count: int,
    *,
    samples_per_cycle: int | None = None,
    cycles: int | None = None,
    inverted: bool = False,
) -> List[int]:
    if samples_per_cycle is None and cycles is None:
        raise ValueError("Either samples_per_cycle or cycles must be supplied.")
    if samples_per_cycle is not None and cycles is not None:
        raise ValueError("Use samples_per_cycle for exact timing or cycles for fractional timing, not both.")

    if samples_per_cycle is not None:
        burst = generate_square_subcarrier(sample_count, samples_per_cycle)
    else:
        assert cycles is not None
        burst = generate_fractional_square_burst(sample_count, cycles)
    return invert_waveform_levels(burst) if inverted else burst


def generate_bpsk_phase_bit(
    bit: int | str,
    bit_samples: int,
    *,
    samples_per_cycle: int | None = None,
    cycles_per_bit: int | None = None,
) -> List[int]:
    def phase_bit(inverted: bool) -> List[int]:
        if samples_per_cycle is not None:
            return generate_phase_subcarrier_burst(
                bit_samples,
                samples_per_cycle=samples_per_cycle,
                inverted=inverted,
            )
        if cycles_per_bit is None:
            raise ValueError("cycles_per_bit is required for fractional BPSK timing.")
        return generate_phase_subcarrier_burst(
            bit_samples,
            cycles=cycles_per_bit,
            inverted=inverted,
        )

    if bit in (1, "1"):
        return phase_bit(inverted=False)
    if bit in (0, "0"):
        return phase_bit(inverted=True)
    if bit in ("C", "c"):
        return phase_bit(inverted=False)
    raise ValueError(f"Tag response input bits must be 0, 1, or C, got {bit!r}")


def generate_fractional_square_burst(sample_count: int, cycles: int) -> List[int]:
    if sample_count <= 0:
        return []
    if cycles <= 0:
        raise ValueError("cycles must be > 0.")

    phase = 0.0
    phase_step = cycles / sample_count
    pattern: List[int] = []
    for _ in range(sample_count):
        pattern.append(1 if (phase % 1.0) < 0.5 else 0)
        phase += phase_step
    return pattern


def build_tag_response_gate_pattern_from_framed_bits(
    framed_bits: Sequence[int | str],
    timing: TagResponseTiming,
    frame_delay_fc: int,
) -> tuple[List[int | str], List[int], List[int]]:
    gate_levels = build_tag_response_gate_levels_from_framed_bits(framed_bits)
    gate_pattern = ([0] * frame_delay_samples_from_fc(frame_delay_fc)) + oversample_levels(
        gate_levels,
        timing.samples_per_half_bit,
    )
    return list(framed_bits), gate_levels, gate_pattern


def build_tag_response_gate_pattern(
    data_bytes: Iterable[int],
    timing: TagResponseTiming,
    frame_delay_fc: int,
) -> tuple[List[int], List[int], List[int]]:
    return build_tag_response_gate_pattern_from_framed_bits(
        bits_with_odd_parity_lsb_first(data_bytes),
        timing,
        frame_delay_fc,
    )


def validate_tag_response_configuration(
    timing: TagResponseTiming,
    framed_bits: Sequence[int | str],
    gate_levels: Sequence[int],
    frame_delay_fc: int,
) -> None:
    if not framed_bits:
        raise ValueError("Tag response payload must contain at least one data bit.")
    if timing.samples_per_bit % 2 != 0:
        raise ValueError("samples_per_bit must be even for Manchester half-bits.")
    if timing.samples_per_bit != timing.samples_per_half_bit * 2:
        raise ValueError("samples_per_half_bit must be exactly half of samples_per_bit.")
    if (
        timing.requested_data_rate_hz not in BPSK_TAG_RESPONSE_CYCLES_PER_BIT
        and timing.samples_per_half_bit % timing.samples_per_subcarrier_cycle != 0
    ):
        raise ValueError("Each Manchester half-bit must contain an integer number of subcarrier cycles.")
    if list(gate_levels[:2]) != list(ISO14443A_PICC_SOF_GATE_LEVELS):
        raise ValueError("ISO14443A Type A response must start with the PICC SOF gate pattern.")
    if list(gate_levels[-2:]) != list(ISO14443A_PICC_EOF_GATE_LEVELS):
        raise ValueError("ISO14443A Type A response must end with the PICC EOF silence pattern.")
    if frame_delay_fc < 0:
        raise ValueError("frame_delay_fc must be >= 0.")

    if timing.requested_data_rate_hz == 106_000:
        if timing.samples_per_bit != 128:
            raise ValueError("106 kbps Type A responses must use 128 carrier cycles per bit.")
        if timing.samples_per_half_bit != 64:
            raise ValueError("106 kbps Type A responses must use 64 carrier cycles per half-bit.")
        if timing.samples_per_subcarrier_cycle != 16:
            raise ValueError("106 kbps Type A responses must use an fc/16 subcarrier.")
        if timing.subcarrier_cycles_per_half_bit != 4:
            raise ValueError("106 kbps Type A responses must contain 4 subcarrier cycles per half-bit.")
    if timing.requested_data_rate_hz in BPSK_TAG_RESPONSE_CYCLES_PER_BIT:
        expected_cycles_per_bit = BPSK_TAG_RESPONSE_CYCLES_PER_BIT[timing.requested_data_rate_hz]
        if timing.samples_per_subcarrier_cycle != 16:
            raise ValueError("BPSK Type A responses must use an fc/16 subcarrier.")
        if timing.subcarrier_cycles_per_bit != expected_cycles_per_bit:
            raise ValueError(
                f"{timing.requested_data_rate_hz} bps Type A BPSK responses must contain "
                f"{expected_cycles_per_bit} subcarrier cycles per bit."
            )


def generate_bpsk_tag_response_from_framed_bits(
    framed_bits: Sequence[int | str],
    timing: TagResponseTiming,
    frame_delay_fc: int,
    gap_us: float,
    output_sample_rate_hz: int,
) -> List[int]:
    use_nearest_timing = output_sample_rate_hz != timing.sample_rate_hz

    if use_nearest_timing:
        target_bit_samples = (timing.samples_per_bit / timing.sample_rate_hz) * output_sample_rate_hz
        target_preamble_samples = (
            (BPSK_SOF_PREAMBLE_SUBCARRIER_CYCLES * timing.samples_per_subcarrier_cycle) / timing.sample_rate_hz
        ) * output_sample_rate_hz
        preamble_samples = max(1, int(math.floor(target_preamble_samples + 0.5)))
        bit_sample_counts = allocate_nearest_sample_counts(1 + len(framed_bits), target_bit_samples)
        eof_samples = allocate_nearest_sample_counts(1, target_bit_samples)[0]
        frame_delay_samples = round((frame_delay_fc / timing.sample_rate_hz) * output_sample_rate_hz)
        gap_samples = gap_samples_from_us(gap_us, output_sample_rate_hz)
        exact_samples_per_cycle: int | None = None
        bit_cycles = timing.subcarrier_cycles_per_bit
    else:
        preamble_samples = BPSK_SOF_PREAMBLE_SUBCARRIER_CYCLES * timing.samples_per_subcarrier_cycle
        bit_sample_counts = [timing.samples_per_bit] * (1 + len(framed_bits))
        eof_samples = timing.samples_per_bit
        frame_delay_samples = frame_delay_samples_from_fc(frame_delay_fc)
        gap_samples = gap_samples_from_us(gap_us, timing.sample_rate_hz)
        exact_samples_per_cycle = timing.samples_per_subcarrier_cycle
        bit_cycles = None

    bit_count_index = 0

    def next_bit_count() -> int:
        nonlocal bit_count_index
        sample_count = bit_sample_counts[bit_count_index]
        bit_count_index += 1
        return sample_count

    waveform = [0] * frame_delay_samples

    waveform.extend(
        generate_phase_subcarrier_burst(
            preamble_samples,
            samples_per_cycle=exact_samples_per_cycle,
            cycles=BPSK_SOF_PREAMBLE_SUBCARRIER_CYCLES if exact_samples_per_cycle is None else None,
            inverted=False,
        )
    )
    waveform.extend(
        generate_bpsk_phase_bit(
            0,
            next_bit_count(),
            samples_per_cycle=exact_samples_per_cycle,
            cycles_per_bit=bit_cycles,
        )
    )

    for bit in framed_bits:
        waveform.extend(
            generate_bpsk_phase_bit(
                bit,
                next_bit_count(),
                samples_per_cycle=exact_samples_per_cycle,
                cycles_per_bit=bit_cycles,
            )
        )

    waveform.extend([0] * eof_samples)
    waveform.extend([0] * gap_samples)
    return waveform


def generate_tag_response(
    data_bytes: Iterable[int],
    data_rate_hz: int,
    frame_delay_fc: int,
    gap_us: float,
    *,
    output_sample_rate_hz: int | None = None,
    allow_noniso_timing: bool = False,
) -> List[int]:
    return generate_tag_response_from_framed_bits(
        bits_with_odd_parity_lsb_first(data_bytes),
        data_rate_hz,
        frame_delay_fc,
        gap_us,
        output_sample_rate_hz=output_sample_rate_hz,
        allow_noniso_timing=allow_noniso_timing,
    )


def generate_tag_response_from_framed_bits(
    framed_bits: Sequence[int | str],
    data_rate_hz: int,
    frame_delay_fc: int,
    gap_us: float,
    *,
    output_sample_rate_hz: int | None = None,
    allow_noniso_timing: bool = False,
) -> List[int]:
    timing = resolve_tag_response_timing(data_rate_hz)
    output_sample_rate_hz = timing.sample_rate_hz if output_sample_rate_hz is None else output_sample_rate_hz
    framed_bits, gate_levels, _ = build_tag_response_gate_pattern_from_framed_bits(
        framed_bits,
        timing,
        frame_delay_fc,
    )
    validate_tag_response_configuration(timing, framed_bits, gate_levels, frame_delay_fc)

    use_nearest_timing = allow_noniso_timing or (output_sample_rate_hz != timing.sample_rate_hz)

    if timing.requested_data_rate_hz in BPSK_TAG_RESPONSE_CYCLES_PER_BIT:
        return generate_bpsk_tag_response_from_framed_bits(
            framed_bits,
            timing,
            frame_delay_fc,
            gap_us,
            output_sample_rate_hz,
        )

    if use_nearest_timing:
        target_half_bit_samples = (timing.samples_per_half_bit / timing.sample_rate_hz) * output_sample_rate_hz
        level_sample_counts = allocate_nearest_sample_counts(len(gate_levels), target_half_bit_samples)
        frame_delay_samples = round((frame_delay_fc / timing.sample_rate_hz) * output_sample_rate_hz)
        waveform = [0] * frame_delay_samples
        for gate_level, level_sample_count in zip(gate_levels, level_sample_counts):
            if gate_level:
                waveform.extend(generate_fractional_square_burst(level_sample_count, cycles=4))
            else:
                waveform.extend([0] * level_sample_count)
        waveform.extend([0] * gap_samples_from_us(gap_us, output_sample_rate_hz))
        return waveform

    waveform = [0] * frame_delay_samples_from_fc(frame_delay_fc)
    burst = generate_subcarrier_burst(
        timing.samples_per_half_bit,
        timing.samples_per_subcarrier_cycle,
    )
    silence = [0] * timing.samples_per_half_bit
    for gate_level in gate_levels:
        waveform.extend(burst if gate_level else silence)
    waveform.extend([0] * gap_samples_from_us(gap_us, timing.sample_rate_hz))
    return waveform


def has_explicit_binary_tag_response(settings: SyncSettings) -> bool:
    return (
        settings.tag_response_payload_binary is not None
        and settings.tag_response_parity_binary is not None
    )


def has_freeform_binary_tag_response(settings: SyncSettings) -> bool:
    return settings.tag_response_binary is not None


def format_tag_response_binary_cli_arg(settings: SyncSettings) -> str:
    if settings.tag_response_binary is None:
        raise ValueError("tag_response_binary is not configured.")
    return settings.tag_response_binary


def resolve_tag_response_framed_bits(settings: SyncSettings) -> tuple[str, List[int | str]]:
    if has_freeform_binary_tag_response(settings):
        return (
            "binary-symbols",
            symbols_from_binary_string(settings.tag_response_binary),
        )
    if has_explicit_binary_tag_response(settings):
        return (
            "binary-payload-parity",
            build_tag_response_framed_bits_from_binary(
                settings.tag_response_payload_binary,
                settings.tag_response_parity_binary,
            ),
        )
    return ("hex", bits_with_odd_parity_lsb_first(parse_hex_bytes(settings.tag_bytes_hex)))


def enforce_pattern_constraints(pattern: Sequence[int]) -> List[int]:
    constrained = list(pattern)
    if not constrained:
        raise ValueError("Pattern must not be empty.")
    while len(constrained) <= 16:
        constrained.extend(constrained)
    remainder = len(constrained) % 4
    if remainder:
        constrained.extend([constrained[-1]] * (4 - remainder))
    return constrained


class RE41SerialClient:
    def __init__(self, port: str, timeout: float) -> None:
        self.port = port
        self.timeout = timeout
        self.serial_conn: serial.Serial | None = None

    def open(self) -> None:
        if self.serial_conn and self.serial_conn.is_open:
            return
        self.serial_conn = serial.Serial(
            port=self.port,
            baudrate=115200,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.timeout,
        )
        time.sleep(DEFAULT_PORT_OPEN_DELAY_S)
        self.serial_conn.reset_input_buffer()
        self.serial_conn.reset_output_buffer()

    def close(self) -> None:
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
        self.serial_conn = None

    def send_cmd(self, cmd: str, delay_s: float) -> str:
        self.open()
        assert self.serial_conn is not None
        self.serial_conn.reset_input_buffer()
        self.serial_conn.write(f"{cmd.strip()}\r\n".encode("utf-8"))
        self.serial_conn.flush()
        time.sleep(delay_s)
        chunks: list[bytes] = []
        deadline = time.time() + max(self.timeout, 0.2)
        while time.time() < deadline:
            waiting = self.serial_conn.in_waiting
            if waiting > 0:
                chunks.append(self.serial_conn.read(waiting))
                deadline = time.time() + 0.2
                continue
            line = self.serial_conn.readline()
            if line:
                chunks.append(line)
                deadline = time.time() + 0.2
            else:
                break
        return b"".join(chunks).decode("utf-8", errors="replace").strip()


def open_m2k_context_for_serial(preferred_serial: str):
    ensure_libm2k_available()

    get_contexts_info = getattr(libm2k, "getContextsInfo", None)
    if not callable(get_contexts_info):
        raise RuntimeError(
            "libm2k Python binding does not expose getContextsInfo(), so the script cannot select "
            f"the ADALM2000 with serial {preferred_serial}."
        )

    matching_uri = ""
    discovered_serials: list[str] = []
    for info in get_contexts_info():
        uri = str(getattr(info, "uri", "") or "").strip()
        serial = str(getattr(info, "serial", "") or "").strip()
        if serial:
            discovered_serials.append(serial)
        if serial.lower() == preferred_serial.lower():
            matching_uri = uri
            break

    if not matching_uri:
        discovered_summary = ", ".join(discovered_serials) if discovered_serials else "<unknown>"
        raise RuntimeError(
            f"Could not find ADALM2000 with serial {preferred_serial}. "
            f"Discovered serials: {discovered_summary}"
        )

    ctx = libm2k.m2kOpen(matching_uri)
    if ctx is None:
        raise RuntimeError(
            f"Could not open ADALM2000 with serial {preferred_serial} at URI {matching_uri}."
        )
    return ctx


def open_m2k_context():
    return open_m2k_context_for_serial(DEFAULT_M2K_DEVICE_1_SERIAL)


def validate_w2_sample_rate(aout, settings: SyncSettings) -> None:
    try:
        actual_sample_rate_hz = float(aout.getSampleRate(TAG_ANALOG_OUTPUT_CHANNEL))
    except Exception:
        return

    if settings.allow_noniso_w2_rate:
        return

    if abs(actual_sample_rate_hz - settings.w2_sample_rate_hz) < 1.0:
        return

    timing = resolve_tag_response_timing(settings.data_rate_hz)
    actual_bit_time_us = (timing.samples_per_bit / actual_sample_rate_hz) * 1e6
    details = [
        "W2 actual sample rate does not match the requested W2 rate. "
        f"Requested {settings.w2_sample_rate_hz:.0f} Hz, got {actual_sample_rate_hz:.0f} Hz.",
        f"At that rate a {timing.samples_per_bit}-sample bit for {settings.data_rate_hz} bps "
        f"becomes {actual_bit_time_us:.3f} us, so the requested tag-response timing cannot be met.",
    ]
    if settings.data_rate_hz in BPSK_TAG_RESPONSE_CYCLES_PER_BIT:
        samples_per_subcarrier = actual_sample_rate_hz / timing.subcarrier_freq_hz
        if actual_sample_rate_hz < (2 * timing.subcarrier_freq_hz):
            details.append(
                f"High-speed Type A BPSK needs subcarrier fc/16 = {timing.subcarrier_freq_hz:.0f} Hz; "
                f"actual W2 sample rate {actual_sample_rate_hz:.0f} Hz is below 2x that subcarrier."
            )
        else:
            details.append(
                f"High-speed Type A BPSK subcarrier fc/16 = {timing.subcarrier_freq_hz:.0f} Hz; "
                f"actual W2 sample rate gives {samples_per_subcarrier:.3f} samples/subcarrier. "
                "Request the actual supported W2 rate directly so the waveform is generated for that playback rate."
            )
    raise RuntimeError(
        " ".join(details)
    )


def configure_tag_analog_output(ctx, settings: SyncSettings) -> object:
    aout = ctx.getAnalogOut()
    aout.reset()
    aout.enableChannel(BIAS_ANALOG_OUTPUT_CHANNEL, True)
    aout.setVoltage(BIAS_ANALOG_OUTPUT_CHANNEL, settings.w1_bias_voltage_v)
    aout.enableChannel(TAG_ANALOG_OUTPUT_CHANNEL, True)
    aout.setSampleRate(TAG_ANALOG_OUTPUT_CHANNEL, settings.w2_sample_rate_hz)
    validate_w2_sample_rate(aout, settings)
    aout.setVoltage(TAG_ANALOG_OUTPUT_CHANNEL, 0.0)
    return aout


def configure_positive_power_supply(ctx, settings: SyncSettings):
    pwr = ctx.getPowerSupply()
    pwr.reset()
    pwr.enableChannel(0, True)
    pwr.pushChannel(0, settings.vplus_voltage_v)
    return pwr


def initialize_m2k_power_and_bias(settings: SyncSettings):
    ctx = open_m2k_context()
    ctx.calibrateDAC()
    aout = configure_tag_analog_output(ctx, settings)
    pwr = configure_positive_power_supply(ctx, settings)
    return ctx, aout, pwr


def initialize_device1_support_power_and_w1_bias(settings: SyncSettings):
    ctx = open_m2k_context_for_serial(DEFAULT_M2K_DEVICE_1_SERIAL)
    ctx.calibrateDAC()
    aout = ctx.getAnalogOut()
    aout.reset()
    try:
        aout.stop()
    except Exception:
        pass
    aout.enableChannel(BIAS_ANALOG_OUTPUT_CHANNEL, True)
    aout.setVoltage(BIAS_ANALOG_OUTPUT_CHANNEL, settings.w1_bias_voltage_v)
    try:
        aout.setVoltage(TAG_ANALOG_OUTPUT_CHANNEL, 0.0)
    except Exception:
        pass
    try:
        aout.enableChannel(TAG_ANALOG_OUTPUT_CHANNEL, False)
    except Exception:
        pass
    pwr = configure_positive_power_supply(ctx, settings)
    return ctx, aout, pwr


def set_device2_w1_idle_high(aout, settings: SyncSettings) -> None:
    try:
        aout.stop()
    except Exception:
        pass
    aout.enableChannel(BIAS_ANALOG_OUTPUT_CHANNEL, True)
    aout.setSampleRate(BIAS_ANALOG_OUTPUT_CHANNEL, settings.w2_sample_rate_hz)
    aout.setVoltage(BIAS_ANALOG_OUTPUT_CHANNEL, DEFAULT_DEVICE2_W1_IDLE_VOLTAGE_V)


def configure_device2_w1_output(ctx, settings: SyncSettings) -> object:
    aout = ctx.getAnalogOut()
    aout.reset()
    try:
        aout.enableChannel(TAG_ANALOG_OUTPUT_CHANNEL, False)
    except Exception:
        pass
    set_device2_w1_idle_high(aout, settings)
    return aout


def initialize_device2_w1_output(settings: SyncSettings):
    ctx = open_m2k_context_for_serial(DEFAULT_M2K_DEVICE_2_SERIAL)
    # Avoid runtime DAC calibration on device2 while it is already wired into the
    # tag path. In bench testing that occasionally left W1 stuck away from the
    # intended 3.3 V idle level until Scopy recalibrated/reinitialized the board.
    aout = configure_device2_w1_output(ctx, settings)
    return ctx, aout, None


def configure_device2_trigger_input(ctx, settings: SyncSettings):
    dig = ctx.getDigital()
    dig.reset()
    dig.setSampleRateIn(settings.trigger_input_sample_rate_hz)
    try:
        dig.setKernelBuffersCountIn(1)
    except Exception:
        pass
    return dig


def shutdown_m2k_power_and_bias(ctx, aout, pwr) -> None:
    if aout is not None:
        try:
            aout.stop()
        except Exception:
            pass
        try:
            aout.setVoltage(BIAS_ANALOG_OUTPUT_CHANNEL, 0.0)
        except Exception:
            pass
        try:
            aout.enableChannel(BIAS_ANALOG_OUTPUT_CHANNEL, False)
        except Exception:
            pass
        try:
            aout.setVoltage(TAG_ANALOG_OUTPUT_CHANNEL, 0.0)
        except Exception:
            pass
        try:
            aout.enableChannel(TAG_ANALOG_OUTPUT_CHANNEL, False)
        except Exception:
            pass
    if pwr is not None:
        try:
            pwr.enableChannel(0, False)
        except Exception:
            pass
    if ctx is not None:
        libm2k.contextClose(ctx)


def analog_waveform_from_pattern(pattern: Sequence[int], high_voltage_v: float) -> List[float]:
    return [high_voltage_v if sample else 0.0 for sample in pattern]


def push_w2_pattern_once(aout, waveform: Sequence[float]) -> None:
    aout.setCyclic(False)
    aout.push(TAG_ANALOG_OUTPUT_CHANNEL, list(waveform))


def push_w2_pattern_cyclic(aout, waveform: Sequence[float]) -> None:
    aout.setCyclic(True)
    aout.push(TAG_ANALOG_OUTPUT_CHANNEL, list(waveform))


def push_w1_pattern_once(aout, waveform: Sequence[float]) -> None:
    aout.setCyclic(False)
    aout.push(BIAS_ANALOG_OUTPUT_CHANNEL, list(waveform))


def prepare_device2_w1_push_output(aout, settings: SyncSettings) -> None:
    try:
        aout.stop()
    except Exception:
        pass
    aout.enableChannel(BIAS_ANALOG_OUTPUT_CHANNEL, True)
    aout.setSampleRate(BIAS_ANALOG_OUTPUT_CHANNEL, settings.w2_sample_rate_hz)
    try:
        aout.setBufferRearmOnTrigger(False)
    except Exception:
        pass
    aout.setCyclic(False)


def prepare_w2_hardware_trigger_on_t1_falling_edge(
    aout,
    waveform: Sequence[float],
    *,
    rearm_on_trigger: bool,
) -> None:
    try:
        trigger = aout.getTrigger()
        aout.setBufferRearmOnTrigger(rearm_on_trigger)
        aout.setCyclic(rearm_on_trigger)
        aout.setVoltage(TAG_ANALOG_OUTPUT_CHANNEL, 0.0)
        trigger.setAnalogOutTriggerSource(libm2k.TRIGGER_TI)
        trigger.setAnalogOutTriggerCondition(libm2k.FALLING_EDGE_OUT)
        trigger.setAnalogOutTriggerStatus(libm2k.DISABLED)
        aout.push(TAG_ANALOG_OUTPUT_CHANNEL, list(waveform))
        trigger.setAnalogOutTriggerStatus(libm2k.START)
    except Exception as exc:  # pragma: no cover - hardware dependent
        raise RuntimeError(
            "Failed to prepare W2 hardware trigger on T1/TI. "
            "This path needs libm2k/firmware support for AnalogOut hardware triggering."
        ) from exc


def prepare_w1_hardware_trigger_on_t1_falling_edge(
    aout,
    waveform: Sequence[float],
    *,
    sample_rate_hz: int,
    rearm_on_trigger: bool,
) -> None:
    armed_waveform = list(waveform)
    idle_pad = [DEFAULT_DEVICE2_W1_IDLE_VOLTAGE_V] * DEVICE2_W1_IDLE_PAD_SAMPLES
    # Keep the armed DAC state and the post-playback state parked high.
    armed_waveform = idle_pad + armed_waveform + idle_pad
    try:
        trigger = aout.getTrigger()
        aout.enableChannel(BIAS_ANALOG_OUTPUT_CHANNEL, True)
        aout.setSampleRate(BIAS_ANALOG_OUTPUT_CHANNEL, sample_rate_hz)
        aout.setBufferRearmOnTrigger(rearm_on_trigger)
        aout.setCyclic(rearm_on_trigger)
        aout.setVoltage(BIAS_ANALOG_OUTPUT_CHANNEL, DEFAULT_DEVICE2_W1_IDLE_VOLTAGE_V)
        trigger.setAnalogOutTriggerSource(libm2k.TRIGGER_TI)
        trigger.setAnalogOutTriggerCondition(libm2k.FALLING_EDGE_OUT)
        trigger.setAnalogOutTriggerStatus(libm2k.DISABLED)
        aout.push(BIAS_ANALOG_OUTPUT_CHANNEL, armed_waveform)
        trigger.setAnalogOutTriggerStatus(libm2k.START)
    except Exception as exc:  # pragma: no cover - hardware dependent
        raise RuntimeError(
            "Failed to prepare W1 hardware trigger on T1/TI. "
            "This path needs libm2k/firmware support for AnalogOut hardware triggering on adalm_device_2."
        ) from exc


def wait_for_w2_push_completion(aout, timeout_s: float) -> None:
    deadline = time.perf_counter() + timeout_s
    while time.perf_counter() < deadline:
        if aout.isPushDone(TAG_ANALOG_OUTPUT_CHANNEL):
            return
        time.sleep(0.001)
    raise TimeoutError(
        f"W2 did not complete playback within {timeout_s:.3f} s. "
        "Check the T1 trigger wiring and AnalogOut trigger support."
    )


def wait_for_w1_push_completion(aout, timeout_s: float) -> None:
    deadline = time.perf_counter() + timeout_s
    while time.perf_counter() < deadline:
        if aout.isPushDone(BIAS_ANALOG_OUTPUT_CHANNEL):
            return
        time.sleep(0.001)
    raise TimeoutError(
        f"W1 did not complete playback within {timeout_s:.3f} s. "
        "Check the T1 trigger wiring and AnalogOut output support on adalm_device_2."
    )


def arm_device2_t1_falling_edge_capture(dig) -> None:
    trigger = dig.getTrigger()
    trigger.setDigitalMode(libm2k.DIO_OR)
    trigger.setDigitalSource(libm2k.SRC_TRIGGER_IN)
    trigger.setDigitalExternalCondition(libm2k.FALLING_EDGE_DIGITAL)
    trigger.setDigitalDelay(0)
    trigger.setDigitalStreamingFlag(False)


def start_device2_trigger_worker(dig, sample_count: int) -> tuple[threading.Thread, dict[str, object]]:
    result: dict[str, object] = {"samples": None, "error": None}

    def worker() -> None:
        try:
            result["samples"] = [int(sample) for sample in dig.getSamples(sample_count)]
        except Exception as exc:  # pragma: no cover - hardware dependent
            result["error"] = exc

    worker_thread = threading.Thread(target=worker, daemon=True)
    worker_thread.start()
    return worker_thread, result


def stop_device2_trigger_input(dig) -> None:
    try:
        dig.cancelAcquisition()
    except Exception:
        pass
    try:
        dig.stopAcquisition()
    except Exception:
        pass


def install_device2_console_ctrl_handler():
    global _DEVICE2_CTRL_HANDLER

    if os.name != "nt":
        return None
    if _DEVICE2_CTRL_HANDLER is not None:
        return _DEVICE2_CTRL_HANDLER

    handler_type = ctypes.WINFUNCTYPE(ctypes.c_bool, ctypes.c_uint)

    @handler_type
    def handler(ctrl_type: int) -> bool:
        if ctrl_type in (0, 1):
            fast_exit_after_keyboard_interrupt()
            return True
        return False

    if ctypes.windll.kernel32.SetConsoleCtrlHandler(handler, True) == 0:
        return None

    _DEVICE2_CTRL_HANDLER = handler
    return handler


def uninstall_device2_console_ctrl_handler(handler) -> None:
    global _DEVICE2_CTRL_HANDLER

    if os.name != "nt" or handler is None:
        return
    try:
        ctypes.windll.kernel32.SetConsoleCtrlHandler(handler, False)
    except Exception:
        pass
    if _DEVICE2_CTRL_HANDLER is handler:
        _DEVICE2_CTRL_HANDLER = None


def fast_exit_after_keyboard_interrupt() -> None:
    try:
        sys.stdout.flush()
    except Exception:
        pass
    try:
        sys.stderr.flush()
    except Exception:
        pass
    os._exit(130)


def build_device2_worker_command(settings: SyncSettings) -> List[str]:
    command = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--mode",
        MODE_TAG,
        "--tag-output-mode",
        settings.tag_output_mode,
        "--tag-devices",
        TAG_DEVICES_DEVICE_2,
        "--trigger-timeout-s",
        str(settings.trigger_timeout_s),
        "--trigger-input-rate",
        str(settings.trigger_input_sample_rate_hz),
        "--trigger-chunk-samples",
        str(settings.trigger_chunk_samples),
        "--trigger-arm-settle-s",
        str(settings.trigger_arm_settle_s),
        "--w1-high-voltage",
        str(settings.device2_w1_high_voltage_v),
        "--w1-low-voltage",
        str(settings.device2_w1_low_voltage_v),
        "--w1-high-samples",
        str(settings.device2_w1_high_samples),
        "--w1-low-samples",
        str(settings.device2_w1_low_samples),
        "--w2-sample-rate",
        str(settings.w2_sample_rate_hz),
        "--w2-amplitude",
        str(settings.w2_amplitude_v),
        "--data-rate",
        str(settings.data_rate_hz),
        "--frame-delay-fc",
        str(settings.frame_delay_fc),
        "--gap-us",
        str(settings.gap_us),
        "--vplus",
        str(settings.vplus_voltage_v),
        "--device2-worker",
    ]
    if has_freeform_binary_tag_response(settings):
        command.extend(
            [
                "--tag-response-binary",
                format_tag_response_binary_cli_arg(settings),
            ]
        )
    if has_explicit_binary_tag_response(settings):
        command.extend(
            [
                "--tag-response-payload-binary",
                settings.tag_response_payload_binary,
                "--tag-response-parity-binary",
                settings.tag_response_parity_binary,
            ]
        )
    if not has_freeform_binary_tag_response(settings) and not has_explicit_binary_tag_response(settings):
        command.extend(["--tag-bytes", settings.tag_bytes_hex])
    return command


def start_device2_worker_process(settings: SyncSettings) -> subprocess.Popen:
    creationflags = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0) if os.name == "nt" else 0
    return subprocess.Popen(
        build_device2_worker_command(settings),
        cwd=str(Path(__file__).resolve().parent),
        creationflags=creationflags,
    )


def kill_process_tree(pid: int) -> None:
    if pid <= 0:
        return
    if os.name == "nt":
        subprocess.run(
            ["taskkill", "/PID", str(pid), "/T", "/F"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        return
    try:
        os.kill(pid, 9)
    except OSError:
        pass


def wait_for_device2_t1_falling_edge(dig, settings: SyncSettings) -> bool:
    arm_device2_t1_falling_edge_capture(dig)
    dig.startAcquisition(settings.trigger_chunk_samples)
    worker_thread, result = start_device2_trigger_worker(dig, settings.trigger_chunk_samples)
    deadline = time.perf_counter() + settings.trigger_timeout_s
    try:
        while worker_thread.is_alive():
            remaining = deadline - time.perf_counter()
            if remaining <= 0:
                stop_device2_trigger_input(dig)
                worker_thread.join(0.2)
                return False
            worker_thread.join(min(0.05, remaining))
    except KeyboardInterrupt:
        raise

    stop_device2_trigger_input(dig)

    if result["error"] is not None:
        raise RuntimeError(f"Digital acquisition failed while waiting for T1/TI on adalm_device_2: {result['error']}")
    return True


def build_device2_w1_waveform(settings: SyncSettings) -> List[float]:
    waveform = (
        [settings.device2_w1_high_voltage_v] * settings.device2_w1_high_samples
        + [settings.device2_w1_low_voltage_v] * settings.device2_w1_low_samples
    )
    if not waveform:
        raise ValueError("adalm_device_2 W1 waveform must not be empty.")
    if len(waveform) <= 16:
        while len(waveform) <= 16:
            waveform.extend(waveform)
    remainder = len(waveform) % 4
    if remainder:
        waveform.extend([waveform[-1]] * (4 - remainder))
    return waveform


def validate_settings(settings: SyncSettings) -> None:
    if settings.mode not in (MODE_READER, MODE_TAG, MODE_COMBINED):
        raise ValueError(f"Unsupported mode {settings.mode}.")
    if settings.tag_output_mode not in (TAG_OUTPUT_ONESHOT, TAG_OUTPUT_CYCLIC):
        raise ValueError(f"Unsupported tag_output_mode {settings.tag_output_mode}.")
    if settings.tag_devices not in (TAG_DEVICES_DEVICE_1, TAG_DEVICES_DEVICE_2, TAG_DEVICES_BOTH):
        raise ValueError(f"Unsupported tag_devices {settings.tag_devices}.")

    if settings.mode in (MODE_READER, MODE_COMBINED):
        validate_reader_command_text(settings.reader_command)
        validate_positive_float(settings.serial_timeout_s, "serial_timeout_s")
        validate_positive_float(settings.reader_command_delay_s, "reader_command_delay_s")
        validate_positive_float(settings.loop_delay_s, "loop_delay_s")
        validate_positive_float(settings.w1_bias_voltage_v, "w1_bias_voltage_v")

    if settings.mode in (MODE_TAG, MODE_COMBINED):
        timing = resolve_tag_response_timing(settings.data_rate_hz)
        _, framed_bits = resolve_tag_response_framed_bits(settings)
        framed_bits, gate_levels, _ = build_tag_response_gate_pattern_from_framed_bits(
            framed_bits,
            timing,
            settings.frame_delay_fc,
        )
        validate_tag_response_configuration(
            timing,
            framed_bits,
            gate_levels,
            settings.frame_delay_fc,
        )
        validate_positive_float(settings.w2_amplitude_v, "w2_amplitude_v")
        validate_positive_int(settings.w2_sample_rate_hz, "w2_sample_rate_hz")

    if settings.mode in (MODE_TAG, MODE_COMBINED):
        validate_positive_float(settings.trigger_timeout_s, "trigger_timeout_s")
    if settings.mode in (MODE_TAG, MODE_COMBINED):
        if settings.trigger_arm_settle_s < 0:
            raise ValueError("trigger_arm_settle_s must be >= 0.")

    if settings.frame_delay_fc < 0:
        raise ValueError("frame_delay_fc must be >= 0.")
    if settings.gap_us < 0:
        raise ValueError("gap_us must be >= 0.")
    if settings.tag_devices in (TAG_DEVICES_DEVICE_2, TAG_DEVICES_BOTH):
        if settings.mode != MODE_TAG:
            raise ValueError("adalm_device_2 control is supported only in --mode tag.")
        if settings.tag_direct_output:
            raise ValueError("adalm_device_2 control requires T1/TI-triggered output. Remove --tag-direct-output.")
        if settings.tag_output_mode != TAG_OUTPUT_CYCLIC:
            raise ValueError("adalm_device_2 control currently supports only --tag-output-mode cyclic.")
        validate_positive_int(settings.trigger_input_sample_rate_hz, "trigger_input_sample_rate_hz")
        validate_positive_int(settings.trigger_chunk_samples, "trigger_chunk_samples")
        validate_positive_float(settings.device2_w1_high_voltage_v, "device2_w1_high_voltage_v")
        validate_nonnegative_float(settings.device2_w1_low_voltage_v, "device2_w1_low_voltage_v")
        validate_positive_int(settings.device2_w1_high_samples, "device2_w1_high_samples")
        validate_positive_int(settings.device2_w1_low_samples, "device2_w1_low_samples")


def parse_args(argv: Sequence[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Single-file RE41 + ADALM2000 REQA/ATQA sync CLI.")
    parser.add_argument(
        "--mode",
        default=MODE_COMBINED,
        choices=(MODE_READER, MODE_TAG, MODE_COMBINED),
        help="reader = control RE41 only, tag = control ADALM2000 only, combined = synchronized RE41 + ADALM2000 flow.",
    )
    parser.add_argument("--port", default=DEFAULT_PORT, help="RE41 serial port, for example COM3.")
    parser.add_argument("--reader-setup-command", default="a -setup", help="RE41 setup command.")
    parser.add_argument(
        "--reader-command",
        default="a -reqa",
        help="RE41 command to send. In combined mode this should be the real REQA command.",
    )
    parser.add_argument("--serial-timeout-s", type=float, default=DEFAULT_SERIAL_TIMEOUT_S)
    parser.add_argument("--reader-command-delay-s", type=float, default=DEFAULT_COMMAND_DELAY_S)
    parser.add_argument("--loop", action="store_true", help="Repeat reader mode commands until Ctrl+C.")
    parser.add_argument("--loop-delay-s", type=float, default=DEFAULT_LOOP_DELAY_S, help="Delay between reader loop iterations.")
    parser.add_argument(
        "--tag-bytes",
        default=DEFAULT_TAG_RESPONSE_HEX,
        help=(
            "Legacy hex-byte tag response. Each byte is transmitted LSB-first and odd parity is "
            "auto-generated per byte unless an explicit binary option is used."
        ),
    )
    parser.add_argument(
        "--tag-response-binary",
        help=(
            "Explicit arbitrary-length symbol stream. SOF/EOF are still added automatically. "
            "Use 0/1 for normal Manchester bits and C for a collision bit that stays full subcarrier "
            "for the whole bit, for example 100010001100010001C."
        ),
    )
    parser.add_argument(
        "--tag-response-payload-binary",
        help=(
            "Explicit 16-bit payload bit string. When paired with --tag-response-parity-binary, "
            "the payload is transmitted exactly as payload[0:8], parity[0], payload[8:16], parity[1]."
        ),
    )
    parser.add_argument(
        "--tag-response-parity-binary",
        help=(
            "Explicit 2-bit parity string for the binary tag-response path. No parity bits are "
            "auto-generated when this path is used."
        ),
    )
    parser.add_argument("--data-rate", type=int, default=106_000, choices=tuple(TAG_RESPONSE_SUBCARRIER_DIVISORS.keys()))
    parser.add_argument("--frame-delay-fc", type=int, default=DEFAULT_FRAME_DELAY_FC)
    parser.add_argument("--gap-us", type=float, default=0.0)
    parser.add_argument(
        "--tag-output-mode",
        default=TAG_OUTPUT_CYCLIC,
        choices=(TAG_OUTPUT_ONESHOT, TAG_OUTPUT_CYCLIC),
        help="T1/TI-triggered W2 output mode for tag/combined paths. oneshot = arm one T1/TI-triggered response, cyclic = rearm the same W2 frame on every T1/TI trigger.",
    )
    parser.add_argument(
        "--tag-devices",
        default=TAG_DEVICES_DEVICE_1,
        choices=(TAG_DEVICES_DEVICE_1, TAG_DEVICES_DEVICE_2, TAG_DEVICES_BOTH),
        help="Select which ADALM2000 tag path to arm in --mode tag.",
    )
    parser.add_argument("--trigger-timeout-s", type=float, default=DEFAULT_TRIGGER_TIMEOUT_S)
    parser.add_argument(
        "--trigger-input-rate",
        type=int,
        default=DEFAULT_TRIGGER_INPUT_SAMPLE_RATE_HZ,
        help="Legacy digital-trigger sampling rate retained for CLI compatibility; not used by the W2 hardware-trigger path.",
    )
    parser.add_argument(
        "--trigger-chunk-samples",
        type=int,
        default=DEFAULT_TRIGGER_CHUNK_SAMPLES,
        help="Legacy digital-trigger capture depth retained for CLI compatibility; not used by the W2 hardware-trigger path.",
    )
    parser.add_argument(
        "--trigger-arm-settle-s",
        type=float,
        default=DEFAULT_TRIGGER_ARM_SETTLE_S,
        help="Wait time after arming the T1/TI trigger path before proceeding with tag/reader flow.",
    )
    parser.add_argument(
        "--w1-bias-voltage",
        type=float,
        default=DEFAULT_W1_BIAS_VOLTAGE_V,
        help="Initial DC bias level on W1 in volts.",
    )
    parser.add_argument(
        "--w1-high-voltage",
        type=float,
        default=DEFAULT_DEVICE2_W1_HIGH_VOLTAGE_V,
        help="adalm_device_2 W1 waveform high level in volts.",
    )
    parser.add_argument(
        "--w1-low-voltage",
        type=float,
        default=DEFAULT_DEVICE2_W1_LOW_VOLTAGE_V,
        help="adalm_device_2 W1 waveform low level in volts.",
    )
    parser.add_argument(
        "--w1-high-samples",
        type=int,
        default=DEFAULT_DEVICE2_W1_HIGH_SAMPLES,
        help="adalm_device_2 W1 waveform high duration in samples.",
    )
    parser.add_argument(
        "--w1-low-samples",
        type=int,
        default=DEFAULT_DEVICE2_W1_LOW_SAMPLES,
        help="adalm_device_2 W1 waveform low duration in samples.",
    )
    parser.add_argument(
        "--w2-amplitude",
        type=float,
        default=DEFAULT_W2_AMPLITUDE_V,
        help="High level of the W2 tag-emulation waveform in volts.",
    )
    parser.add_argument(
        "--w2-sample-rate",
        type=int,
        default=DEFAULT_W2_SAMPLE_RATE_HZ,
        help="Requested W2 AnalogOut sample rate in samples/s. Default: 75 MHz on this setup.",
    )
    parser.add_argument(
        "--allow-noniso-w2-rate",
        action="store_true",
        help="Allow bench-only W2 rates that are not ISO14443A compliant.",
    )
    parser.add_argument(
        "--tag-direct-output",
        action="store_true",
        help="In mode=tag, drive W2 directly without waiting for T1/TI trigger.",
    )
    parser.add_argument(
        "--w1-voltage",
        dest="w2_amplitude",
        type=float,
        help=argparse.SUPPRESS,
    )
    parser.add_argument("--vplus", type=float, default=DEFAULT_VPLUS_VOLTAGE_V)
    parser.add_argument("--dry-run", action="store_true", help="Validate configuration and print the planned flow.")
    parser.add_argument("--device2-worker", action="store_true", help=argparse.SUPPRESS)
    return parser.parse_args(argv)


def settings_from_args(args: argparse.Namespace) -> SyncSettings:
    tag_response_binary = normalize_tag_response_stream_binary(args.tag_response_binary)
    tag_response_payload_binary, tag_response_parity_binary = normalize_tag_response_binary_args(
        args.tag_response_payload_binary,
        args.tag_response_parity_binary,
    )
    if tag_response_binary is not None and tag_response_payload_binary is not None:
        raise ValueError(
            "Use either --tag-response-binary or the --tag-response-payload-binary/--tag-response-parity-binary pair, not both."
        )
    settings = SyncSettings(
        mode=args.mode,
        port=args.port,
        reader_setup_command=args.reader_setup_command,
        reader_command=args.reader_command,
        serial_timeout_s=args.serial_timeout_s,
        reader_command_delay_s=args.reader_command_delay_s,
        loop=args.loop,
        loop_delay_s=args.loop_delay_s,
        tag_bytes_hex=(
            normalize_hex_bytes(args.tag_bytes)
            if tag_response_binary is None and tag_response_payload_binary is None
            else args.tag_bytes
        ),
        tag_response_binary=tag_response_binary,
        tag_response_payload_binary=tag_response_payload_binary,
        tag_response_parity_binary=tag_response_parity_binary,
        data_rate_hz=args.data_rate,
        frame_delay_fc=args.frame_delay_fc,
        gap_us=args.gap_us,
        tag_output_mode=args.tag_output_mode,
        tag_devices=args.tag_devices,
        trigger_timeout_s=args.trigger_timeout_s,
        trigger_input_sample_rate_hz=args.trigger_input_rate,
        trigger_chunk_samples=args.trigger_chunk_samples,
        trigger_arm_settle_s=args.trigger_arm_settle_s,
        w1_bias_voltage_v=args.w1_bias_voltage,
        device2_w1_high_voltage_v=args.w1_high_voltage,
        device2_w1_low_voltage_v=args.w1_low_voltage,
        device2_w1_high_samples=args.w1_high_samples,
        device2_w1_low_samples=args.w1_low_samples,
        w2_amplitude_v=args.w2_amplitude,
        w2_sample_rate_hz=args.w2_sample_rate,
        allow_noniso_w2_rate=args.allow_noniso_w2_rate,
        tag_direct_output=args.tag_direct_output,
        vplus_voltage_v=args.vplus,
        dry_run=args.dry_run,
    )
    validate_settings(settings)
    return settings


def print_summary(
    settings: SyncSettings,
    pattern: Sequence[int],
    timing: TagResponseTiming,
    device2_w1_waveform: Sequence[float] | None = None,
) -> None:
    print("")
    print("RE41 + ADALM2000 Control Configuration")
    print(f"  Mode            : {settings.mode}")
    print(f"  Tag devices     : {settings.tag_devices}")
    if settings.tag_devices == TAG_DEVICES_BOTH:
        print(f"  M2K serial 1    : {DEFAULT_M2K_DEVICE_1_SERIAL}")
        print(f"  M2K serial 2    : {DEFAULT_M2K_DEVICE_2_SERIAL}")
    elif settings.tag_devices == TAG_DEVICES_DEVICE_2:
        print(f"  M2K serial      : {DEFAULT_M2K_DEVICE_2_SERIAL}")
    else:
        print(f"  M2K serial      : {DEFAULT_M2K_DEVICE_1_SERIAL}")
    print(f"  M2K V+          : {settings.vplus_voltage_v:.3f} V")
    print(f"  W1 bias         : {settings.w1_bias_voltage_v:.3f} V")
    print(f"  W2 amplitude    : {settings.w2_amplitude_v:.3f} V")
    print(f"  W2 sample rate  : {settings.w2_sample_rate_hz:,} samples/s")
    if device2_w1_waveform is not None:
        print(f"  Device2 W1 idle : {DEFAULT_DEVICE2_W1_IDLE_VOLTAGE_V:.3f} V")
        print(
            f"  Device2 W1 wave : {settings.device2_w1_high_voltage_v:.3f} V x {settings.device2_w1_high_samples} samples, "
            f"{settings.device2_w1_low_voltage_v:.3f} V x {settings.device2_w1_low_samples} samples"
        )
        print(f"  Device2 W1 size : {len(device2_w1_waveform)} samples")
    if settings.mode in (MODE_READER, MODE_COMBINED):
        print(f"  RE41 port       : {settings.port}")
        if settings.mode == MODE_READER:
            print(f"  Setup command   : {settings.reader_setup_command}")
        print(f"  Reader command  : {settings.reader_command}")
    if settings.mode in (MODE_TAG, MODE_COMBINED):
        tag_response_source, framed_bits = resolve_tag_response_framed_bits(settings)
        if tag_response_source == "binary-symbols":
            print("  Tag source      : explicit binary/collision symbol stream")
            print(f"  Tag bits        : {settings.tag_response_binary}")
        elif tag_response_source == "binary-payload-parity":
            print("  Tag source      : explicit binary payload/parity")
            print(f"  Tag payload     : {settings.tag_response_payload_binary}")
            print(f"  Tag parity      : {settings.tag_response_parity_binary}")
        else:
            print("  Tag source      : hex bytes with auto odd parity")
            print(f"  Tag bytes       : {settings.tag_bytes_hex}")
        if settings.data_rate_hz in BPSK_TAG_RESPONSE_CYCLES_PER_BIT:
            print(
                "  Tag encoding    : "
                f"1=normal-phase {timing.subcarrier_cycles_per_bit} cycles, "
                f"0=inverted-phase {timing.subcarrier_cycles_per_bit} cycles, "
                "C=normal-phase collision bit"
            )
            print("  Tag SOF         : 32-cycle preamble, then inverted sync bit for 1 etu")
        else:
            print("  Tag encoding    : 1=H->L, 0=L->H, C=full-subcarrier collision bit")
        print(f"  Tag bit stream  : {''.join(str(bit) for bit in framed_bits)}")
        print(f"  Data rate       : {settings.data_rate_hz:,} bps")
        print(f"  Effective rate  : {timing.effective_data_rate_hz:,.1f} bps")
        print(f"  Bit time        : {timing.bit_time_us:.3f} us")
        print(f"  Half-bit time   : {timing.half_bit_time_us:.3f} us")
        print(f"  Subcarrier      : {timing.subcarrier_freq_hz:,.1f} Hz (fc/{timing.subcarrier_divisor})")
        if settings.data_rate_hz in BPSK_TAG_RESPONSE_CYCLES_PER_BIT:
            print(f"  Subcarrier/bit  : {timing.subcarrier_cycles_per_bit} cycles")
        else:
            print(f"  Subcarrier/bit  : {timing.subcarrier_cycles_per_bit} cycles ({timing.subcarrier_cycles_per_half_bit} per half-bit)")
        print(f"  Frame delay     : {settings.frame_delay_fc} / fc ({(settings.frame_delay_fc / timing.sample_rate_hz) * 1e6:.3f} us)")
        print(f"  Tail gap        : {settings.gap_us:.3f} us")
        print(f"  Pattern samples : {len(pattern)}")
        print("  W2 output       : W2 -> CTL_LOADMOD")
        if settings.w2_sample_rate_hz != timing.sample_rate_hz:
            target_half_bit_samples = (timing.samples_per_half_bit / timing.sample_rate_hz) * settings.w2_sample_rate_hz
            target_bit_samples = (timing.samples_per_bit / timing.sample_rate_hz) * settings.w2_sample_rate_hz
            realized_frame_delay_samples = round((settings.frame_delay_fc / timing.sample_rate_hz) * settings.w2_sample_rate_hz)
            lower_half_samples = math.floor(target_half_bit_samples)
            upper_half_samples = math.ceil(target_half_bit_samples)
            print("  W2 timing mode  : bench/non-ISO sample-rate override")
            print(f"  Target bit      : {timing.bit_time_us:.3f} us using {target_bit_samples:.3f} W2 samples")
            print(f"  Target half     : {timing.half_bit_time_us:.3f} us using {target_half_bit_samples:.3f} W2 samples")
            print(f"  Half-bit dither : {lower_half_samples}/{upper_half_samples} samples on W2")
            print(f"  DFT samples     : {realized_frame_delay_samples} samples on W2")
    if settings.mode == MODE_TAG:
        print(f"  Tag output mode : {settings.tag_output_mode}")
        if settings.tag_direct_output:
            if settings.tag_output_mode == TAG_OUTPUT_CYCLIC:
                print("  Timing model    : direct cyclic W2 playback -> repeated FDT + SOF/ATQA/EOF")
            else:
                print("  Timing model    : direct one-shot W2 playback -> buffered FDT + SOF/ATQA/EOF")
        else:
            print("  Trigger input   : T1/TI falling edge")
            print(f"  Arm settle      : {settings.trigger_arm_settle_s:.6f} s")
            if settings.tag_output_mode == TAG_OUTPUT_CYCLIC:
                print("  Timing model    : T1/TI falling edge -> W2 hardware trigger with buffer rearm -> repeated FDT + SOF/ATQA/EOF")
            else:
                print("  Timing model    : T1/TI falling edge -> W2 hardware trigger -> buffered FDT + SOF/ATQA/EOF")
    if settings.mode == MODE_COMBINED:
        print(f"  Tag output mode : {settings.tag_output_mode}")
        print("  Trigger input   : T1/TI falling edge")
        print(f"  Arm settle      : {settings.trigger_arm_settle_s:.6f} s")
        if settings.tag_output_mode == TAG_OUTPUT_CYCLIC:
            print("  Timing model    : T1/TI falling edge -> W2 hardware trigger with buffer rearm -> repeated FDT + SOF/ATQA/EOF")
        else:
            print("  Timing model    : T1/TI falling edge -> W2 hardware trigger -> buffered FDT + SOF/ATQA/EOF")


def build_tag_pattern(settings: SyncSettings, include_frame_delay: bool) -> tuple[TagResponseTiming, List[int]]:
    timing = resolve_tag_response_timing(settings.data_rate_hz)
    _, framed_bits = resolve_tag_response_framed_bits(settings)
    pattern = enforce_pattern_constraints(
        generate_tag_response_from_framed_bits(
            framed_bits=framed_bits,
            data_rate_hz=settings.data_rate_hz,
            frame_delay_fc=settings.frame_delay_fc if include_frame_delay else 0,
            gap_us=settings.gap_us,
            output_sample_rate_hz=settings.w2_sample_rate_hz,
            allow_noniso_timing=settings.allow_noniso_w2_rate,
        )
    )
    return timing, pattern


def build_tag_waveform(settings: SyncSettings, include_frame_delay: bool) -> tuple[TagResponseTiming, List[int], List[float]]:
    timing, pattern = build_tag_pattern(settings, include_frame_delay=include_frame_delay)
    waveform = analog_waveform_from_pattern(pattern, settings.w2_amplitude_v)
    return timing, pattern, waveform


def run_tag_only_device1(settings: SyncSettings, timing: TagResponseTiming, waveform: Sequence[float]) -> int:
    ctx = None
    aout = None
    pwr = None
    try:
        ctx, aout, pwr = initialize_m2k_power_and_bias(settings)
        if settings.tag_direct_output:
            print("")
            if settings.tag_output_mode == TAG_OUTPUT_CYCLIC:
                push_w2_pattern_cyclic(aout, waveform)
                print("Tag mode started. W2 is outputting the frame continuously without T1/TI trigger. Press Ctrl+C to stop.")
                while True:
                    time.sleep(0.5)
            else:
                push_w2_pattern_once(aout, waveform)
                wait_for_w2_push_completion(aout, (len(waveform) / settings.w2_sample_rate_hz) + 0.5)
                print("Tag mode direct one-shot W2 output completed.")
                return 0

        prepare_w2_hardware_trigger_on_t1_falling_edge(
            aout,
            waveform,
            rearm_on_trigger=(settings.tag_output_mode == TAG_OUTPUT_CYCLIC),
        )
        if settings.trigger_arm_settle_s > 0:
            time.sleep(settings.trigger_arm_settle_s)

        print("")
        if settings.tag_output_mode == TAG_OUTPUT_CYCLIC:
            print("Tag mode armed. Waiting for T1/TI falling edges to trigger repeated W2 responses. Press Ctrl+C to stop.")
            while True:
                time.sleep(0.5)
        else:
            print("Tag mode armed. Waiting for one T1/TI falling edge to trigger W2.")
            playback_timeout_s = settings.trigger_timeout_s + (len(waveform) / timing.sample_rate_hz) + 0.5
            wait_for_w2_push_completion(aout, playback_timeout_s)
            print("")
            print("One T1/TI-triggered W2 tag response completed.")
            return 0
    except KeyboardInterrupt:
        print("")
        print("Stopped by user.")
        return 0
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    finally:
        shutdown_m2k_power_and_bias(ctx, aout, pwr)


def run_tag_only_device2_worker(settings: SyncSettings, device2_w1_waveform: Sequence[float]) -> int:
    ctx = None
    aout = None
    pwr = None
    ctrl_handler = install_device2_console_ctrl_handler()
    try:
        ctx, aout, pwr = initialize_device2_w1_output(settings)
        prepare_w1_hardware_trigger_on_t1_falling_edge(
            aout,
            device2_w1_waveform,
            sample_rate_hz=settings.w2_sample_rate_hz,
            rearm_on_trigger=(settings.tag_output_mode == TAG_OUTPUT_CYCLIC),
        )
        if settings.trigger_arm_settle_s > 0:
            time.sleep(settings.trigger_arm_settle_s)

        print("")
        if settings.tag_output_mode == TAG_OUTPUT_CYCLIC:
            print("Tag mode armed. adalm_device_2/W1 is holding idle high and waiting for T1/TI falling edges to trigger repeated hardware-triggered W1 waveforms. Press Ctrl+C to stop.")
            while True:
                time.sleep(0.5)

        print("Tag mode armed. Waiting for one T1/TI falling edge to trigger W1.")
        playback_timeout_s = settings.trigger_timeout_s + (len(device2_w1_waveform) / settings.w2_sample_rate_hz) + 0.5
        wait_for_w1_push_completion(aout, playback_timeout_s)
        print("")
        print("One T1/TI-triggered W1 tag response completed.")
        return 0
    except KeyboardInterrupt:
        print("")
        print("Stopped by user.")
        fast_exit_after_keyboard_interrupt()
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    finally:
        uninstall_device2_console_ctrl_handler(ctrl_handler)
        shutdown_m2k_power_and_bias(ctx, aout, pwr)


def run_tag_only_device2(settings: SyncSettings) -> int:
    ctx1 = None
    aout1 = None
    pwr1 = None
    worker = None
    try:
        ctx1, aout1, pwr1 = initialize_device1_support_power_and_w1_bias(settings)
        worker = start_device2_worker_process(settings)
        print("")
        print("adalm_device_1 keeps V+ and W1 bias on for the AFE supply while W2 stays disabled, and adalm_device_2/W1 runs on a hardware-trigger path inside a subprocess worker. Press Ctrl+C to stop.")
        while True:
            exit_code = worker.poll()
            if exit_code is not None:
                if exit_code == 0:
                    return 0
                raise RuntimeError(f"adalm_device_2 worker exited unexpectedly with code {exit_code}.")
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("")
        print("Stopped by user.")
        if worker is not None and worker.poll() is None:
            kill_process_tree(worker.pid)
        return 0
    except Exception as exc:
        print(f"Error: {exc}")
        if worker is not None and worker.poll() is None:
            kill_process_tree(worker.pid)
        return 1
    finally:
        if worker is not None and worker.poll() is None:
            kill_process_tree(worker.pid)
        shutdown_m2k_power_and_bias(ctx1, aout1, pwr1)


def run_tag_only_both_devices(settings: SyncSettings, waveform: Sequence[float]) -> int:
    ctx1 = None
    aout1 = None
    pwr1 = None
    worker = None
    try:
        ctx1, aout1, pwr1 = initialize_m2k_power_and_bias(settings)
        worker = start_device2_worker_process(settings)
        prepare_w2_hardware_trigger_on_t1_falling_edge(
            aout1,
            waveform,
            rearm_on_trigger=True,
        )
        if settings.trigger_arm_settle_s > 0:
            time.sleep(settings.trigger_arm_settle_s)

        print("")
        print("Tag mode armed. adalm_device_1/W2 stays on the original hardware-trigger path, and adalm_device_2/W1 is armed on a matching hardware-trigger path inside a subprocess worker. Press Ctrl+C to stop the whole process tree immediately.")
        while True:
            exit_code = worker.poll()
            if exit_code is not None:
                if exit_code == 0:
                    return 0
                raise RuntimeError(f"adalm_device_2 worker exited unexpectedly with code {exit_code}.")
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("")
        print("Stopped by user.")
        if worker is not None and worker.poll() is None:
            kill_process_tree(worker.pid)
        return 0
    except Exception as exc:
        print(f"Error: {exc}")
        if worker is not None and worker.poll() is None:
            kill_process_tree(worker.pid)
        return 1
    finally:
        if worker is not None and worker.poll() is None:
            kill_process_tree(worker.pid)
        shutdown_m2k_power_and_bias(ctx1, aout1, pwr1)


def run_reader_only(settings: SyncSettings) -> int:
    print("")
    print("Reader standalone mode")
    print(f"  RE41 port      : {settings.port}")
    print(f"  Setup command  : {settings.reader_setup_command}")
    print(f"  Reader command : {settings.reader_command}")
    print(f"  M2K V+         : {settings.vplus_voltage_v:.3f} V")
    print(f"  W1 bias        : {settings.w1_bias_voltage_v:.3f} V")
    print(f"  W2 amplitude   : {settings.w2_amplitude_v:.3f} V")
    print(f"  Loop           : {'on' if settings.loop else 'off'}")
    if settings.loop:
        print(f"  Loop delay     : {settings.loop_delay_s:.3f} s")

    if settings.dry_run:
        print("")
        print("Dry run completed successfully.")
        return 0

    client = RE41SerialClient(settings.port, settings.serial_timeout_s)
    ctx = None
    aout = None
    pwr = None
    try:
        client.open()
        ctx, aout, pwr = initialize_m2k_power_and_bias(settings)
        setup_response = client.send_cmd(settings.reader_setup_command, DEFAULT_SETUP_SETTLE_DELAY_S)
        if reader_response_indicates_error(setup_response):
            raise RuntimeError(
                "RE41 rejected reader_setup_command.\n"
                f"Raw RE41 response:\n{setup_response}"
            )

        iteration = 0
        while True:
            iteration += 1
            command_response = client.send_cmd(settings.reader_command, settings.reader_command_delay_s)
            if reader_response_indicates_error(command_response):
                raise RuntimeError(
                    "RE41 rejected reader_command.\n"
                    f"Raw RE41 response:\n{command_response}"
                )

            print("")
            if settings.loop:
                print(f"Reader standalone loop iteration {iteration} completed.")
            else:
                print("Reader standalone command completed.")
            if command_response:
                print("RE41 response:")
                print(command_response)

            if not settings.loop:
                return 0
            time.sleep(settings.loop_delay_s)
    except KeyboardInterrupt:
        print("")
        print("Stopped by user.")
        return 0
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    finally:
        shutdown_m2k_power_and_bias(ctx, aout, pwr)
        client.close()


def run_tag_only(settings: SyncSettings) -> int:
    timing, pattern, waveform = build_tag_waveform(settings, include_frame_delay=True)
    device2_w1_waveform = build_device2_w1_waveform(settings) if settings.tag_devices in (TAG_DEVICES_DEVICE_2, TAG_DEVICES_BOTH) else None
    print_summary(settings, pattern, timing, device2_w1_waveform=device2_w1_waveform)

    if settings.dry_run:
        print("")
        print("Dry run completed successfully.")
        return 0
    if settings.tag_devices == TAG_DEVICES_DEVICE_1:
        return run_tag_only_device1(settings, timing, waveform)
    if settings.tag_devices == TAG_DEVICES_DEVICE_2:
        return run_tag_only_device2(settings)
    return run_tag_only_both_devices(settings, waveform)


def run_sync_once(settings: SyncSettings) -> int:
    timing, pattern, waveform = build_tag_waveform(settings, include_frame_delay=True)
    print_summary(settings, pattern, timing)

    if settings.dry_run:
        print("")
        print("Dry run completed successfully.")
        return 0

    client = RE41SerialClient(settings.port, settings.serial_timeout_s)
    ctx = None
    aout = None
    pwr = None
    reader_output = {"command": ""}
    playback_timeout_s = settings.trigger_timeout_s + (len(waveform) / timing.sample_rate_hz) + 0.5

    try:
        client.open()
        ctx, aout, pwr = initialize_m2k_power_and_bias(settings)
        iteration = 0

        while True:
            iteration += 1
            if iteration == 1 or settings.tag_output_mode == TAG_OUTPUT_ONESHOT:
                prepare_w2_hardware_trigger_on_t1_falling_edge(
                    aout,
                    waveform,
                    rearm_on_trigger=(settings.tag_output_mode == TAG_OUTPUT_CYCLIC),
                )
                if settings.trigger_arm_settle_s > 0:
                    time.sleep(settings.trigger_arm_settle_s)

            reader_output["command"] = client.send_cmd(settings.reader_command, settings.reader_command_delay_s)
            print("")
            print_reader_response("command", reader_output["command"])
            if reader_response_indicates_error(reader_output["command"]):
                raise RuntimeError(
                    "RE41 rejected reader_command. Replace --reader-command with the real REQA syntax.\n"
                    f"Raw RE41 response:\n{reader_output['command']}"
                )
            wait_for_w2_push_completion(aout, playback_timeout_s)

            print("")
            if settings.loop:
                if settings.tag_output_mode == TAG_OUTPUT_CYCLIC:
                    print(f"Combined loop iteration {iteration} completed with W2 trigger rearm.")
                else:
                    print(f"Combined loop iteration {iteration} completed with W2 re-armed one-shot.")
            else:
                if settings.tag_output_mode == TAG_OUTPUT_CYCLIC:
                    print("Reader command sent and one T1/TI-triggered W2 tag response completed with trigger rearm enabled.")
                else:
                    print("Reader command sent and one T1/TI-triggered W2 tag response completed.")

            if not settings.loop:
                return 0
            if settings.loop_delay_s > 0:
                time.sleep(settings.loop_delay_s)
    except KeyboardInterrupt:
        print("")
        print("Stopped by user.")
        return 0
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    finally:
        shutdown_m2k_power_and_bias(ctx, aout, pwr)
        client.close()


def main(argv: Sequence[str]) -> int:
    try:
        args = parse_args(argv)
        settings = settings_from_args(args)
    except ValueError as exc:
        print(f"Error: {exc}")
        return 1
    if getattr(args, "device2_worker", False):
        device2_w1_waveform = build_device2_w1_waveform(settings)
        return run_tag_only_device2_worker(settings, device2_w1_waveform)
    if settings.mode == MODE_READER:
        return run_reader_only(settings)
    if settings.mode == MODE_TAG:
        return run_tag_only(settings)
    return run_sync_once(settings)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
