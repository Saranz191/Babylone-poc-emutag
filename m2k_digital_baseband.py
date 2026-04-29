"""
Digital baseband generator for ADALM2000 using libm2k.

The script outputs a serial 0/1 bitstream on DIO0 through the
Digital Pattern Generator. Timing is derived from the 13.56 MHz
RF carrier reference so that the generated baseband stays aligned
with common RFID/NFC symbol rates.
"""

from __future__ import annotations

import argparse
import os
import random
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Sequence, Tuple

CARRIER_FREQUENCY_HZ = 13_560_000
DIO_CHANNEL = 0
DEFAULT_RANDOM_SEED = 1356
LIBM2K_VERSION = "0.9.0"
ANALOG_OUT_CHANNEL = 0
DEFAULT_ANALOG_OUT_VOLTAGE_V = 1.5
POWER_SUPPLY_POSITIVE_CHANNEL = 0
DEFAULT_POWER_SUPPLY_POSITIVE_VOLTAGE_V = 3.3
DEFAULT_TAG_RESPONSE_HEX = "04 00"
DEFAULT_FRAME_DELAY_FC = 1172
_DLL_HANDLES = []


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
        if candidate is None:
            continue

        if not candidate.exists():
            continue

        if not (candidate / "libm2k.dll").exists():
            continue

        _DLL_HANDLES.append(os.add_dll_directory(str(candidate)))
        configured_paths.append(candidate)
        break

    return configured_paths


CONFIGURED_DLL_PATHS = configure_libm2k_dll_search_path()

try:
    import libm2k
except ImportError as exc:  # pragma: no cover - depends on local hardware setup
    libm2k = None
    LIBM2K_IMPORT_ERROR = exc
else:
    LIBM2K_IMPORT_ERROR = None


@dataclass(frozen=True)
class ModeConfig:
    name: str
    display_name: str
    symbol_rate_hz: float
    sample_rate_hz: int
    samples_per_symbol: int

    @property
    def bit_duration_s(self) -> float:
        return self.samples_per_symbol / self.sample_rate_hz

    @property
    def bit_duration_us(self) -> float:
        return self.bit_duration_s * 1e6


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
    def bit_time_s(self) -> float:
        return self.samples_per_bit / self.sample_rate_hz

    @property
    def bit_time_us(self) -> float:
        return self.bit_time_s * 1e6


@dataclass
class GeneratorSettings:
    mode_name: str = "MODE_ISO14443A"
    signal_profile: str = "raw"
    payload_type: str = "alternating"
    bit_count: int = 32
    seed: int = DEFAULT_RANDOM_SEED
    custom_bitstring: str = "1010"
    analog_out_voltage_v: float = DEFAULT_ANALOG_OUT_VOLTAGE_V
    power_supply_positive_voltage_v: float = DEFAULT_POWER_SUPPLY_POSITIVE_VOLTAGE_V
    tag_response_hex: str = DEFAULT_TAG_RESPONSE_HEX
    data_rate_hz: int = 106_000
    gap_us: float = 0.0
    frame_delay_fc: int = DEFAULT_FRAME_DELAY_FC


MODE_ISO14443A = "MODE_ISO14443A"
MODE_ISO14443B = "MODE_ISO14443B"
MODE_ISO15693 = "MODE_ISO15693"
MODE_FELICA_212K = "MODE_FELICA_212K"
MODE_FELICA_424K = "MODE_FELICA_424K"


MODE_CONFIGS: Dict[str, ModeConfig] = {
    MODE_ISO14443A: ModeConfig(
        name=MODE_ISO14443A,
        display_name="ISO14443 Type A",
        symbol_rate_hz=CARRIER_FREQUENCY_HZ / 128,
        sample_rate_hz=CARRIER_FREQUENCY_HZ,
        samples_per_symbol=128,
    ),
    MODE_ISO14443B: ModeConfig(
        name=MODE_ISO14443B,
        display_name="ISO14443 Type B",
        symbol_rate_hz=CARRIER_FREQUENCY_HZ / 128,
        sample_rate_hz=CARRIER_FREQUENCY_HZ,
        samples_per_symbol=128,
    ),
    MODE_ISO15693: ModeConfig(
        name=MODE_ISO15693,
        display_name="ISO15693",
        symbol_rate_hz=CARRIER_FREQUENCY_HZ / 512,
        sample_rate_hz=CARRIER_FREQUENCY_HZ,
        samples_per_symbol=512,
    ),
    MODE_FELICA_212K: ModeConfig(
        name=MODE_FELICA_212K,
        display_name="Felica 212 kbps",
        symbol_rate_hz=CARRIER_FREQUENCY_HZ / 64,
        sample_rate_hz=CARRIER_FREQUENCY_HZ,
        samples_per_symbol=64,
    ),
    MODE_FELICA_424K: ModeConfig(
        name=MODE_FELICA_424K,
        display_name="Felica 424 kbps",
        symbol_rate_hz=CARRIER_FREQUENCY_HZ / 32,
        sample_rate_hz=CARRIER_FREQUENCY_HZ,
        samples_per_symbol=32,
    ),
}


SIGNAL_PROFILES = ("raw", "iso14443a_tag", "tag_response")
PAYLOAD_TYPES = ("alternating", "test", "random", "custom")
TAG_RESPONSE_SUBCARRIER_DIVISORS: Dict[int, int] = {
    106_000: 16,
    212_000: 64,
    424_000: 32,
    848_000: 16,
    1_700_000: 8,
    3_390_000: 4,
    6_780_000: 2,
}
TAG_RESPONSE_BIT_DIVISORS: Dict[int, int] = {
    106_000: 128,
    212_000: 64,
    424_000: 32,
    848_000: 16,
    1_700_000: 8,
    3_390_000: 4,
    6_780_000: 2,
}


def ensure_libm2k_available() -> None:
    if libm2k is not None:
        return

    details = [
        "libm2k is not available or its native DLL dependencies are missing.",
        f"Current Python: {sys.version.split()[0]} ({sys.executable})",
        "Recommended Python on this machine: 3.11",
        "Try running this script with: py -3.11 m2k_digital_baseband.py",
        "Install the libm2k Python wheel for your interpreter and make sure a matching",
        "Windows runtime folder is available, or set LIBM2K_DLL_DIR to that folder.",
    ]
    if CONFIGURED_DLL_PATHS:
        details.append("Configured DLL search paths:")
        details.extend(f"  - {dll_path}" for dll_path in CONFIGURED_DLL_PATHS)
    if LIBM2K_IMPORT_ERROR is not None:
        details.append(f"Original import error: {LIBM2K_IMPORT_ERROR}")
    raise RuntimeError("\n".join(details))


def bits_from_bytes(data: Iterable[int]) -> List[int]:
    bits: List[int] = []
    for byte in data:
        for shift in range(7, -1, -1):
            bits.append((byte >> shift) & 0x1)
    return bits


def bits_from_bytes_lsb_first(data: Iterable[int]) -> List[int]:
    bits: List[int] = []
    for byte in data:
        for shift in range(8):
            bits.append((byte >> shift) & 0x1)
    return bits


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

    values: List[int] = []
    for token in tokens:
        token = token.strip()
        if token.lower().startswith("0x"):
            token = token[2:]
        if len(token) != 2:
            raise ValueError(f"Each byte must use exactly two hex digits: {token!r}")
        try:
            values.append(int(token, 16))
        except ValueError as exc:
            raise ValueError(f"Invalid hex byte: {token!r}") from exc
    return bytes(values)


def atqa_bytes() -> bytes:
    return bytes([0x04, 0x00])


def bits_with_odd_parity_lsb_first(data: Iterable[int]) -> List[int]:
    framed_bits: List[int] = []
    for byte in data:
        byte_bits = [(byte >> shift) & 0x1 for shift in range(8)]
        parity_bit = 0 if (sum(byte_bits) % 2) else 1
        framed_bits.extend(byte_bits)
        framed_bits.append(parity_bit)
    return framed_bits


def resolve_tag_response_timing(data_rate_hz: int) -> TagResponseTiming:
    if data_rate_hz not in TAG_RESPONSE_SUBCARRIER_DIVISORS:
        supported_rates = ", ".join(str(rate) for rate in TAG_RESPONSE_SUBCARRIER_DIVISORS)
        raise ValueError(f"Unsupported data rate {data_rate_hz}. Supported rates: {supported_rates}")

    bit_divisor = TAG_RESPONSE_BIT_DIVISORS[data_rate_hz]
    subcarrier_divisor = TAG_RESPONSE_SUBCARRIER_DIVISORS[data_rate_hz]
    if bit_divisor % 2 != 0:
        raise ValueError("Bit divisor must produce an integer number of half-bit samples.")
    if subcarrier_divisor % 2 != 0:
        raise ValueError("Subcarrier divisor must produce an integer number of half-bit samples.")

    sample_rate_hz = CARRIER_FREQUENCY_HZ
    samples_per_bit = bit_divisor
    samples_per_half_bit = samples_per_bit // 2
    samples_per_subcarrier_cycle = subcarrier_divisor
    subcarrier_freq_hz = sample_rate_hz / samples_per_subcarrier_cycle
    effective_data_rate_hz = sample_rate_hz / samples_per_bit

    return TagResponseTiming(
        requested_data_rate_hz=data_rate_hz,
        effective_data_rate_hz=effective_data_rate_hz,
        subcarrier_divisor=subcarrier_divisor,
        subcarrier_freq_hz=subcarrier_freq_hz,
        sample_rate_hz=sample_rate_hz,
        samples_per_bit=samples_per_bit,
        samples_per_half_bit=samples_per_half_bit,
        samples_per_subcarrier_cycle=samples_per_subcarrier_cycle,
    )


def gap_samples_from_us(gap_us: float, sample_rate_hz: int) -> int:
    if gap_us < 0:
        raise ValueError("gap_us must be >= 0.")
    return round((gap_us * 1e-6) * sample_rate_hz)


def frame_delay_samples_from_fc(frame_delay_fc: int) -> int:
    if frame_delay_fc < 0:
        raise ValueError("frame_delay_fc must be >= 0.")
    return frame_delay_fc


def levels_for_channel(samples: Sequence[int], channel: int) -> List[int]:
    if channel < 0:
        raise ValueError("channel must be >= 0.")
    return [(sample >> channel) & 0x1 for sample in samples]


def find_falling_edge_index(levels: Sequence[int], previous_level: int = 0) -> Tuple[int, int]:
    last_level = 1 if previous_level else 0
    for index, raw_level in enumerate(levels):
        level = 1 if raw_level else 0
        if last_level == 1 and level == 0:
            return index, level
        last_level = level
    return -1, last_level


def remaining_fdt_after_chunk_s(
    frame_delay_fc: int,
    input_sample_rate_hz: int,
    chunk_sample_count: int,
    edge_index: int,
) -> float:
    frame_delay_samples_from_fc(frame_delay_fc)
    if input_sample_rate_hz <= 0:
        raise ValueError("input_sample_rate_hz must be > 0.")
    if chunk_sample_count <= 0:
        raise ValueError("chunk_sample_count must be > 0.")
    if edge_index < 0:
        return frame_delay_fc / input_sample_rate_hz

    elapsed_after_edge = max(0, chunk_sample_count - edge_index - 1)
    remaining_samples = max(0, frame_delay_fc - elapsed_after_edge)
    return remaining_samples / input_sample_rate_hz


def manchester_gate_levels(bits: Sequence[int]) -> List[int]:
    gate_levels: List[int] = []
    for bit in bits:
        if bit not in (0, 1):
            raise ValueError(f"Manchester input bits must be 0 or 1, got {bit!r}")
        gate_levels.extend((1, 0) if bit else (0, 1))
    return gate_levels


def generate_square_subcarrier(
    sample_count: int,
    samples_per_cycle: int,
    initial_phase_samples: int = 0,
) -> List[int]:
    if sample_count <= 0:
        return []
    if samples_per_cycle < 2:
        raise ValueError("Subcarrier cycle requires at least 2 samples.")
    if samples_per_cycle % 2 != 0:
        raise ValueError("Subcarrier cycle must have an even number of samples for a 50% duty cycle.")

    half_cycle_samples = samples_per_cycle // 2
    return [
        1 if ((sample_index + initial_phase_samples) % samples_per_cycle) < half_cycle_samples else 0
        for sample_index in range(sample_count)
    ]


def build_tag_response_gate_levels(data_bytes: Iterable[int]) -> List[int]:
    sof_gate_levels = [1, 0]
    payload_gate_levels = manchester_gate_levels(bits_with_odd_parity_lsb_first(data_bytes))
    eof_gate_levels = [0, 0]
    return sof_gate_levels + payload_gate_levels + eof_gate_levels


def generate_tag_response(
    data_bytes: Iterable[int],
    data_rate_hz: int,
    gap_us: float = 0.0,
    frame_delay_fc: int = DEFAULT_FRAME_DELAY_FC,
) -> List[int]:
    timing = resolve_tag_response_timing(data_rate_hz)
    gate_levels = build_tag_response_gate_levels(data_bytes)
    gate_pattern = ([0] * frame_delay_samples_from_fc(frame_delay_fc)) + oversample_bits(
        gate_levels,
        timing.samples_per_half_bit,
    )
    subcarrier_pattern = generate_square_subcarrier(
        len(gate_pattern),
        timing.samples_per_subcarrier_cycle,
    )
    waveform = [1 if gate and carrier else 0 for gate, carrier in zip(gate_pattern, subcarrier_pattern)]
    waveform.extend([0] * gap_samples_from_us(gap_us, timing.sample_rate_hz))
    return waveform


def alternating_bits(bit_count: int) -> List[int]:
    return [index & 0x1 for index in range(bit_count)]


def random_bits(bit_count: int, seed: int = DEFAULT_RANDOM_SEED) -> List[int]:
    rng = random.Random(seed)
    return [rng.getrandbits(1) for _ in range(bit_count)]


def test_frame_bits(mode_name: str) -> List[int]:
    # These frames are generic lab patterns chosen to create visible edges.
    frame_map = {
        MODE_ISO14443A: bytes([0x26, 0x93, 0x20, 0xA5]),
        MODE_ISO14443B: bytes([0x05, 0x00, 0x08, 0x5A]),
        MODE_ISO15693: bytes([0x26, 0x01, 0x00, 0xC3]),
        MODE_FELICA_212K: bytes([0x00, 0xFF, 0xA5, 0x5A]),
        MODE_FELICA_424K: bytes([0x12, 0x34, 0x56, 0x78]),
    }
    return bits_from_bytes(frame_map[mode_name])


def normalize_bitstring(raw_bitstring: str) -> str:
    normalized = "".join(char for char in raw_bitstring if char in ("0", "1"))
    if not normalized:
        raise ValueError("Custom bitstring must contain at least one 0 or 1.")

    invalid_chars = [char for char in raw_bitstring if not (char in ("0", "1") or char.isspace() or char in "_,-")]
    if invalid_chars:
        raise ValueError(
            f"Custom bitstring contains invalid characters: {''.join(sorted(set(invalid_chars)))}"
        )

    return normalized


def custom_bits(raw_bitstring: str) -> List[int]:
    return [int(char) for char in normalize_bitstring(raw_bitstring)]


def build_payload_bits(
    payload_type: str,
    mode_name: str,
    bit_count: int,
    seed: int = DEFAULT_RANDOM_SEED,
    custom_bitstring_value: str = "",
) -> List[int]:
    if payload_type == "alternating":
        return alternating_bits(bit_count)
    if payload_type == "random":
        return random_bits(bit_count, seed=seed)
    if payload_type == "test":
        return test_frame_bits(mode_name)
    if payload_type == "custom":
        return custom_bits(custom_bitstring_value)
    raise ValueError(f"Unsupported payload type: {payload_type}")


def generate_subcarrier_cycle(samples_per_cycle: int) -> List[int]:
    if samples_per_cycle < 2:
        raise ValueError("Subcarrier cycle requires at least 2 samples.")

    high_samples = samples_per_cycle // 2
    low_samples = samples_per_cycle - high_samples
    return ([1] * high_samples) + ([0] * low_samples)


def generate_iso14443a_tag_pattern(
    payload_bits: Sequence[int],
    config: ModeConfig,
) -> List[int]:
    if config.name != MODE_ISO14443A:
        raise ValueError("iso14443a_tag profile is only valid with MODE_ISO14443A.")

    subcarrier_samples = int(config.sample_rate_hz / (CARRIER_FREQUENCY_HZ / 16))
    if subcarrier_samples <= 0:
        raise ValueError("Invalid subcarrier sample count.")

    if config.samples_per_symbol % 2 != 0:
        raise ValueError("ISO14443A bit duration must be divisible by 2.")

    half_bit_samples = config.samples_per_symbol // 2
    if half_bit_samples % subcarrier_samples != 0:
        raise ValueError("Half-bit duration must align with an integer number of subcarrier cycles.")

    cycles_per_half_bit = half_bit_samples // subcarrier_samples
    active_half = generate_subcarrier_cycle(subcarrier_samples) * cycles_per_half_bit
    inactive_half = [0] * half_bit_samples

    sequence_d = active_half + inactive_half
    sequence_e = inactive_half + active_half
    sequence_f = [0] * config.samples_per_symbol

    pattern = list(sequence_d)
    for bit in payload_bits:
        pattern.extend(sequence_d if bit else sequence_e)
    pattern.extend(sequence_f)
    return pattern


def tag_response_payload_bytes(settings: GeneratorSettings) -> bytes:
    return parse_hex_bytes(settings.tag_response_hex)


def tag_response_frame_bits(settings: GeneratorSettings) -> List[int]:
    return bits_with_odd_parity_lsb_first(tag_response_payload_bytes(settings))


def build_output_pattern(
    settings: GeneratorSettings,
    config: ModeConfig,
    payload_bits: Sequence[int],
) -> List[int]:
    if settings.signal_profile == "raw":
        return oversample_bits(payload_bits, config.samples_per_symbol)
    if settings.signal_profile == "iso14443a_tag":
        return generate_iso14443a_tag_pattern(payload_bits, config)
    if settings.signal_profile == "tag_response":
        return generate_tag_response(
            data_bytes=tag_response_payload_bytes(settings),
            data_rate_hz=settings.data_rate_hz,
            gap_us=settings.gap_us,
            frame_delay_fc=settings.frame_delay_fc,
        )
    raise ValueError(f"Unsupported signal profile: {settings.signal_profile}")


def oversample_bits(bits: Sequence[int], samples_per_symbol: int) -> List[int]:
    pattern: List[int] = []
    for bit in bits:
        logic_level = 1 if bit else 0
        pattern.extend([logic_level] * samples_per_symbol)
    return pattern


def enforce_pattern_constraints(pattern: Sequence[int]) -> List[int]:
    if not pattern:
        raise ValueError("Pattern must not be empty.")

    constrained = list(pattern)

    while len(constrained) <= 16:
        constrained.extend(constrained)

    remainder = len(constrained) % 4
    if remainder:
        pad_value = constrained[-1]
        constrained.extend([pad_value] * (4 - remainder))

    return constrained


def configure_digital_output(dig, config: ModeConfig) -> None:
    dig.reset()
    dig.setSampleRateOut(config.sample_rate_hz)
    dig.setDirection(DIO_CHANNEL, libm2k.DIO_OUTPUT)
    dig.enableChannel(DIO_CHANNEL, True)
    dig.setValueRaw(DIO_CHANNEL, 0)


def push_cyclic_pattern(dig, pattern: Sequence[int]) -> None:
    dig.setCyclic(True)
    dig.push(list(pattern))


def configure_constant_analog_output(ctx, settings: GeneratorSettings):
    aout = ctx.getAnalogOut()
    aout.reset()
    aout.enableChannel(ANALOG_OUT_CHANNEL, True)
    aout.setVoltage(ANALOG_OUT_CHANNEL, settings.analog_out_voltage_v)
    return aout


def configure_positive_power_supply(ctx, settings: GeneratorSettings):
    pwr = ctx.getPowerSupply()
    pwr.reset()
    pwr.enableChannel(POWER_SUPPLY_POSITIVE_CHANNEL, True)
    pwr.pushChannel(
        POWER_SUPPLY_POSITIVE_CHANNEL,
        settings.power_supply_positive_voltage_v,
    )
    return pwr


def open_m2k_context():
    ensure_libm2k_available()
    ctx = libm2k.m2kOpen()
    if ctx is None:
        raise RuntimeError("No ADALM2000 device available or connected.")
    return ctx


def mode_choices() -> List[Tuple[str, ModeConfig]]:
    return list(MODE_CONFIGS.items())


def payload_bit_count_for_settings(settings: GeneratorSettings, payload_bits: Sequence[int]) -> int:
    if settings.signal_profile == "tag_response":
        return len(tag_response_frame_bits(settings))
    return len(payload_bits)


def print_mode_summary(
    settings: GeneratorSettings,
    config: ModeConfig,
    bit_count: int,
    sample_count: int,
) -> None:
    print("")
    print("Selected mode configuration")
    print(f"  Mode           : {config.display_name} ({config.name})")
    print(f"  Signal profile : {settings.signal_profile}")
    if settings.signal_profile == "tag_response":
        print("  Payload type   : tag bytes")
    else:
        print(f"  Payload type   : {settings.payload_type}")
    if settings.payload_type == "custom" and settings.signal_profile != "tag_response":
        print(f"  Custom bits    : {normalize_bitstring(settings.custom_bitstring)}")
    if settings.signal_profile != "tag_response":
        print(f"  Symbol rate    : {config.symbol_rate_hz:.3f} bps")
        print(f"  Sample rate    : {config.sample_rate_hz:,} samples/s")
        print(f"  Samples / bit  : {config.samples_per_symbol}")
        print(f"  Bit duration   : {config.bit_duration_us:.3f} us")
    if settings.signal_profile == "iso14443a_tag":
        print(f"  Subcarrier     : {CARRIER_FREQUENCY_HZ / 16:.1f} Hz")
        print("  Modulation     : OOK")
        print("  Encoding       : Manchester")
    if settings.signal_profile == "tag_response":
        timing = resolve_tag_response_timing(settings.data_rate_hz)
        payload_hex = " ".join(f"{byte:02X}" for byte in tag_response_payload_bytes(settings))
        gap_samples = gap_samples_from_us(settings.gap_us, timing.sample_rate_hz)
        frame_delay_samples = frame_delay_samples_from_fc(settings.frame_delay_fc)
        print(f"  Requested rate : {timing.requested_data_rate_hz:,} bps")
        print(f"  Effective rate : {timing.effective_data_rate_hz:,.1f} bps")
        print(f"  Sample rate    : {timing.sample_rate_hz:,} samples/s")
        print(f"  Samples / bit  : {timing.samples_per_bit}")
        print(f"  Half-bit samp. : {timing.samples_per_half_bit}")
        print(f"  Bit duration   : {timing.bit_time_us:.3f} us")
        print(f"  Subcarrier     : {timing.subcarrier_freq_hz:,.1f} Hz (fc/{timing.subcarrier_divisor})")
        print(f"  Frame delay    : {settings.frame_delay_fc} / fc ({frame_delay_samples} samples)")
        print(f"  Tail gap       : {settings.gap_us:.3f} us ({gap_samples} samples)")
        print(f"  Tag bytes      : {payload_hex}")
        print("  Bit order      : LSB first")
        print("  Frame format   : SOF + data bits + odd parity per byte + EOF")
        print("  Modulation     : OOK")
        print("  Encoding       : Manchester")
        print("  DIO0 output    : Manchester burst gated with digital subcarrier")
        print("  DIO0 polarity  : Manchester burst/idle order direct from encoder")
    print(f"  Payload bits   : {bit_count}")
    print(f"  Pattern samples: {sample_count}")
    print(f"  Output channel : DIO{DIO_CHANNEL}")
    print(f"  W1 output      : {settings.analog_out_voltage_v:.3f} V DC")
    print(f"  +V supply      : {settings.power_supply_positive_voltage_v:.3f} V DC")


def prompt_string(message: str, default: str | None = None) -> str:
    while True:
        raw = input(message).strip()
        if raw:
            return raw
        if default is not None:
            return default
        print("Please enter a value.")


def prompt_float(
    message: str,
    default: float | None = None,
    minimum: float | None = None,
) -> float:
    while True:
        raw = input(message).strip()
        if not raw and default is not None:
            return default
        try:
            value = float(raw)
            if minimum is not None and value < minimum:
                print(f"Value must be >= {minimum}.")
                continue
            return value
        except ValueError:
            print("Invalid number. Try again.")


def prompt_int(
    message: str,
    default: int | None = None,
    minimum: int | None = None,
) -> int:
    while True:
        raw = input(message).strip()
        if not raw and default is not None:
            return default
        try:
            value = int(raw)
            if minimum is not None and value < minimum:
                print(f"Value must be >= {minimum}.")
                continue
            return value
        except ValueError:
            print("Invalid integer. Try again.")


def prompt_bitstring(message: str, default: str) -> str:
    while True:
        raw = prompt_string(message, default=default)
        try:
            return normalize_bitstring(raw)
        except ValueError as exc:
            print(exc)


def choose_mode_name(default_mode_name: str) -> str:
    print("\nAvailable protocol modes:")
    for index, (_, config) in enumerate(mode_choices(), start=1):
        print(f"{index}. {config.name} - {config.display_name}")
    print("Enter a menu number or type the full mode name.")

    choices = [mode_name for mode_name, _ in mode_choices()]
    while True:
        default_config = MODE_CONFIGS[default_mode_name]
        raw = prompt_string(
            f"Protocol mode [{default_config.name} - {default_config.display_name}]: ",
            default=default_mode_name,
        )
        if raw in MODE_CONFIGS:
            return raw
        if raw.isdigit():
            index = int(raw) - 1
            if 0 <= index < len(choices):
                return choices[index]
        print("Invalid mode. Try again.")


def choose_payload_type(default_payload_type: str) -> str:
    print("\nAvailable payload types:")
    for index, payload_type in enumerate(PAYLOAD_TYPES, start=1):
        print(f"{index}. {payload_type}")
    print("Enter a menu number or type the payload name.")

    while True:
        raw = prompt_string(f"Payload type [{default_payload_type}]: ", default=default_payload_type)
        if raw in PAYLOAD_TYPES:
            return raw
        if raw.isdigit():
            index = int(raw) - 1
            if 0 <= index < len(PAYLOAD_TYPES):
                return PAYLOAD_TYPES[index]
        print("Invalid payload type. Try again.")


def choose_signal_profile(default_signal_profile: str) -> str:
    print("\nAvailable signal profiles:")
    for index, signal_profile in enumerate(SIGNAL_PROFILES, start=1):
        print(f"{index}. {signal_profile}")
    print("Enter a menu number or type the profile name.")

    while True:
        raw = prompt_string(
            f"Signal profile [{default_signal_profile}]: ",
            default=default_signal_profile,
        )
        if raw in SIGNAL_PROFILES:
            return raw
        if raw.isdigit():
            index = int(raw) - 1
            if 0 <= index < len(SIGNAL_PROFILES):
                return SIGNAL_PROFILES[index]
        print("Invalid signal profile. Try again.")


def settings_from_args(args: argparse.Namespace) -> GeneratorSettings:
    settings = GeneratorSettings()

    if args.mode is not None:
        settings.mode_name = args.mode
    if args.profile is not None:
        settings.signal_profile = args.profile
    if args.payload is not None:
        settings.payload_type = args.payload
    if args.bits is not None:
        settings.bit_count = args.bits
    if args.seed is not None:
        settings.seed = args.seed
    if args.bitstring is not None:
        settings.custom_bitstring = normalize_bitstring(args.bitstring)
    if args.w1_voltage is not None:
        settings.analog_out_voltage_v = args.w1_voltage
    if args.vplus is not None:
        settings.power_supply_positive_voltage_v = args.vplus
    if args.tag_bytes is not None:
        settings.tag_response_hex = normalize_hex_bytes(args.tag_bytes)
    if args.data_rate is not None:
        settings.data_rate_hz = args.data_rate
    if args.gap_us is not None:
        settings.gap_us = args.gap_us
    if args.frame_delay_fc is not None:
        settings.frame_delay_fc = args.frame_delay_fc

    if settings.payload_type == "test":
        settings.bit_count = len(test_frame_bits(settings.mode_name))
    elif settings.payload_type == "custom":
        settings.custom_bitstring = normalize_bitstring(settings.custom_bitstring)
        settings.bit_count = len(settings.custom_bitstring)

    validate_settings(settings)

    return settings


def parse_args(argv: Sequence[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Generate a digital baseband bitstream on ADALM2000 DIO0."
    )
    parser.add_argument(
        "--menu",
        action="store_true",
        help="Start the interactive menu even when command-line arguments are available.",
    )
    parser.add_argument(
        "--mode",
        choices=tuple(MODE_CONFIGS.keys()),
        help="Protocol mode to use.",
    )
    parser.add_argument(
        "--profile",
        choices=SIGNAL_PROFILES,
        help="Signal profile to use.",
    )
    parser.add_argument(
        "--payload",
        choices=PAYLOAD_TYPES,
        help="Payload generator type.",
    )
    parser.add_argument(
        "--bits",
        type=int,
        help="Payload length in bits for alternating or random patterns.",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=DEFAULT_RANDOM_SEED,
        help="Random seed for reproducible random payloads.",
    )
    parser.add_argument(
        "--bitstring",
        type=str,
        help="Custom payload bitstring. Spaces and separators are allowed.",
    )
    parser.add_argument(
        "--w1-voltage",
        type=float,
        help="DC voltage for W1 / CH1 analog output.",
    )
    parser.add_argument(
        "--vplus",
        type=float,
        help="DC voltage for the positive power supply output.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Validate configuration and payload generation without opening ADALM2000.",
    )
    parser.add_argument(
        "--tag-bytes",
        type=str,
        help="Hex bytes for tag_response profile, for example '04 00' for ATQA.",
    )
    parser.add_argument(
        "--data-rate",
        type=int,
        choices=tuple(TAG_RESPONSE_SUBCARRIER_DIVISORS.keys()),
        help="Tag-response data rate in bits per second.",
    )
    parser.add_argument(
        "--gap-us",
        type=float,
        help="Gap time appended after each tag-response frame, in microseconds.",
    )
    parser.add_argument(
        "--frame-delay-fc",
        type=int,
        help="Frame delay time before SOF, expressed in carrier cycles (for example 1172 or 1236 at 106 kbps).",
    )
    return parser.parse_args(argv)


def validate_settings(settings: GeneratorSettings) -> None:
    if settings.signal_profile == "iso14443a_tag" and settings.mode_name != MODE_ISO14443A:
        raise ValueError("iso14443a_tag profile can only be used with MODE_ISO14443A.")
    if settings.signal_profile == "tag_response" and settings.mode_name != MODE_ISO14443A:
        raise ValueError("tag_response profile can only be used with MODE_ISO14443A.")
    if settings.signal_profile == "tag_response":
        parse_hex_bytes(settings.tag_response_hex)
        resolve_tag_response_timing(settings.data_rate_hz)
        gap_samples_from_us(settings.gap_us, CARRIER_FREQUENCY_HZ)
        frame_delay_samples_from_fc(settings.frame_delay_fc)


def execute_generator(settings: GeneratorSettings, dry_run: bool = False) -> int:
    ctx = None
    dig = None
    aout = None
    pwr = None
    try:
        validate_settings(settings)
        config = MODE_CONFIGS[settings.mode_name]
        payload_bits = build_payload_bits(
            payload_type=settings.payload_type,
            mode_name=config.name,
            bit_count=settings.bit_count,
            seed=settings.seed,
            custom_bitstring_value=settings.custom_bitstring,
        )

        raw_pattern = build_output_pattern(settings, config, payload_bits)
        constrained_pattern = enforce_pattern_constraints(raw_pattern)
        payload_bit_count = payload_bit_count_for_settings(settings, payload_bits)

        print_mode_summary(settings, config, payload_bit_count, len(constrained_pattern))

        if dry_run:
            print("")
            print("Dry run completed successfully.")
            if CONFIGURED_DLL_PATHS:
                print("Resolved DLL search paths:")
                for dll_path in CONFIGURED_DLL_PATHS:
                    print(f"  - {dll_path}")
            return 0

        ctx = open_m2k_context()
        print("")
        print(f"Connected to {ctx.getUri()}")
        print(f"Firmware version: {ctx.getFirmwareVersion()}")

        ctx.calibrateDAC()

        aout = configure_constant_analog_output(ctx, settings)
        pwr = configure_positive_power_supply(ctx, settings)
        dig = ctx.getDigital()
        configure_digital_output(dig, config)
        push_cyclic_pattern(dig, constrained_pattern)

        print("")
        print("Digital baseband generator is running.")
        print("DIO0 outputs the selected serial bitstream continuously.")
        print(f"W1 outputs {settings.analog_out_voltage_v:.3f} V DC.")
        print(f"+V supply outputs {settings.power_supply_positive_voltage_v:.3f} V DC.")
        print("Press Ctrl+C to stop.")

        while True:
            time.sleep(0.5)

    except KeyboardInterrupt:
        print("")
        print("Stopping digital output...")
        return 0
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    finally:
        if dig is not None:
            try:
                dig.stopBufferOut()
            except Exception:
                pass
        if aout is not None:
            try:
                aout.setVoltage(ANALOG_OUT_CHANNEL, 0.0)
            except Exception:
                pass
            try:
                aout.enableChannel(ANALOG_OUT_CHANNEL, False)
            except Exception:
                pass
        if pwr is not None:
            try:
                pwr.enableChannel(POWER_SUPPLY_POSITIVE_CHANNEL, False)
            except Exception:
                pass
        if ctx is not None:
            libm2k.contextClose(ctx)


def print_menu() -> None:
    print("\n==== M2K DIGITAL BASEBAND MENU ====")
    print("1. Show Current Configuration")
    print("2. Change Protocol Mode")
    print("3. Change Signal Profile")
    print("4. Change Payload Type")
    print("5. Change Payload Length / Bitstring")
    print("6. Change Random Seed")
    print("7. Set W1 DC Voltage")
    print("8. Set +V Supply Voltage")
    print("9. Dry Run Current Configuration")
    print("10. Start Generator")
    print("0. Exit")


def show_current_configuration(settings: GeneratorSettings) -> None:
    config = MODE_CONFIGS[settings.mode_name]
    payload_bits = build_payload_bits(
        payload_type=settings.payload_type,
        mode_name=config.name,
        bit_count=settings.bit_count,
        seed=settings.seed,
        custom_bitstring_value=settings.custom_bitstring,
    )
    pattern = enforce_pattern_constraints(build_output_pattern(settings, config, payload_bits))
    print_mode_summary(
        settings,
        config,
        payload_bit_count_for_settings(settings, payload_bits),
        len(pattern),
    )


def update_payload_length(settings: GeneratorSettings) -> None:
    if settings.payload_type == "test":
        settings.bit_count = len(test_frame_bits(settings.mode_name))
        print("Payload length is controlled automatically for test payloads.")
        return

    if settings.payload_type == "custom":
        settings.custom_bitstring = prompt_bitstring(
            f"Custom bitstring [{normalize_bitstring(settings.custom_bitstring)}]: ",
            default=normalize_bitstring(settings.custom_bitstring),
        )
        settings.bit_count = len(settings.custom_bitstring)
        return

    settings.bit_count = prompt_int(
        f"Payload length in bits [{settings.bit_count}]: ",
        default=settings.bit_count,
        minimum=1,
    )


def run_menu(settings: GeneratorSettings) -> int:
    while True:
        print_menu()
        choice = input("Select option: ").strip()

        if choice == "0":
            print("Exiting M2K digital baseband CLI.")
            return 0
        if choice == "1":
            show_current_configuration(settings)
            continue
        if choice == "2":
            settings.mode_name = choose_mode_name(settings.mode_name)
            if settings.payload_type == "test":
                settings.bit_count = len(test_frame_bits(settings.mode_name))
            continue
        if choice == "3":
            settings.signal_profile = choose_signal_profile(settings.signal_profile)
            continue
        if choice == "4":
            settings.payload_type = choose_payload_type(settings.payload_type)
            if settings.payload_type == "test":
                settings.bit_count = len(test_frame_bits(settings.mode_name))
            elif settings.payload_type == "custom":
                settings.custom_bitstring = prompt_bitstring(
                    "Custom bitstring [1010]: ",
                    default=normalize_bitstring(settings.custom_bitstring),
                )
                settings.bit_count = len(settings.custom_bitstring)
            continue
        if choice == "5":
            update_payload_length(settings)
            continue
        if choice == "6":
            settings.seed = prompt_int(
                f"Random seed [{settings.seed}]: ",
                default=settings.seed,
                minimum=0,
            )
            continue
        if choice == "7":
            settings.analog_out_voltage_v = prompt_float(
                f"W1 DC voltage [{settings.analog_out_voltage_v}]: ",
                default=settings.analog_out_voltage_v,
            )
            continue
        if choice == "8":
            settings.power_supply_positive_voltage_v = prompt_float(
                f"+V supply voltage [{settings.power_supply_positive_voltage_v}]: ",
                default=settings.power_supply_positive_voltage_v,
                minimum=0.0,
            )
            continue
        if choice == "9":
            execute_generator(settings, dry_run=True)
            continue
        if choice == "10":
            execute_generator(settings, dry_run=False)
            continue

        print("Invalid selection. Please choose a menu number.")


def run() -> int:
    argv = sys.argv[1:]
    args = parse_args(argv)

    if args.menu or not argv:
        print("M2K Digital Baseband Controller")
        print("Interactive menu mode.")
        settings = GeneratorSettings()
        return run_menu(settings)

    settings = settings_from_args(args)
    return execute_generator(settings, dry_run=args.dry_run)


if __name__ == "__main__":
    raise SystemExit(run())
