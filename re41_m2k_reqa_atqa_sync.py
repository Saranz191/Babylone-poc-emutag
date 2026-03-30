#!/usr/bin/env python3
"""Single-file RE41 + ADALM2000 REQA/ATQA synchronization CLI."""

from __future__ import annotations

import argparse
import os
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Iterable, List, Sequence

try:
    import serial
except ImportError:
    print("pyserial is required. Install it with: py -3.11 -m pip install pyserial")
    raise SystemExit(1)


CARRIER_FREQUENCY_HZ = 13_560_000
DIO_OUTPUT_CHANNEL = 0
DEFAULT_PORT = "COM3"
DEFAULT_SERIAL_TIMEOUT_S = 1.0
DEFAULT_COMMAND_DELAY_S = 0.05
DEFAULT_LOOP_DELAY_S = 0.5
DEFAULT_PORT_OPEN_DELAY_S = 0.3
DEFAULT_SETUP_SETTLE_DELAY_S = 0.5
DEFAULT_TRIGGER_ARM_SETTLE_S = 0.002
DEFAULT_W1_VOLTAGE_V = 1.5
DEFAULT_VPLUS_VOLTAGE_V = 3.3
DEFAULT_TAG_RESPONSE_HEX = "04 00"
DEFAULT_FRAME_DELAY_FC = 1172
DEFAULT_TRIGGER_TIMEOUT_S = 5.0
DEFAULT_TRIGGER_INPUT_SAMPLE_RATE_HZ = CARRIER_FREQUENCY_HZ
DEFAULT_TRIGGER_CHUNK_SAMPLES = 256
MODE_READER = "reader"
MODE_TAG = "tag"
MODE_COMBINED = "combined"
TAG_OUTPUT_ONESHOT = "oneshot"
TAG_OUTPUT_CYCLIC = "cyclic"
LIBM2K_VERSION = "0.9.0"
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
    data_rate_hz: int = 106_000
    frame_delay_fc: int = DEFAULT_FRAME_DELAY_FC
    gap_us: float = 0.0
    trigger_timeout_s: float = DEFAULT_TRIGGER_TIMEOUT_S
    trigger_input_sample_rate_hz: int = DEFAULT_TRIGGER_INPUT_SAMPLE_RATE_HZ
    trigger_chunk_samples: int = DEFAULT_TRIGGER_CHUNK_SAMPLES
    trigger_arm_settle_s: float = DEFAULT_TRIGGER_ARM_SETTLE_S
    w1_voltage_v: float = DEFAULT_W1_VOLTAGE_V
    vplus_voltage_v: float = DEFAULT_VPLUS_VOLTAGE_V
    tag_output_mode: str = TAG_OUTPUT_CYCLIC
    dry_run: bool = False


TAG_RESPONSE_SUBCARRIER_DIVISORS = {
    106_000: 16,
    212_000: 64,
    424_000: 32,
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


def validate_positive_float(value: float, label: str) -> None:
    if value <= 0:
        raise ValueError(f"{label} must be > 0.")


def validate_positive_int(value: int, label: str) -> None:
    if value <= 0:
        raise ValueError(f"{label} must be > 0.")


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
        gate_levels.extend((1, 0) if bit else (0, 1))
    return gate_levels


def build_tag_response_gate_levels(data_bytes: Iterable[int]) -> List[int]:
    sof_gate_levels = [1, 0]
    payload_gate_levels = manchester_gate_levels(bits_with_odd_parity_lsb_first(data_bytes))
    eof_gate_levels = [0, 0]
    return sof_gate_levels + payload_gate_levels + eof_gate_levels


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


def generate_square_subcarrier(sample_count: int, samples_per_cycle: int) -> List[int]:
    if sample_count <= 0:
        return []
    if samples_per_cycle < 2 or (samples_per_cycle % 2):
        raise ValueError("Subcarrier cycle must have an even number of samples and be >= 2.")
    half_cycle = samples_per_cycle // 2
    return [1 if (index % samples_per_cycle) < half_cycle else 0 for index in range(sample_count)]


def generate_tag_response(data_bytes: Iterable[int], data_rate_hz: int, frame_delay_fc: int, gap_us: float) -> List[int]:
    timing = resolve_tag_response_timing(data_rate_hz)
    gate_levels = build_tag_response_gate_levels(data_bytes)
    gate_pattern = ([0] * frame_delay_fc) + ([level for gate in gate_levels for level in [gate] * timing.samples_per_half_bit])
    subcarrier_pattern = generate_square_subcarrier(len(gate_pattern), timing.samples_per_subcarrier_cycle)
    waveform = [1 if gate and subcarrier else 0 for gate, subcarrier in zip(gate_pattern, subcarrier_pattern)]
    waveform.extend([0] * gap_samples_from_us(gap_us, timing.sample_rate_hz))
    return waveform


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


def dio_channel_mask(channel: int) -> int:
    return 1 << channel


def remaining_fdt_after_t1_capture_s(
    frame_delay_fc: int,
    input_sample_rate_hz: float,
    captured_sample_count: int,
) -> float:
    validate_positive_float(input_sample_rate_hz, "input_sample_rate_hz")
    if captured_sample_count <= 0:
        raise ValueError("captured_sample_count must be > 0.")
    # With digital delay set to zero, the trigger edge becomes the first captured sample.
    samples_after_edge = max(captured_sample_count - 1, 0)
    fdt_s = frame_delay_fc / CARRIER_FREQUENCY_HZ
    time_after_edge_s = samples_after_edge / input_sample_rate_hz
    return max(0.0, fdt_s - time_after_edge_s)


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


def open_m2k_context():
    ensure_libm2k_available()
    ctx = libm2k.m2kOpen()
    if ctx is None:
        raise RuntimeError("No ADALM2000 device available or connected.")
    return ctx


def configure_constant_analog_output(ctx, settings: SyncSettings):
    aout = ctx.getAnalogOut()
    aout.reset()
    aout.enableChannel(0, True)
    aout.setVoltage(0, settings.w1_voltage_v)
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
    aout = configure_constant_analog_output(ctx, settings)
    pwr = configure_positive_power_supply(ctx, settings)
    return ctx, aout, pwr


def shutdown_m2k_power_and_bias(ctx, aout, pwr) -> None:
    if aout is not None:
        try:
            aout.setVoltage(0, 0.0)
        except Exception:
            pass
        try:
            aout.enableChannel(0, False)
        except Exception:
            pass
    if pwr is not None:
        try:
            pwr.enableChannel(0, False)
        except Exception:
            pass
    if ctx is not None:
        libm2k.contextClose(ctx)


def configure_digital_trigger_io(dig, settings: SyncSettings) -> None:
    dig.reset()
    dig.setSampleRateOut(CARRIER_FREQUENCY_HZ)
    dig.setSampleRateIn(settings.trigger_input_sample_rate_hz)
    try:
        dig.enableAllOut(False)
    except Exception:
        pass
    dig.setDirection(DIO_OUTPUT_CHANNEL, libm2k.DIO_OUTPUT)
    dig.enableChannel(DIO_OUTPUT_CHANNEL, True)
    dig.setValueRaw(DIO_OUTPUT_CHANNEL, 0)
    try:
        dig.setOutputMode(DIO_OUTPUT_CHANNEL, libm2k.DIO_PUSHPULL)
    except Exception:
        pass
    try:
        dig.setKernelBuffersCountIn(1)
    except Exception:
        pass
    try:
        dig.setKernelBuffersCountOut(1)
    except Exception:
        pass


def arm_trigger_capture(dig, settings: SyncSettings) -> None:
    dig.startAcquisition(settings.trigger_chunk_samples)


def configure_t1_falling_edge_trigger(dig) -> None:
    trigger = dig.getTrigger()
    trigger.setDigitalMode(libm2k.DIO_OR)
    trigger.setDigitalSource(libm2k.SRC_TRIGGER_IN)
    trigger.setDigitalExternalCondition(libm2k.FALLING_EDGE_DIGITAL)
    trigger.setDigitalDelay(0)
    trigger.setDigitalStreamingFlag(False)


def start_get_samples_worker(dig, sample_count: int) -> tuple[threading.Thread, dict[str, object]]:
    result: dict[str, object] = {"samples": None, "error": None}

    def worker() -> None:
        try:
            result["samples"] = [int(sample) for sample in dig.getSamples(sample_count)]
        except Exception as exc:  # pragma: no cover - hardware dependent
            result["error"] = exc

    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    return thread, result


def complete_get_samples_with_timeout(
    dig,
    worker_thread: threading.Thread,
    result: dict[str, object],
    timeout_s: float,
    abort_message: Callable[[], str | None] | None = None,
) -> List[int]:
    deadline = time.perf_counter() + timeout_s
    while worker_thread.is_alive():
        if abort_message is not None:
            message = abort_message()
            if message:
                try:
                    dig.cancelAcquisition()
                except Exception:
                    pass
                worker_thread.join(0.2)
                raise RuntimeError(message)
        remaining = deadline - time.perf_counter()
        if remaining <= 0:
            try:
                dig.cancelAcquisition()
            except Exception:
                pass
            worker_thread.join(0.2)
            raise TimeoutError(f"No falling edge detected on T1 within {timeout_s:.3f} s.")
        worker_thread.join(min(0.05, remaining))

    if result["error"] is not None:
        raise RuntimeError(f"Digital acquisition failed: {result['error']}")

    samples = result["samples"]
    return list(samples) if samples is not None else []


def push_pattern_once(dig, pattern: Sequence[int]) -> None:
    dig.setCyclic(False)
    dig.push(list(pattern))


def push_pattern_cyclic(dig, pattern: Sequence[int]) -> None:
    dig.setCyclic(True)
    dig.push(list(pattern))


def validate_settings(settings: SyncSettings) -> None:
    if settings.mode not in (MODE_READER, MODE_TAG, MODE_COMBINED):
        raise ValueError(f"Unsupported mode {settings.mode}.")
    if settings.tag_output_mode not in (TAG_OUTPUT_ONESHOT, TAG_OUTPUT_CYCLIC):
        raise ValueError(f"Unsupported tag_output_mode {settings.tag_output_mode}.")

    if settings.mode in (MODE_READER, MODE_COMBINED):
        validate_reader_command_text(settings.reader_command)
        validate_positive_float(settings.serial_timeout_s, "serial_timeout_s")
        validate_positive_float(settings.reader_command_delay_s, "reader_command_delay_s")
        validate_positive_float(settings.loop_delay_s, "loop_delay_s")

    if settings.mode in (MODE_TAG, MODE_COMBINED):
        parse_hex_bytes(settings.tag_bytes_hex)
        resolve_tag_response_timing(settings.data_rate_hz)

    if settings.mode == MODE_COMBINED:
        validate_positive_float(settings.trigger_timeout_s, "trigger_timeout_s")
        validate_positive_int(settings.trigger_input_sample_rate_hz, "trigger_input_sample_rate_hz")
        validate_positive_int(settings.trigger_chunk_samples, "trigger_chunk_samples")
        if settings.trigger_arm_settle_s < 0:
            raise ValueError("trigger_arm_settle_s must be >= 0.")
        trigger_capture_time_s = max(settings.trigger_chunk_samples - 1, 0) / settings.trigger_input_sample_rate_hz
        frame_delay_s = settings.frame_delay_fc / CARRIER_FREQUENCY_HZ
        if trigger_capture_time_s >= frame_delay_s:
            raise ValueError(
                "trigger_chunk_samples at the selected trigger_input_rate consumes the full FDT window. "
                "Reduce --trigger-chunk-samples or increase --trigger-input-rate."
            )

    if settings.frame_delay_fc < 0:
        raise ValueError("frame_delay_fc must be >= 0.")
    if settings.gap_us < 0:
        raise ValueError("gap_us must be >= 0.")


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
    parser.add_argument("--tag-bytes", default=DEFAULT_TAG_RESPONSE_HEX)
    parser.add_argument("--data-rate", type=int, default=106_000, choices=tuple(TAG_RESPONSE_SUBCARRIER_DIVISORS.keys()))
    parser.add_argument("--frame-delay-fc", type=int, default=DEFAULT_FRAME_DELAY_FC)
    parser.add_argument("--gap-us", type=float, default=0.0)
    parser.add_argument(
        "--tag-output-mode",
        default=TAG_OUTPUT_CYCLIC,
        choices=(TAG_OUTPUT_ONESHOT, TAG_OUTPUT_CYCLIC),
        help="Tag standalone output mode. Ignored in combined mode.",
    )
    parser.add_argument("--trigger-timeout-s", type=float, default=DEFAULT_TRIGGER_TIMEOUT_S)
    parser.add_argument("--trigger-input-rate", type=int, default=DEFAULT_TRIGGER_INPUT_SAMPLE_RATE_HZ)
    parser.add_argument("--trigger-chunk-samples", type=int, default=DEFAULT_TRIGGER_CHUNK_SAMPLES)
    parser.add_argument(
        "--trigger-arm-settle-s",
        type=float,
        default=DEFAULT_TRIGGER_ARM_SETTLE_S,
        help="Wait time after arming the T1 trigger before sending the reader command.",
    )
    parser.add_argument("--w1-voltage", type=float, default=DEFAULT_W1_VOLTAGE_V)
    parser.add_argument("--vplus", type=float, default=DEFAULT_VPLUS_VOLTAGE_V)
    parser.add_argument("--dry-run", action="store_true", help="Validate configuration and print the planned flow.")
    return parser.parse_args(argv)


def settings_from_args(args: argparse.Namespace) -> SyncSettings:
    settings = SyncSettings(
        mode=args.mode,
        port=args.port,
        reader_setup_command=args.reader_setup_command,
        reader_command=args.reader_command,
        serial_timeout_s=args.serial_timeout_s,
        reader_command_delay_s=args.reader_command_delay_s,
        loop=args.loop,
        loop_delay_s=args.loop_delay_s,
        tag_bytes_hex=normalize_hex_bytes(args.tag_bytes),
        data_rate_hz=args.data_rate,
        frame_delay_fc=args.frame_delay_fc,
        gap_us=args.gap_us,
        tag_output_mode=args.tag_output_mode,
        trigger_timeout_s=args.trigger_timeout_s,
        trigger_input_sample_rate_hz=args.trigger_input_rate,
        trigger_chunk_samples=args.trigger_chunk_samples,
        trigger_arm_settle_s=args.trigger_arm_settle_s,
        w1_voltage_v=args.w1_voltage,
        vplus_voltage_v=args.vplus,
        dry_run=args.dry_run,
    )
    validate_settings(settings)
    return settings


def print_summary(settings: SyncSettings, pattern: Sequence[int], timing: TagResponseTiming) -> None:
    print("")
    print("RE41 + ADALM2000 Control Configuration")
    print(f"  Mode            : {settings.mode}")
    print(f"  M2K V+          : {settings.vplus_voltage_v:.3f} V")
    print(f"  M2K W1          : {settings.w1_voltage_v:.3f} V")
    if settings.mode in (MODE_READER, MODE_COMBINED):
        print(f"  RE41 port       : {settings.port}")
        print(f"  Setup command   : {settings.reader_setup_command}")
        print(f"  Reader command  : {settings.reader_command}")
    if settings.mode in (MODE_TAG, MODE_COMBINED):
        print(f"  Tag bytes       : {settings.tag_bytes_hex}")
        print(f"  Data rate       : {settings.data_rate_hz:,} bps")
        print(f"  Effective rate  : {timing.effective_data_rate_hz:,.1f} bps")
        print(f"  Subcarrier      : {timing.subcarrier_freq_hz:,.1f} Hz (fc/{timing.subcarrier_divisor})")
        print(f"  Frame delay     : {settings.frame_delay_fc} / fc")
        print(f"  Tail gap        : {settings.gap_us:.3f} us")
        print(f"  Pattern samples : {len(pattern)}")
        print(f"  DIO output      : DIO{DIO_OUTPUT_CHANNEL} -> CTL_LOADMOD")
    if settings.mode == MODE_TAG:
        print(f"  Tag output mode : {settings.tag_output_mode}")
    if settings.mode == MODE_COMBINED:
        print("  Trigger input   : T1 falling edge")
        print(f"  Trigger rate    : {settings.trigger_input_sample_rate_hz:,} samples/s")
        print(f"  Trigger capture : {settings.trigger_chunk_samples} post-trigger samples")
        print(f"  Arm settle      : {settings.trigger_arm_settle_s:.6f} s")
        print("  Timing model    : T1 falling edge -> capture window -> wait remaining FDT -> emit SOF/ATQA/EOF")


def build_tag_pattern(settings: SyncSettings, include_frame_delay: bool) -> tuple[TagResponseTiming, List[int]]:
    timing = resolve_tag_response_timing(settings.data_rate_hz)
    tag_bytes = parse_hex_bytes(settings.tag_bytes_hex)
    pattern = enforce_pattern_constraints(
        generate_tag_response(
            data_bytes=tag_bytes,
            data_rate_hz=settings.data_rate_hz,
            frame_delay_fc=settings.frame_delay_fc if include_frame_delay else 0,
            gap_us=settings.gap_us,
        )
    )
    return timing, pattern


def run_reader_only(settings: SyncSettings) -> int:
    print("")
    print("Reader standalone mode")
    print(f"  RE41 port      : {settings.port}")
    print(f"  Setup command  : {settings.reader_setup_command}")
    print(f"  Reader command : {settings.reader_command}")
    print(f"  M2K V+         : {settings.vplus_voltage_v:.3f} V")
    print(f"  M2K W1         : {settings.w1_voltage_v:.3f} V")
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
    timing, pattern = build_tag_pattern(settings, include_frame_delay=True)
    print_summary(settings, pattern, timing)

    if settings.dry_run:
        print("")
        print("Dry run completed successfully.")
        return 0

    ctx = None
    dig = None
    aout = None
    pwr = None
    try:
        ctx, aout, pwr = initialize_m2k_power_and_bias(settings)
        dig = ctx.getDigital()
        dig.reset()
        dig.setSampleRateOut(CARRIER_FREQUENCY_HZ)
        dig.setDirection(DIO_OUTPUT_CHANNEL, libm2k.DIO_OUTPUT)
        dig.enableChannel(DIO_OUTPUT_CHANNEL, True)
        dig.setValueRaw(DIO_OUTPUT_CHANNEL, 0)
        try:
            dig.setKernelBuffersCountOut(1)
        except Exception:
            pass

        if settings.tag_output_mode == TAG_OUTPUT_CYCLIC:
            push_pattern_cyclic(dig, pattern)
            print("")
            print("Tag standalone cyclic output started. Press Ctrl+C to stop.")
            while True:
                time.sleep(0.5)
        else:
            push_pattern_once(dig, pattern)
            time.sleep(len(pattern) / timing.sample_rate_hz)
            dig.setValueRaw(DIO_OUTPUT_CHANNEL, 0)
            print("")
            print("Tag standalone one-shot output completed.")
            return 0
    except KeyboardInterrupt:
        print("")
        print("Stopped by user.")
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
        shutdown_m2k_power_and_bias(ctx, aout, pwr)


def run_sync_once(settings: SyncSettings) -> int:
    timing, pattern = build_tag_pattern(settings, include_frame_delay=False)
    print_summary(settings, pattern, timing)

    if settings.dry_run:
        print("")
        print("Dry run completed successfully.")
        return 0

    client = RE41SerialClient(settings.port, settings.serial_timeout_s)
    ctx = None
    dig = None
    aout = None
    pwr = None
    reader_output = {"setup": "", "command": ""}
    reader_state = {"done": False, "error": None}

    try:
        client.open()
        reader_output["setup"] = client.send_cmd(settings.reader_setup_command, DEFAULT_SETUP_SETTLE_DELAY_S)
        if reader_response_indicates_error(reader_output["setup"]):
            raise RuntimeError(
                "RE41 rejected reader_setup_command.\n"
                f"Raw RE41 response:\n{reader_output['setup']}"
            )

        ctx, aout, pwr = initialize_m2k_power_and_bias(settings)
        dig = ctx.getDigital()
        configure_digital_trigger_io(dig, settings)
        configure_t1_falling_edge_trigger(dig)
        arm_trigger_capture(dig, settings)
        worker_thread, capture_result = start_get_samples_worker(dig, settings.trigger_chunk_samples)
        if settings.trigger_arm_settle_s > 0:
            time.sleep(settings.trigger_arm_settle_s)

        def send_reader_command() -> None:
            try:
                reader_output["command"] = client.send_cmd(settings.reader_command, settings.reader_command_delay_s)
                if reader_response_indicates_error(reader_output["command"]):
                    reader_state["error"] = (
                        "RE41 rejected reader_command. Replace --reader-command with the real REQA syntax.\n"
                        f"Raw RE41 response:\n{reader_output['command']}"
                    )
            except Exception as exc:
                reader_state["error"] = f"Failed while sending reader_command: {exc}"
            finally:
                reader_state["done"] = True

        def abort_message() -> str | None:
            return reader_state["error"]

        sender = threading.Thread(target=send_reader_command, daemon=True)
        sender.start()
        captured_samples = complete_get_samples_with_timeout(
            dig,
            worker_thread,
            capture_result,
            settings.trigger_timeout_s,
            abort_message=abort_message,
        )
        remaining_fdt_s = remaining_fdt_after_t1_capture_s(
            frame_delay_fc=settings.frame_delay_fc,
            input_sample_rate_hz=settings.trigger_input_sample_rate_hz,
            captured_sample_count=len(captured_samples),
        )
        if reader_state["error"]:
            raise RuntimeError(reader_state["error"])
        if remaining_fdt_s > 0:
            time.sleep(remaining_fdt_s)
        if reader_state["error"]:
            raise RuntimeError(reader_state["error"])
        push_pattern_once(dig, pattern)
        time.sleep(len(pattern) / timing.sample_rate_hz)
        dig.setValueRaw(DIO_OUTPUT_CHANNEL, 0)
        sender.join(timeout=settings.serial_timeout_s + settings.reader_command_delay_s + 0.5)
        if reader_state["error"]:
            raise RuntimeError(reader_state["error"])

        print("")
        print("Reader command sent and one synchronized tag response emitted.")
        if reader_output["command"]:
            print("RE41 response:")
            print(reader_output["command"])
        return 0
    except KeyboardInterrupt:
        print("")
        print("Stopped by user.")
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
            try:
                dig.stopAcquisition()
            except Exception:
                pass
        shutdown_m2k_power_and_bias(ctx, aout, pwr)
        client.close()


def main(argv: Sequence[str]) -> int:
    try:
        args = parse_args(argv)
        settings = settings_from_args(args)
    except ValueError as exc:
        print(f"Error: {exc}")
        return 1
    if settings.mode == MODE_READER:
        return run_reader_only(settings)
    if settings.mode == MODE_TAG:
        return run_tag_only(settings)
    return run_sync_once(settings)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
