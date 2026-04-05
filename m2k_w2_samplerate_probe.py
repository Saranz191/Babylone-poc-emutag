#!/usr/bin/env python3
"""Standalone ADALM2000 W2 AnalogOut sample-rate probe.

This script is intentionally focused on one thing:
- set an AnalogOut sample rate on W2
- read back the actual rate reported by libm2k
- print timing implications for ISO14443A-style waveforms
"""

from __future__ import annotations

import argparse
import os
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, List, Sequence

CARRIER_FREQUENCY_HZ = 13_560_000
TAG_ANALOG_OUTPUT_CHANNEL = 1  # W2
DEFAULT_REQUESTED_SAMPLE_RATE_HZ = CARRIER_FREQUENCY_HZ
DEFAULT_SWEEP_RATES_HZ = (
    1_000_000,
    2_000_000,
    5_000_000,
    7_500_000,
    10_000_000,
    13_560_000,
)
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


@dataclass(frozen=True)
class ProbeResult:
    requested_rate_hz: int
    actual_rate_hz: float

    @property
    def delta_hz(self) -> float:
        return self.actual_rate_hz - self.requested_rate_hz

    @property
    def delta_percent(self) -> float:
        if self.requested_rate_hz == 0:
            return 0.0
        return (self.delta_hz / self.requested_rate_hz) * 100.0

    @property
    def sample_period_us(self) -> float:
        return (1.0 / self.actual_rate_hz) * 1e6

    @property
    def iso14443a_106k_bit_time_us(self) -> float:
        return (128.0 / self.actual_rate_hz) * 1e6

    @property
    def iso14443a_half_bit_time_us(self) -> float:
        return (64.0 / self.actual_rate_hz) * 1e6

    @property
    def iso14443a_fc16_cycle_us(self) -> float:
        return (16.0 / self.actual_rate_hz) * 1e6

    @property
    def samples_per_fc16_cycle(self) -> float:
        return self.actual_rate_hz / (CARRIER_FREQUENCY_HZ / 16.0)


def ensure_libm2k_available() -> None:
    if libm2k is not None:
        return

    details = [
        "libm2k is not available or its native DLL dependencies are missing.",
        f"Current Python: {sys.version.split()[0]} ({sys.executable})",
        "Recommended Python: 3.11",
        "Try running with: py -3.11 m2k_w2_samplerate_probe.py",
    ]
    if CONFIGURED_DLL_PATHS:
        details.append("Configured DLL search paths:")
        details.extend(f"  - {dll_path}" for dll_path in CONFIGURED_DLL_PATHS)
    if LIBM2K_IMPORT_ERROR is not None:
        details.append(f"Original import error: {LIBM2K_IMPORT_ERROR}")
    raise RuntimeError("\n".join(details))


def open_m2k_context():
    ensure_libm2k_available()
    ctx = libm2k.m2kOpen()
    if ctx is None:
        raise RuntimeError("No ADALM2000 device available or connected.")
    return ctx


def validate_positive_int(value: int, label: str) -> None:
    if value <= 0:
        raise ValueError(f"{label} must be > 0.")


def parse_rate_list(raw_text: str) -> List[int]:
    cleaned = raw_text.replace(";", ",").replace(" ", ",")
    tokens = [token for token in cleaned.split(",") if token]
    if not tokens:
        raise ValueError("Rate list must not be empty.")
    rates = [int(token) for token in tokens]
    for rate in rates:
        validate_positive_int(rate, "sample_rate_hz")
    return rates


def set_and_read_w2_sample_rate(aout, requested_rate_hz: int) -> ProbeResult:
    aout.enableChannel(TAG_ANALOG_OUTPUT_CHANNEL, True)
    aout.setSampleRate(TAG_ANALOG_OUTPUT_CHANNEL, requested_rate_hz)
    actual_rate_hz = float(aout.getSampleRate(TAG_ANALOG_OUTPUT_CHANNEL))
    return ProbeResult(requested_rate_hz=requested_rate_hz, actual_rate_hz=actual_rate_hz)


def format_rate(rate_hz: float) -> str:
    return f"{rate_hz:,.3f}".rstrip("0").rstrip(".")


def print_probe_result(result: ProbeResult) -> None:
    print(f"Requested rate   : {format_rate(result.requested_rate_hz)} Hz")
    print(f"Actual rate      : {format_rate(result.actual_rate_hz)} Hz")
    print(f"Delta            : {format_rate(result.delta_hz)} Hz ({result.delta_percent:+.3f} %)")
    print(f"Sample period    : {result.sample_period_us:.6f} us/sample")
    print(f"128-sample bit   : {result.iso14443a_106k_bit_time_us:.6f} us")
    print(f"64-sample half   : {result.iso14443a_half_bit_time_us:.6f} us")
    print(f"16-sample cycle  : {result.iso14443a_fc16_cycle_us:.6f} us")
    print(f"Samples/fc/16    : {result.samples_per_fc16_cycle:.6f}")
    if abs(result.actual_rate_hz - CARRIER_FREQUENCY_HZ) < 1.0:
        print("ISO14443A 106k   : W2 rate matches 13.56 MHz exactly")
    else:
        print("ISO14443A 106k   : W2 rate does not match 13.56 MHz")


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Probe ADALM2000 W2 AnalogOut sample rate.")
    parser.add_argument(
        "--rate",
        type=int,
        default=DEFAULT_REQUESTED_SAMPLE_RATE_HZ,
        help="Requested W2 sample rate in samples/s. Default: 13.56 MHz.",
    )
    parser.add_argument(
        "--rates",
        help="Comma-separated sweep list, for example: 1000000,7500000,13560000",
    )
    parser.add_argument(
        "--sweep-common",
        action="store_true",
        help="Sweep a small built-in list of common rates including 13.56 MHz.",
    )
    return parser


def select_requested_rates(args: argparse.Namespace) -> List[int]:
    if args.rates:
        return parse_rate_list(args.rates)
    if args.sweep_common:
        return list(DEFAULT_SWEEP_RATES_HZ)
    validate_positive_int(args.rate, "rate")
    return [args.rate]


def run_probe(requested_rates_hz: Iterable[int]) -> int:
    ctx = None
    aout = None
    try:
        ctx = open_m2k_context()
        aout = ctx.getAnalogOut()
        aout.reset()
        print("ADALM2000 W2 AnalogOut Sample-Rate Probe")
        print(f"W2 channel       : {TAG_ANALOG_OUTPUT_CHANNEL}")
        print(f"Carrier target   : {CARRIER_FREQUENCY_HZ:,} Hz")
        print("")
        first = True
        for requested_rate_hz in requested_rates_hz:
            if not first:
                print("")
            first = False
            result = set_and_read_w2_sample_rate(aout, requested_rate_hz)
            print_probe_result(result)
        return 0
    except Exception as exc:
        print(f"Error: {exc}")
        return 1
    finally:
        if aout is not None:
            try:
                aout.stop()
            except Exception:
                pass
            try:
                aout.enableChannel(TAG_ANALOG_OUTPUT_CHANNEL, False)
            except Exception:
                pass
        if ctx is not None:
            libm2k.contextClose(ctx)


def main(argv: Sequence[str]) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    try:
        requested_rates_hz = select_requested_rates(args)
    except ValueError as exc:
        print(f"Error: {exc}")
        return 1
    return run_probe(requested_rates_hz)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
