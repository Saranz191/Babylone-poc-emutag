# Babylone PoC Emutag

Digital baseband generator for ADALM2000 using `libm2k`.

## Included files

- `m2k_digital_baseband.py`: main CLI for generating a serial baseband stream on `DIO0`
- `run_m2k_digital_baseband.cmd`: Windows launcher that prefers Python 3.11
- `requirements.txt`: Python dependency list for the main script

## Quick start

1. Create and activate a Python 3.11 environment.
2. Install the dependency:

```powershell
pip install -r requirements.txt
```

3. Make sure `libm2k.dll` is available by one of these methods:

- set `LIBM2K_DLL_DIR` to a runtime folder containing `libm2k.dll`
- place the runtime under `libm2k_runtime/Windows-VS-2022-x64`
- install Scopy so the script can discover the DLL from the standard Windows path

4. Run the script:

```powershell
py -3.11 .\m2k_digital_baseband.py --dry-run
```

Or use the launcher:

```powershell
.\run_m2k_digital_baseband.cmd --dry-run
```

Run the waveform tests:

```powershell
.\run_tests.cmd
```

Or call `unittest` directly:

```powershell
py -3.11 -m unittest tests.test_tag_response -v
```

## Notes

- `--dry-run` validates configuration and payload generation without opening the ADALM2000.
- The script supports both an interactive menu and direct CLI arguments.
- This repository currently focuses on the `m2k_digital_baseband.py` workflow.

## Tag response example

To generate an ISO14443A-style load-modulation waveform for an ATQA response on `DIO0`:

```powershell
py -3.11 .\m2k_digital_baseband.py --mode MODE_ISO14443A --profile tag_response --tag-bytes "04 00" --data-rate 106000 --dry-run
```

Programmatic use is also supported:

```python
from m2k_digital_baseband import generate_tag_response

waveform = generate_tag_response(data_bytes=b"\x04\x00", data_rate_hz=106_000)
```

`generate_tag_response(...)` sends bytes LSB-first, Manchester-encodes them, and gates a continuous subcarrier that is aligned to the 13.56 MHz carrier sample grid.
