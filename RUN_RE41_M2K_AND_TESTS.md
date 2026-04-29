# Running `re41_m2k_reqa_atqa_sync.py` and waveform tests

This project targets Python 3.11.

## Run the RE41/M2K tag waveform script

From the project folder:

```cmd
cd /d "C:\Users\saran\OneDrive\Desktop\Babylone poc emutag\Babylone-poc-emutag"
```

Dry-run a high-speed Type A BPSK response without touching hardware:

```cmd
py -3.11 re41_m2k_reqa_atqa_sync.py --mode tag --dry-run --data-rate 212000 --tag-response-binary 1001
```

```cmd
py -3.11 re41_m2k_reqa_atqa_sync.py --mode tag --dry-run --data-rate 424000 --tag-response-binary 1001
```

```cmd
py -3.11 re41_m2k_reqa_atqa_sync.py --mode tag --dry-run --data-rate 848000 --tag-response-binary 1001
```

Run the hardware tag path:

```cmd
py -3.11 re41_m2k_reqa_atqa_sync.py --mode tag --data-rate 212000 --tag-output-mode cyclic --tag-devices both --frame-delay-fc 2189 --w1-high-voltage 3.3 --w1-low-voltage 0.0 --w1-high-samples 10000 --w1-low-samples 20000 --tag-response-binary 001000101110000001
```

Change `--data-rate` to `424000` or `848000` to test the other high-speed BPSK rates.

## Run the waveform test file

Run only `tests/test_re41_w2_waveform.py`:

```cmd
py -3.11 -m unittest tests.test_re41_w2_waveform
```

Run the full test suite:

```cmd
py -3.11 -m unittest discover -s tests
```

## If `py -3.11` is not installed

This workspace has also been tested with a local Python embeddable runtime under `.codex-python`.

Run the waveform test file:

```cmd
".\.codex-python\python-3.11.9-embed-amd64\python.exe" -m unittest tests.test_re41_w2_waveform
```

Run the full test suite:

```cmd
".\.codex-python\python-3.11.9-embed-amd64\python.exe" -m unittest discover -s tests
```

Expected full-suite result:

```text
Ran 37 tests
OK
```

## High-speed Type A timing currently implemented

For `212000`, `424000`, and `848000`, the tag response path uses BPSK with subcarrier `fc/16`.

Frame order:

```text
frame delay -> SOF preamble -> sync bit -> data bits -> EOF -> gap
```

SOF and bit timing:

```text
SOF preamble : 32 subcarrier cycles = 512/fc ~= 37.76 us
Sync bit     : inverted phase for 1 etu
Data bit 1   : normal phase for 1 etu
Data bit 0   : inverted phase for 1 etu
EOF          : no subcarrier for 1 etu
```

Rate timing:

```text
212 kbit/s : 1 etu = 64/fc ~= 4.720 us, 4 subcarrier cycles/bit
424 kbit/s : 1 etu = 32/fc ~= 2.360 us, 2 subcarrier cycles/bit
848 kbit/s : 1 etu = 16/fc ~= 1.180 us, 1 subcarrier cycle/bit
```
