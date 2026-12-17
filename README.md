# AX100-style guitar-to-MIDI converter for ESP32-S3

Six strings in, MIDI out: **MIDI channel n = string n** (channel 1 = low E … channel 6 = high e),
note on/off, velocity and 14-bit pitch bend, like the original Axon AX100 MkII.

The pitch tracker (`components/axon_core`) is a re-implementation of the signal chain that was
reverse-engineered from the AX100 MkII firmware V7.28 (resonator per string, zero crossings with
sub-sample interpolation, period → pitch in 1/256 semitone). It is plain C without hardware
dependencies and is tested on the PC with synthetic guitar signals.

> **Status:** the pitch core is tested on a PC with synthetic signals only. The ESP32-S3 firmware
> **has not been run on real hardware**, and the author had no ESP-IDF toolchain when writing it.
> The first GitHub Actions run is therefore also the first real compile. Expect to fix small things.

## Contents

| Path | Purpose |
|---|---|
| `components/axon_core/` | pitch tracker, see its [README](components/axon_core/README.md) (early detection with harmonics) |
| `components/axon_core/test/` | host tests (note grid, playing situations) |
| `main/` | ESP32-S3 firmware: ADC capture, MIDI out, main |
| `.github/workflows/build.yml` | CI: runs the core tests, then builds the firmware with ESP-IDF 5.3 |
| `sdkconfig.defaults` | settings for an ESP32-S3 N16R8 board |

## Compile on GitHub (no local toolchain)

1. Create a new repository on GitHub and push this folder (`git init`, `git add .`, `git commit`, `git remote add origin …`, `git push -u origin main`).
2. Open the **Actions** tab. The workflow *build* starts on every push (or press *Run workflow*).
3. When it is green, open the run and download the artifact **firmware-esp32s3-v5.3.2** (bootloader, partition table, application, `flash_args`).

Job 1 (*Pitch core tests*) must pass before job 2 builds the firmware.

## Flash

With ESP-IDF installed, `idf.py -p <port> flash monitor`. With only the downloaded artifact and `esptool`:

```sh
esptool.py --chip esp32s3 -p <port> -b 460800 write_flash \
  0x0 bootloader.bin 0x8000 partition-table.bin 0x10000 ax100_guitar_midi.bin
```

(The offsets are the ESP-IDF defaults for the ESP32-S3; `flash_args` in the artifact lists them
authoritatively.)

## Hardware

Default pins for an ESP32-S3 N16R8 board (all configurable via `idf.py menuconfig` → *AX100 Guitar-to-MIDI*):

| Function | GPIO |
|---|---|
| String 1 (low E) | 1 (ADC1_CH0) |
| String 2 (A) | 2 (ADC1_CH1) |
| String 3 (D) | 4 (ADC1_CH3) |
| String 4 (G) | 5 (ADC1_CH4) |
| String 5 (B, sampled twice per scan) | 6 (ADC1_CH5) |
| String 6 (high e, sampled twice per scan) | 7 (ADC1_CH6) |
| MIDI OUT (DIN, UART1 TX, 31250 baud) | 17 |
| Status LED | off by default (`-1`) |

Avoid GPIO26–32 and 35–37 (flash / octal PSRAM) and be careful with the strapping pins 0, 3, 45, 46.
Only ADC1 pins (GPIO1–10) are accepted.

**Each string input needs an analogue front end** (the ESP32 ADC cannot take a raw pick-up signal):
AC coupling, bias to about 1.5 V, a rail-to-rail op-amp buffer and an anti-alias low-pass
(about 3 kHz for E/A/D/G, about 6 kHz for B/e). The internal ADC is roughly a 9–10 bit converter;
signals should stay within about ±0.9 V around the bias. For DIN MIDI use a buffer and two 33 Ω
resistors (3.3 V) or the usual 220 Ω (5 V). Details are in the project documentation, annex D.

## How sampling works

One ADC1 scan has 8 slots (`e B G D e B A E`) at 64 kS/s in total, i.e. a scan every 125 µs:

* strings E, A, D, G: 8 kHz each
* strings B, e: 16 kHz each (two evenly spaced samples per scan, like in the original)

Every conversion carries its channel number, so it is routed to the right string. If the driver
rejects a repeated channel inside one pattern, the code falls back to 6 slots at 48 kS/s
(8 kHz per string); the log says which pattern is active.

## First start (bring-up)

1. Connect only MIDI OUT and one string input; open the serial monitor (`idf.py monitor`).
2. With *Print level statistics* on (default) the log shows every 2 s, per string, the raw ADC min/max, the envelope and the resonator centre frequency.
3. With a quiet string the peak-to-peak value should be small (a few counts) and centred near 2048. If it sits at 0 or 4095 the bias is wrong.
4. When plucking, aim for peak-to-peak well above 200 and below about 3600 counts.
5. Adjust *Note-on level* if notes are missed (lower it) or triggered by noise (raise it).
6. Make your synth listen on channels 1–6 and set its pitch bend range to the configured value (the firmware also sends RPN 0 at start).

## Configuration

`idf.py menuconfig` → *AX100 Guitar-to-MIDI*: pins, bend range (default ±2 semitones), note-on level, tuning offset, statistics log, and the experimental **early pitch detection**.

## Known limits

* Latency is physical: a reliable pitch needs 2–3 periods. In synthetic tests the mean time to note-on is 33.6 ms (low E about 67 ms, high e about 16 ms); with early detection 28.3 ms, at the price of about 4 % wrong first notes.
* Tests use synthetic signals. Real pick-ups, string crosstalk, chords, slides and hand muting are untested.
* The original's pitch table and several parameter sets were not in the EPROM dump; the table is replaced by the formula `256·(69 + 12·log2(f/440))`.
* No USB-MIDI yet (DIN MIDI only).
* No license has been chosen; add one before publishing.
