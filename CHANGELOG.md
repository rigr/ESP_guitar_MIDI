# Changelog

## 2026-12-17 – Candidate correlator in C (primary note-on)

- **Candidate-lag correlator** ported from the Python prototype into `axon_core` (`use_cand`, default on).
  - Ring buffer per string (256 samples), 25 equal-tempered frets, normalised correlation
    `r = 2·Σ(ab)/Σ(a²+b²)`, shortest lag above threshold wins, confirmed twice ~1 ms apart.
  - Energy gate and attack detector prevent false triggers on 50 Hz hum / noise.
  - Zero-crossing path remains active for continuous pitch-bend after note-on.
- **Measured on synthetic 102-note grid** (same generator as before, 8/16 kHz):
  - mean latency **10.4 ms** (was 28–34 ms)
  - worst latency **26.3 ms** (was ~81–99 ms)
  - **0 wrong first notes, 0 missed**
  - pitch error after lock still ≤ ~1 cent mean
- Tunables: `cand_wf` (1.0), `cand_thr` (0.90), `cand_confirm` (2), `cand_step_ms` (1.0), `cand_gate` (0.05).
- Set `use_cand = false` to fall back to the pure zero-crossing / early-detect path.

## Unreleased (previous handover state)
- `axon_core`: pitch tracker with adaptive resonator, optional harmonic early detection, `SLOPE_OPP` macro.
- Host tests: note grid (102 notes), playing situations. CI thresholds: early off = 0 wrong, early on <= 6 wrong, 0 missed.
- ESP32-S3 firmware: ADC1 continuous capture (8-slot pattern with fallback), DIN MIDI on UART1, Kconfig, bring-up log.
- GitHub workflow `build.yml` (core tests + ESP-IDF 5.3.2 build). **Never run so far.**
- Still open: recording mode, USB-MIDI, real-signal validation, hardware bring-up.
