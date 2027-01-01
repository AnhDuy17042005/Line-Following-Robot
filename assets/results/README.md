# Experimental Results at 0.35 m/s

The report covers five RED-cargo trials and five BLUE-cargo trials. The root README presents the result tables and four combined figures.

## Result Tables

[summary.json](summary.json) transcribes the experimental summary supplied by the user. [summary.csv](summary.csv) and [tables.md](tables.md) export those values in English, including the supplied mean rows. These are reported results, rather than recalculations from incomplete serial captures. Means retain the supplied aggregate precision; averaging already-rounded table cells can give a slightly different last digit.

- **End-of-line time:** elapsed time from the first logged sample to the first `WHITE_PAUSE` sample.
- **Δn:** mean right-wheel RPM minus left-wheel RPM during `FORK`. Positive values correspond to the RED left branch, and negative values to the BLUE right branch in these trials.
- **Final e2:** the last valid lateral error before the all-white stop.
- **Whole-run MAE:** mean absolute valid logged lateral error, including stationary and branch-selection phases. It is distinct from RMSE and from a moving-phase-only error measure.
- **Mean row:** the supplied aggregate across the five trials, with equal trial weights.

Final e2 and MAE describe sensor-derived line error, not independently measured geometric position. The branch sensor pair uses a shifted origin, so whole-run MAE summarizes the logged signals rather than a single external position reference.

## Figures

| Cargo | Lateral error | Wheel speeds |
|---|---|---|
| RED | [PNG](red_e2.png) / [SVG](red_e2.svg) | [PNG](red_wheel_speeds.png) / [SVG](red_wheel_speeds.svg) |
| BLUE | [PNG](blue_e2.png) / [SVG](blue_e2.svg) | [PNG](blue_wheel_speeds.png) / [SVG](blue_wheel_speeds.svg) |

Each lateral-error figure overlays five trials. Each wheel-speed figure contains separate left/right panels with five trials per panel. Trial colors are consistent across all figures. PNG files use 300 dpi; SVG files preserve vector text and curves for report export.

Curves are reconstructed from original UART text. Every trial starts at its first recorded MCU sample; there is no time stretching or event alignment. No peak reduction, offset correction, sign changes, smoothing, interpolation, or rescaling is applied. Lines break at missing readings and gaps longer than 250 ms.

## UART Captures and Partial Frames

Folders `red1`–`red5` and `blue1`–`blue5` contain:

- `uart.csv`: archived original serial text, including diagnostics and damaged lines.
- `data.csv`: timestamped measurements recovered from the serial text, with frame classification.
- `e2_N.csv` and `wheel_speeds_N.csv`: the per-trial plotted series.
- `provenance.json`: source path, SHA-256, processing description, and capture metrics.

A complete timestamped frame embedded in a damaged line is retained. A partial frame is used only when its timestamp, all five ADC values, state, and e2 are explicit. Missing RPM remains empty. Fragments with no timestamp are not assigned an inferred time.

[capture_metrics.csv](capture_metrics.csv) independently summarizes timestamped recoverable measurements. It keeps partial-capture recalculations separate from the supplied result tables. RED Trial 1 has one partial timestamped frame. BLUE Trial 1 has damaged/untimed fragments: its last timestamped e2 is −1.1 mm, while a later untimed fragment contains −0.9 mm, matching the supplied final-error value. Missing samples also affect the MAE recalculated from timestamped captures; the reported table values are retained rather than forcing the curves to match them.

## Reproduction

From the repository root:

```bash
python3 Tools/export_readme_results.py --runs Runs --output assets/results
```

If the local `Runs` folder is unavailable, the exporter falls back to the archived `uart.csv` files in the output folders. The supplied summary is loaded from `assets/results/summary.json`; `--summary PATH` can select another explicit summary file.
