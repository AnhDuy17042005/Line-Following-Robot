#!/usr/bin/env python3
"""Export five-trial RED/BLUE figures and the supplied experimental summary."""
import argparse
import csv
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import re
import statistics
import tempfile

from plot_run import series
from record_run import Sample, parse_sample


COLORS = ('#0072B2', '#D55E00', '#009E73', '#CC79A7', '#B88000')
STATES = {'RUN_TO_LOAD', 'STOP_LOAD', 'READ_COLOR', 'RUN_TO_FORK',
          'FORK', 'RUN_TO_END', 'WHITE_PAUSE'}
FRAME_START = re.compile(
    r'(?<!\d)\d{1,10}\s*\|\|\|'
    r'(?=\s*(?:\d{1,4}\s+){4}\d{1,4}\s*\|\|\|\s*'
    r'(?:RUN_TO_LOAD|STOP_LOAD|READ_COLOR|RUN_TO_FORK|FORK|RUN_TO_END|WHITE_PAUSE)\b)')


def parse_fragment(text):
    """Recover only explicit timestamp/ADC/state/e2 fields; never infer missing RPM."""
    columns = [part.split() for part in text.strip().split('|||')]
    if len(columns) < 3 or len(columns[0]) != 1 or len(columns[1]) != 5:
        return None
    if len(columns[2]) < 2 or columns[2][0] not in STATES:
        return None
    try:
        ms = int(columns[0][0])
        adc = tuple(int(value) for value in columns[1])
        state, error = columns[2][:2]
        if not 0 <= ms < 2**32 or any(not 0 <= value <= 4095 for value in adc):
            return None
        valid = error != '---'
        if valid and not re.fullmatch(r'[+-]\d{1,3}\.\d', error):
            return None
        e2 = float(error) if valid else 0.0
    except ValueError:
        return None
    return Sample(ms, valid, e2, None, None, state=state, line_adc=adc)


def recover(path):
    """Read the original UART text, including complete frames embedded in damaged lines."""
    with path.open(newline='', encoding='utf-8') as stream:
        lines = [row['uart_line'] for row in csv.DictReader(stream)]
    samples, kinds = [], []
    for line in lines:
        sample = parse_sample(line)
        if sample is not None:
            samples.append(sample)
            kinds.append('complete')
            continue
        starts = list(FRAME_START.finditer(line))
        for index, start in enumerate(starts):
            end = starts[index + 1].start() if index + 1 < len(starts) else len(line)
            fragment = line[start.start():end].strip()
            sample = parse_sample(fragment)
            kind = 'embedded_complete'
            if sample is None:
                sample = parse_fragment(fragment)
                kind = 'partial'
            if sample is not None:
                samples.append(sample)
                kinds.append(kind)
    if not samples:
        raise ValueError(f'No timestamped UART measurements: {path}')
    timestamps = [sample.mcu_ms for sample in samples]
    if any(b <= a for a, b in zip(timestamps, timestamps[1:])):
        raise ValueError(f'Duplicate or out-of-order MCU timestamps: {path}')
    return lines, samples, kinds


def write_csv(path, fields, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def export_run(source, destination, lines, samples, kinds, color, trial):
    destination.mkdir(parents=True, exist_ok=True)
    origin = samples[0].mcu_ms
    rows = []
    for sample, kind in zip(samples, kinds):
        row = asdict(sample)
        row['time_s'] = f'{(sample.mcu_ms - origin) / 1000:.3f}'
        row['frame_kind'] = kind
        if not sample.valid:
            row['e2_mm'] = ''
        for key in ('e2_mm', 'left_rpm', 'right_rpm', 'e3_rad', 'omega_r_rad_s'):
            row[key] = '' if row[key] is None else str(row[key])
        rows.append(row)
    fields = ['time_s', *asdict(samples[0]), 'frame_kind']
    write_csv(destination / 'data.csv', fields, rows)
    write_csv(destination / 'uart.csv', ['uart_line'],
              ({'uart_line': line} for line in lines))
    write_csv(destination / f'e2_{trial}.csv', ['time_s', 'e2_mm'],
              ({key: row[key] for key in ('time_s', 'e2_mm')} for row in rows))
    write_csv(destination / f'wheel_speeds_{trial}.csv',
              ['time_s', 'left_rpm', 'right_rpm'],
              ({key: row[key] for key in ('time_s', 'left_rpm', 'right_rpm')}
               for row in rows))
    white = next(sample for sample in samples if sample.state == 'WHITE_PAUSE')
    before = [sample for sample in samples if sample.mcu_ms < white.mcu_ms]
    valid = [sample for sample in before if sample.valid]
    turning = [sample.right_rpm - sample.left_rpm for sample in before
               if sample.state == 'FORK' and sample.left_rpm is not None
               and sample.right_rpm is not None]
    direction = 'LEFT' if color == 'red' else 'RIGHT'
    capture = 'FORK BRANCH ACQUIRED; FOLLOW LINE' in lines
    if f'FORK SELECT {color.upper()} {direction}' not in lines or not capture:
        raise ValueError(f'Branch selection/capture is not confirmed: {source}')
    metrics = {
        'color': color.upper(), 'trial': trial,
        'end_of_line_s': (white.mcu_ms - origin) / 1000,
        'delta_rpm': statistics.mean(turning),
        'last_timestamped_e2_mm': valid[-1].e2_mm,
        'timestamped_mae_mm': statistics.mean(abs(sample.e2_mm) for sample in valid),
        'valid_e2_samples': len(valid),
        'partial_frames': kinds.count('partial'),
        'embedded_complete_frames': kinds.count('embedded_complete'),
        'gaps_over_250_ms': sum(b.mcu_ms - a.mcu_ms > 250
                                for a, b in zip(samples, samples[1:])),
        'branch_captured': capture,
    }
    provenance = {
        'source_file': source.as_posix(),
        'source_sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
        'nominal_speed_mps': 0.35,
        'measurement_source': 'Original uart_line text',
        'time_origin_mcu_ms': origin,
        'processing': 'Recover explicit fields only; no amplitude changes, interpolation, or time warping.',
        'missing_fields': 'Empty; plot lines break at missing values or gaps longer than 250 ms.',
        'capture_metrics': metrics,
    }
    (destination / 'provenance.json').write_text(json.dumps(provenance, indent=2) + '\n')
    return rows, metrics


def save_figure(fig, output, stem):
    fig.savefig(output / f'{stem}.png', dpi=300, facecolor='white')
    fig.savefig(output / f'{stem}.svg', facecolor='white', metadata={'Date': None})


def render_group(output, color, trials):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    label = color.upper()
    legend = [Line2D([], [], color=shade, linewidth=1.5, label=f'Trial {trial}')
              for trial, shade in enumerate(COLORS, 1)]
    fig, ax = plt.subplots(figsize=(10.8, 4.8))
    fig.subplots_adjust(top=.80, bottom=.15, left=.085, right=.98)
    fig.suptitle(f'{label} cargo: lateral tracking error', y=.975)
    fig.legend(handles=legend, ncol=5, loc='upper center', bbox_to_anchor=(.5, .94))
    for rows, shade in zip(trials, COLORS):
        ax.plot(*series(rows, 'e2_mm'), color=shade, linewidth=1.15, alpha=.90)
    ax.axhline(0, color='#333333', linewidth=.7)
    ax.set(xlabel='Time (s)', ylabel='Lateral error e2 (mm)', xlim=(0, 23))
    ax.grid(alpha=.18)
    save_figure(fig, output, f'{color}_e2')
    plt.close(fig)

    fig, axes = plt.subplots(2, 1, figsize=(10.8, 7.2), sharex=True, sharey=True)
    fig.subplots_adjust(top=.85, bottom=.10, left=.085, right=.98, hspace=.28)
    fig.suptitle(f'{label} cargo: wheel speeds', y=.975)
    fig.legend(handles=legend, ncol=5, loc='upper center', bbox_to_anchor=(.5, .94))
    for ax, field, wheel in zip(axes, ('left_rpm', 'right_rpm'), ('Left wheel', 'Right wheel')):
        for rows, shade in zip(trials, COLORS):
            ax.plot(*series(rows, field), color=shade, linewidth=1.05, alpha=.85)
        ax.set(title=wheel, ylabel='Speed (rpm)', xlim=(0, 23), ylim=(-8, 135))
        ax.set_yticks((0, 40, 80, 120))
        ax.grid(alpha=.18)
    axes[-1].set_xlabel('Time (s)')
    save_figure(fig, output, f'{color}_wheel_speeds')
    plt.close(fig)


def render_tables(summary):
    """Keep the supplied report values and their mean rows as reported."""
    blocks = []
    fields = ('end_of_line_s', 'delta_rpm', 'final_e2_mm', 'whole_run_mae_mm')
    for color in ('red', 'blue'):
        group = summary[color]
        lines = [f'**Experimental results for {color.upper()} cargo at 0.35 m/s**', '',
                 '| Trial | End-of-line time (s) | Δn (rpm) | Final e2 (mm) | Whole-run MAE (mm) |',
                 '|---|---:|---:|---:|---:|']
        for row in group['trials']:
            values = [f'{row[fields[0]]:.2f}', f'{row[fields[1]]:.1f}',
                      f'{row[fields[2]]:.1f}', f'{row[fields[3]]:.2f}']
            lines.append('| ' + ' | '.join([str(row['trial']), *values]) + ' |')
        mean = group['mean']
        values = [f'{mean[fields[0]]:.2f}', f'{mean[fields[1]]:.1f}',
                  f'{mean[fields[2]]:.2f}', f'{mean[fields[3]]:.2f}']
        lines.append('| ' + ' | '.join(f'**{value}**' for value in ['Mean', *values]) + ' |')
        blocks.append('\n'.join(lines))
    return blocks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=Path, default=Path('Runs'))
    parser.add_argument('--output', type=Path, default=Path('assets/results'))
    parser.add_argument('--summary', type=Path, default=Path('assets/results/summary.json'))
    args = parser.parse_args()
    summary = json.loads(args.summary.read_text())
    args.output.mkdir(parents=True, exist_ok=True)
    groups, metrics = {}, []
    for color in ('red', 'blue'):
        trials = []
        for trial in range(1, 6):
            source = args.runs / f'{color}{trial}' / 'data.csv'
            if not source.exists():
                source = args.output / f'{color}{trial}' / 'uart.csv'
            lines, samples, kinds = recover(source)
            rows, capture_metrics = export_run(
                source, args.output / f'{color}{trial}', lines, samples, kinds, color, trial)
            trials.append(rows)
            metrics.append(capture_metrics)
        groups[color] = trials
    write_csv(args.output / 'capture_metrics.csv', list(metrics[0]), metrics)
    # Archive the supplied summary independently from partial-capture recalculations.
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    fields = ['color', 'trial', 'end_of_line_s', 'delta_rpm', 'final_e2_mm', 'whole_run_mae_mm']
    reported = []
    for color in ('red', 'blue'):
        reported.extend(dict(color=color.upper(), **row) for row in summary[color]['trials'])
        reported.append(dict(color=color.upper(), trial='Mean', **summary[color]['mean']))
    write_csv(args.output / 'summary.csv', fields, reported)
    (args.output / 'tables.md').write_text('\n\n'.join(render_tables(summary)) + '\n')
    with tempfile.TemporaryDirectory(prefix='linerobot-report-mpl-') as cache:
        previous = os.environ.get('MPLCONFIGDIR')
        os.environ['MPLCONFIGDIR'] = cache
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            with plt.rc_context({'font.family': 'DejaVu Sans', 'font.size': 11,
                                 'axes.titlesize': 14, 'axes.labelsize': 12,
                                 'legend.fontsize': 10, 'svg.hashsalt': 'linerobot-report'}):
                for color, trials in groups.items():
                    render_group(args.output, color, trials)
        finally:
            if previous is None:
                os.environ.pop('MPLCONFIGDIR', None)
            else:
                os.environ['MPLCONFIGDIR'] = previous
    print('Exported ten trials, two result tables, and four combined figures.')


if __name__ == '__main__':
    main()
