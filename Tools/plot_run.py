"""Create one e2 plot and one combined wheel RPM plot from a recorded session."""
import csv
import math
import os
from pathlib import Path
import tempfile


def read_csv(path):
    with path.open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def series(rows, field):
    """Break traces at invalid measurements and gaps longer than 250 ms."""
    times, values = [], []
    last = None
    for row in rows:
        t = float(row['time_s'])
        if last is not None and t - last > .25:
            times.append(math.nan)
            values.append(math.nan)
        times.append(t)
        values.append(float(row[field]) if row[field] else math.nan)
        last = t
    return times, values


def render_run(directory, index):
    directory = Path(directory)
    errors = read_csv(directory / f'e2_{index}.csv')
    wheels = read_csv(directory / f'wheel_speeds_{index}.csv')
    if not errors or not wheels:
        raise ValueError(f'No measured samples in {directory}')
    with tempfile.TemporaryDirectory(prefix='linerobot-matplotlib-') as cache:
        # Keep the plotting cache outside the recorded output files.
        previous_cache = os.environ.get('MPLCONFIGDIR')
        os.environ['MPLCONFIGDIR'] = cache
        try:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt

            fig, ax = plt.subplots(figsize=(8, 4), constrained_layout=True)
            ax.plot(*series(errors, 'e2_mm'), color='#245a9c', linewidth=1.1,
                    marker='.', markersize=2)
            ax.axhline(0, color='black', linewidth=.6)
            ax.set(title=f'Sai số bám line e2 – lần chạy {index}',
                   xlabel='Thời gian (s)', ylabel='Sai số e2 (mm)')
            ax.grid(alpha=.25)
            fig.savefig(directory / f'e2_{index}.png', dpi=200)
            plt.close(fig)

            fig, ax = plt.subplots(figsize=(8, 4), constrained_layout=True)
            ax.plot(*series(wheels, 'left_rpm'), label='Bánh trái', color='#245a9c',
                    linewidth=1.1, marker='.', markersize=2)
            ax.plot(*series(wheels, 'right_rpm'), label='Bánh phải', color='#bd5729',
                    linewidth=1.1, marker='.', markersize=2)
            ax.set(title=f'Vận tốc hai bánh xe – lần chạy {index}',
                   xlabel='Thời gian (s)', ylabel='Vận tốc (rpm)')
            ax.grid(alpha=.25)
            ax.legend()
            fig.savefig(directory / f'wheel_speeds_{index}.png', dpi=200)
            plt.close(fig)
        finally:
            if previous_cache is None:
                os.environ.pop('MPLCONFIGDIR', None)
            else:
                os.environ['MPLCONFIGDIR'] = previous_cache
