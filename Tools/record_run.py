#!/usr/bin/env python3
"""Record one UART session into two numbered CSV files and two PNG plots."""
import argparse
import csv
from dataclasses import dataclass
import math
import re
from pathlib import Path
import sys
import time


@dataclass(frozen=True)
class Sample:
    mcu_ms: int
    valid: bool
    e2_mm: float
    left_rpm: int | None
    right_rpm: int | None


def parse_table_sample(line):
    columns = [part.split() for part in line.strip().split('|||')]
    if len(columns) != 4 or list(map(len, columns)) != [1, 5, 2, 6]:
        return None
    try:
        ms = int(columns[0][0])
        state, error = columns[2]
        if not (0 <= ms < 2**32) or state not in {
                'RUN_TO_LOAD', 'STOP_LOAD', 'READ_COLOR', 'RUN_TO_FORK',
                'FORK', 'RUN_TO_END', 'WAIT_LINE', 'WHITE_PAUSE'}:
            return None
        for value in columns[1]:
            if value != '---' and not 0 <= int(value) <= 4095:
                return None
        for value in columns[3][:4]:
            if value != '---' and not 0 <= int(value) <= 65535:
                return None
        if columns[3][4] not in {'NONE', 'RED', 'BLUE'}:
            return None
        if not re.fullmatch(r'(?:[0-9]|10)/10', columns[3][5]):
            return None
        valid = error != '---'
        if valid and not re.fullmatch(r'[+-][0-9]{1,3}\.[0-9]', error):
            return None
        e2 = float(error) if valid else 0.0
    except ValueError:
        return None
    # The readable firmware table deliberately has no wheel-speed fields.
    return Sample(ms, valid, e2, None, None)


def parse_sample(line):
    """Ignore diagnostic text, headers, and incomplete/corrupt UART frames."""
    if '|||' in line:
        return parse_table_sample(line)
    fields = line.strip().split(',')
    if len(fields) != 13 or fields[0] != 'C':
        return None
    try:
        ms, phase, valid, *values = map(int, fields[1:])
    except ValueError:
        return None
    if not (0 <= ms < 2**32 and 0 <= phase < 8 and valid in (0, 1)):
        return None
    if any(abs(value) > 9999 for value in values):
        return None
    return Sample(ms, bool(valid), values[0] / 10, values[-2], values[-1])


class RunRecorder:
    def __init__(self, output):
        output = Path(output)
        output.mkdir(parents=True, exist_ok=True)
        indices = [int(p.name[4:]) for p in output.glob('run_*')
                   if p.is_dir() and p.name[4:].isdigit()]
        self.index = max(indices, default=0) + 1
        while True:
            self.directory = output / f'run_{self.index}'
            try:
                self.directory.mkdir()
                break
            except FileExistsError:
                self.index += 1
        self.files = [
            (self.directory / f'e2_{self.index}.csv').open('w', newline='', encoding='utf-8'),
            (self.directory / f'wheel_speeds_{self.index}.csv').open('w', newline='', encoding='utf-8'),
        ]
        self.error_writer, self.wheel_writer = [csv.writer(f) for f in self.files]
        self.error_writer.writerow(['time_s', 'e2_mm'])
        self.wheel_writer.writerow(['time_s', 'left_rpm', 'right_rpm'])
        self.previous_ms = None
        self.elapsed_ms = 0
        self.samples = 0
        self.done = False
        print(f'Recording run {self.index}: {self.directory}', flush=True)

    def close(self):
        self.done = True
        for f in self.files:
            f.close()

    def feed(self, line):
        if self.done:
            return
        line = line.strip()
        if '|||' in line or line.startswith('---') or line.startswith(('STATE ', 'LOAD STOP', 'COLOR INIT FAIL',
                            'COLOR READ ERROR', 'CARGO ', 'RESUME ', 'WARN ', 'A=',
                            'WHITE PAUSE ', 'LINE REACQUIRED;', 'LOAD DETECT ',
                            'LOAD SIGNAL ', 'CAL LOADED ')):
            print(line, flush=True)
        if (line == 'STATE STOP_END' or 'MOTORS STOPPED' in line or
                '; STOPPED' in line or (self.samples and line.startswith('ROBOT INIT'))):
            self.done = True
            return
        sample = parse_sample(line)
        if sample is None or self.previous_ms == sample.mcu_ms:
            return
        delta = 0 if self.previous_ms is None else (sample.mcu_ms - self.previous_ms) % 2**32
        if delta > 2**31:
            self.done = True  # MCU reset: finish this session without mixing runs.
            return
        self.elapsed_ms += delta
        self.previous_ms = sample.mcu_ms
        t = f'{self.elapsed_ms / 1000:.3f}'
        self.error_writer.writerow([t, f'{sample.e2_mm:.1f}' if sample.valid else ''])
        self.wheel_writer.writerow([t, sample.left_rpm, sample.right_rpm])
        self.samples += 1
        for f in self.files:
            f.flush()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True, help='UART device, e.g. /dev/ttyUSB0 or COM3')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--output', type=Path, default=Path('Runs'))
    parser.add_argument('--duration', type=float, help='Stop after this many seconds; otherwise Ctrl+C or MCU reset')
    args = parser.parse_args()
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error('--duration must be finite and positive')

    import serial
    from plot_run import render_run

    recorder = None
    result = 0
    try:
        with serial.Serial(port=None, baudrate=args.baud, timeout=.2,
                           exclusive=True if sys.platform.startswith('linux') else None) as stream:
            stream.dtr = False
            stream.rts = False
            stream.port = args.port
            stream.open()
            recorder = RunRecorder(args.output)
            print(f'Listening on {args.port} at {args.baud} baud. Ctrl+C to save.', flush=True)
            deadline = time.monotonic() + args.duration if args.duration else math.inf
            pending = bytearray()
            waiting = False
            while not recorder.done and time.monotonic() < deadline:
                try:
                    if not stream.is_open:
                        stream.open()
                        print(f'UART reconnected; continuing run {recorder.index}.', flush=True)
                        waiting = False
                    pending.extend(stream.read(stream.in_waiting or 1))
                except (serial.SerialException, OSError) as error:
                    stream.close()
                    pending.clear()
                    if not waiting:
                        print(f'UART interrupted: {error}\nWaiting to reconnect; '
                              f'keeping run {recorder.index}. Ctrl+C to save.',
                              file=sys.stderr, flush=True)
                    waiting = True
                    time.sleep(min(.5, max(0, deadline - time.monotonic())))
                    continue
                while b'\n' in pending and not recorder.done:
                    line, _, pending = pending.partition(b'\n')
                    recorder.feed(line.decode('utf-8', errors='replace'))
                if len(pending) > 4096:
                    pending.clear()
    except KeyboardInterrupt:
        pass
    except (serial.SerialException, OSError) as error:
        print(f'Capture stopped: {error}', file=sys.stderr)
        result = 1
    finally:
        if recorder is not None:
            recorder.close()
    if recorder is None:
        return 1
    if not recorder.samples:
        print('No UART table or legacy C,... samples received; no plots generated.', file=sys.stderr)
        return 1
    render_run(recorder.directory, recorder.index)
    print(f'Saved {recorder.samples} samples: {recorder.directory}', flush=True)
    return result


if __name__ == '__main__':
    raise SystemExit(main())
