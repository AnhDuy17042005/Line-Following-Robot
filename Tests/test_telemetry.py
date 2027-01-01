"""Test full UART recording, two CSV data series, and two plots."""
import io
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'Tools'))
from record_run import RunRecorder, main, parse_sample
from plot_run import read_csv, render_run, series


def frame(ms, e2=25, valid=1, phase=0, left=60, right=75):
    return f'C,{ms},{phase},{valid},{e2},0,0,0,0,84,90,{left},{right}'


def table(ms, error='+2.5', state='RUN_TO_END'):
    return (f'{ms:10} ||| 1000 2000 3000 4000 4095 ||| {state:11} {error:>6} '
            '|||  1234  5678 21074 40000 BLUE 10/10')


def rpm_table(ms, error='+2.5', state='RUN_TO_END', left=60, right=75):
    columns = table(ms, error, state).split('|||')
    return '|||'.join(columns[:3]) + f'||| {left} {right} |||' + columns[3]


def estimator_table(ms, error='+2.5', e3='+0.125', omega_r='-0.500', **kwargs):
    columns = rpm_table(ms, error, **kwargs).split('|||')
    columns[2] += f'{e3} {omega_r} '
    return '|||'.join(columns)


class TelemetryTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory(prefix='linerobot-csv-test-')
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        self.stdout = redirect_stdout(io.StringIO())
        self.stdout.__enter__()
        self.addCleanup(self.stdout.__exit__, None, None, None)

    def recorder(self):
        recorder = RunRecorder(self.root)
        self.addCleanup(recorder.close)
        return recorder

    def test_plot_frame_parser_and_recording(self):
        sample = parse_sample('PLOT,50,719,-45,-149,1')
        self.assertEqual((sample.mcu_ms, sample.e2_mm, sample.valid),
                         (50, -14.9, True))
        self.assertEqual((sample.left_rpm, sample.right_rpm), (71.9, -4.5))
        for text in ('PLOT,50,719,-45,-149', 'PLOT,50,719,-45,-149,2',
                     'PLOT,-1,719,-45,-149,1', 'PLOT,50,100000,-45,-149,1',
                     'PLOT,50,719,-45,nan,1'):
            self.assertIsNone(parse_sample(text))
        recorder = self.recorder()
        recorder.feed('STATE RUN_TO_LOAD')
        recorder.feed('PLOT,0,719,-45,-149,1')
        recorder.feed('PLOT,50,0,0,0,0')
        recorder.close()
        errors = read_csv(recorder.directory / 'e2_1.csv')
        wheels = read_csv(recorder.directory / 'wheel_speeds_1.csv')
        data = read_csv(recorder.directory / 'data.csv')
        self.assertEqual([r['time_s'] for r in errors], ['0.000', '0.050'])
        self.assertEqual([r['e2_mm'] for r in errors], ['-14.9', ''])
        self.assertEqual([r['left_rpm'] for r in wheels], ['71.9', '0.0'])
        self.assertEqual([r['right_rpm'] for r in wheels], ['-4.5', '0.0'])
        self.assertEqual(data[0]['record_type'], 'text')
        self.assertEqual(data[1]['record_type'], 'sample')

    def test_parser(self):
        sample = parse_sample(frame(1234, -31))
        self.assertEqual(sample.mcu_ms, 1234)
        self.assertEqual(sample.e2_mm, -3.1)
        self.assertEqual((sample.left_rpm, sample.right_rpm), (60, 75))
        for text in ('C TO_LOAD 50 0 0 0 211 126,136 125,135',
                     'A=1,2,3,4,5', frame(1)[:-1] + 'X', frame(-1),
                     frame(2**32), frame(1, phase=8), frame(1, valid=2),
                     frame(1, e2=10000), 'C,ms,phase,e2_valid'):
            self.assertIsNone(parse_sample(text))

    def test_readable_table_parser(self):
        sample = parse_sample(table(1234, '-14.9'))
        self.assertEqual((sample.mcu_ms, sample.e2_mm, sample.valid), (1234, -14.9, True))
        self.assertEqual((sample.left_rpm, sample.right_rpm), (None, None))
        sample = parse_sample(table(1400, '---', 'WHITE_PAUSE'))
        self.assertFalse(sample.valid)
        for text in (table(-1), table(2**32), table(1234, 'nan'),
                     table(1234, '-1000.0'), table(1234, state='UNKNOWN'),
                     table(1234).replace('4095', '4096'),
                     table(1234).replace('21074', '65536'),
                     table(1234).replace('10/10', '11/10'),
                     table(1234).replace('BLUE', 'MYSTERY'),
                     'ms ||| T1 T2 T3 T4 T5 ||| STATE e2(mm) ||| R G B Clear Color OK'):
            self.assertIsNone(parse_sample(text))

    def test_color_timeout_is_recorded_without_resuming_mission(self):
        recorder = self.recorder()
        recorder.feed(rpm_table(1000, '---', 'READ_COLOR', left=0, right=0))
        message = 'COLOR TIMEOUT 20S; MOVE ROBOT TO START; POWER CYCLE CONTROL TO RESTART'
        recorder.feed(message)
        recorder.feed(rpm_table(21000, '---', 'COLOR_TMO', left=0, right=0))
        self.assertFalse(recorder.done)
        recorder.close()
        rows = read_csv(recorder.directory / 'data.csv')
        self.assertEqual(rows[1]['record_type'], 'text')
        self.assertEqual(rows[1]['uart_line'], message)
        self.assertEqual(rows[2]['record_type'], 'sample')
        self.assertEqual(rows[2]['state'], 'COLOR_TMO')
        self.assertEqual((rows[2]['left_rpm'], rows[2]['right_rpm']), ('0', '0'))

    def test_readable_table_records_errors_without_inventing_rpm(self):
        recorder = self.recorder()
        with redirect_stdout(io.StringIO()) as output:
            recorder.feed(table(1000, '-14.9'))
            recorder.feed(table(1100, '---', 'WHITE_PAUSE'))
            recorder.feed(table(1200, '+0.0'))
        self.assertIn('|||', output.getvalue())
        self.assertFalse(recorder.done)
        recorder.feed('ROBOT INIT')
        self.assertTrue(recorder.done)
        recorder.close()
        errors = read_csv(recorder.directory / 'e2_1.csv')
        wheels = read_csv(recorder.directory / 'wheel_speeds_1.csv')
        self.assertEqual([r['e2_mm'] for r in errors], ['-14.9', '', '0.0'])
        self.assertEqual([r['time_s'] for r in errors], ['0.000', '0.100', '0.200'])
        self.assertTrue(all(r['left_rpm'] == r['right_rpm'] == '' for r in wheels))

    def test_rpm_table_parser(self):
        sample = parse_sample(rpm_table(1234, '-14.9', left=-4, right=65))
        self.assertEqual((sample.mcu_ms, sample.e2_mm, sample.valid), (1234, -14.9, True))
        self.assertEqual((sample.left_rpm, sample.right_rpm), (-4, 65))
        sample = parse_sample(rpm_table(1400, '---', 'STOP_LOAD', left=0, right=0))
        self.assertFalse(sample.valid)
        self.assertEqual((sample.left_rpm, sample.right_rpm), (0, 0))
        sample = parse_sample(rpm_table(1500, left='---', right=75))
        self.assertEqual((sample.left_rpm, sample.right_rpm), (None, 75))
        for value in ('NaN', 'inf', '60.5', '10000', '-10000', '60x'):
            self.assertIsNone(parse_sample(rpm_table(1600, left=value)))

    def test_rpm_table_records_both_wheels_with_same_timestamp_as_error(self):
        recorder = self.recorder()
        recorder.feed(rpm_table(1000, '-14.9', left=60, right=75))
        recorder.feed(rpm_table(1100, '---', 'READ_COLOR', left=0, right=0))
        recorder.feed(rpm_table(1200, '+0.0', left=-4, right=65))
        recorder.feed(rpm_table(1300, left='---', right=70))
        self.assertEqual(recorder.rpm_samples, 4)
        recorder.close()
        errors = read_csv(recorder.directory / 'e2_1.csv')
        wheels = read_csv(recorder.directory / 'wheel_speeds_1.csv')
        self.assertEqual([r['time_s'] for r in errors], [r['time_s'] for r in wheels])
        self.assertEqual([r['e2_mm'] for r in errors], ['-14.9', '', '0.0', '2.5'])
        self.assertEqual([r['left_rpm'] for r in wheels], ['60', '0', '-4', ''])
        self.assertEqual([r['right_rpm'] for r in wheels], ['75', '0', '65', '70'])

    def test_estimator_table_parser_and_recording(self):
        sample = parse_sample(estimator_table(1000, '-14.9', left=71, right=-4))
        self.assertEqual((sample.e2_mm, sample.e3_rad, sample.omega_r_rad_s),
                         (-14.9, .125, -.5))
        self.assertEqual((sample.left_rpm, sample.right_rpm), (71, -4))
        for value in ('nan', 'inf', '0.125', '+0.12', '+10.000', '-10.000'):
            self.assertIsNone(parse_sample(estimator_table(1000, e3=value)))
            self.assertIsNone(parse_sample(estimator_table(1000, omega_r=value)))
        recorder = self.recorder()
        recorder.feed(estimator_table(1000, '-14.9'))
        recorder.feed(estimator_table(1100, '---', '---', '---', state='WHITE_PAUSE'))
        recorder.feed(rpm_table(1200))  # Older firmware without estimator telemetry.
        recorder.close()
        errors = read_csv(recorder.directory / 'e2_1.csv')
        self.assertEqual([r['e3_rad'] for r in errors], ['0.125', '', ''])
        self.assertEqual([r['omega_r_rad_s'] for r in errors], ['-0.500', '', ''])
        self.assertEqual([r['time_s'] for r in errors], ['0.000', '0.100', '0.200'])
        render_run(recorder.directory, recorder.index)
        self.assertTrue((recorder.directory / 'e2_1.png').is_file())

    def test_full_data_csv_preserves_all_uart_columns_and_text(self):
        recorder = self.recorder()
        row = estimator_table(1000, '-14.9', left=71, right=-4)
        missing = ('1100 ||| --- 2000 --- 0 4095 ||| WHITE_PAUSE --- --- --- '
                   '||| 0 --- ||| --- --- --- --- NONE 0/10')
        lines = [
            'ROBOT INIT',
            'ms ||| T1 T2 T3 T4 T5 ||| STATE e2(mm) e3(rad) omega_R(rad/s)',
            row, row,  # Preserve duplicate lines in the complete record.
            '  FORK SELECT BLUE, "RIGHT"  ',
            'WARN ADC READ FAIL; RETRY',
            missing,
            '1200 ||| damaged frame',
            '',
            'ROBOT INIT',  # Preserve the session-end marker when the MCU resets.
        ]
        with redirect_stdout(io.StringIO()) as output:
            for line in lines:
                recorder.feed(line + '\r\n')
        self.assertEqual(output.getvalue(), '\n'.join(lines) + '\n')
        recorder.close()
        rows = read_csv(recorder.directory / 'data.csv')
        self.assertEqual([r['uart_line'] for r in rows], lines)
        self.assertEqual(rows[2], {
            'time_s': '0.000', 'mcu_ms': '1000', 'record_type': 'sample',
            'state': 'RUN_TO_END',
            'T1': '1000', 'T2': '2000', 'T3': '3000', 'T4': '4000', 'T5': '4095',
            'e2_mm': '-14.9', 'e3_rad': '0.125', 'omega_r_rad_s': '-0.500',
            'left_rpm': '71', 'right_rpm': '-4',
            'color_r': '1234', 'color_g': '5678', 'color_b': '21074',
            'color_clear': '40000', 'color': 'BLUE', 'color_confirm': '10/10',
            'uart_line': row,
        })
        self.assertEqual(rows[3]['time_s'], '0.000')
        self.assertEqual(rows[4]['record_type'], 'text')
        self.assertEqual(rows[4]['time_s'], '')
        self.assertEqual(rows[6]['time_s'], '0.100')
        for field in ('T1', 'T3', 'e2_mm', 'e3_rad', 'omega_r_rad_s',
                      'right_rpm', 'color_r', 'color_g', 'color_b', 'color_clear'):
            self.assertEqual(rows[6][field], '')
        self.assertEqual(rows[6]['T4'], '0')
        self.assertEqual(rows[6]['left_rpm'], '0')
        self.assertEqual(rows[7]['record_type'], 'text')
        self.assertEqual(recorder.samples, 2)
        self.assertTrue(recorder.done)

    def test_full_data_csv_preserves_older_formats_and_timestamp_reset(self):
        recorder = self.recorder()
        lines = [table(1000), frame(1100), rpm_table(100)]
        for line in lines:
            recorder.feed(line)
        recorder.close()
        rows = read_csv(recorder.directory / 'data.csv')
        self.assertEqual([r['uart_line'] for r in rows], lines)
        self.assertEqual([r['time_s'] for r in rows], ['0.000', '0.100', ''])
        self.assertEqual(rows[0]['left_rpm'], '')
        self.assertEqual(rows[0]['T1'], '1000')
        self.assertEqual(rows[1]['T1'], '')
        self.assertEqual(rows[1]['left_rpm'], '60')
        self.assertEqual(rows[1]['e3_rad'], '')
        self.assertTrue(recorder.done)

    def test_one_session_and_numbering(self):
        recorder = self.recorder()
        recorder.feed('ROBOT INIT MOTOR DIR CHECK 1')
        recorder.feed(frame(1000))
        recorder.feed('STATE STOP_LOAD')
        recorder.feed(frame(1100, valid=0, phase=1, left=5, right=4))
        recorder.feed('LOAD STOP AT 2100 mm')
        recorder.feed('STATE READ_COLOR')
        recorder.feed(frame(4100, valid=0, phase=2, left=0, right=0))
        recorder.feed('COLOR R=1200 G=500 B=400 C=2000 RED 10/10')
        recorder.feed('CARGO RED')
        recorder.feed('STATE RUN_TO_FORK')
        recorder.feed('RESUME LINE FOLLOWING; CARGO SAVED')
        recorder.feed(frame(4200, -10, phase=3))
        recorder.feed('STATE STOP_END')
        recorder.feed('ROBOT INIT MOTOR DIR CHECK 1')
        recorder.feed(frame(100))  # This process must not record a second run.
        recorder.close()
        errors = read_csv(recorder.directory / 'e2_1.csv')
        wheels = read_csv(recorder.directory / 'wheel_speeds_1.csv')
        self.assertEqual([r['time_s'] for r in errors], ['0.000', '0.100', '3.100', '3.200'])
        self.assertEqual([r['time_s'] for r in errors], [r['time_s'] for r in wheels])
        self.assertEqual(errors[1]['e2_mm'], '')
        self.assertEqual(errors[2]['e2_mm'], '')
        self.assertEqual(set(wheels[0]), {'time_s', 'left_rpm', 'right_rpm'})
        self.assertEqual((wheels[0]['left_rpm'], wheels[0]['right_rpm']), ('60', '75'))
        self.assertEqual((wheels[2]['left_rpm'], wheels[2]['right_rpm']), ('0', '0'))
        self.assertEqual(len(list(self.root.glob('run_*'))), 1)
        for index in (2, 3):
            again = self.recorder()
            self.assertEqual(again.index, index)
            again.feed(frame(500))
            again.close()

    def test_timestamp_wrap_reset_duplicates(self):
        recorder = self.recorder()
        recorder.feed(frame(2**32 - 50))
        recorder.feed(frame(50))
        recorder.feed(frame(50))
        recorder.feed(frame(150))
        recorder.feed(frame(20))  # Reset ends this process's dataset.
        recorder.feed(frame(120))
        recorder.close()
        rows = read_csv(recorder.directory / 'e2_1.csv')
        self.assertEqual([r['time_s'] for r in rows], ['0.000', '0.100', '0.200'])
        self.assertTrue(recorder.done)
        self.assertEqual(len(list(self.root.glob('run_*'))), 1)

    def test_drive_diagnostics_are_visible_and_keep_recording(self):
        recorder = self.recorder()
        with redirect_stdout(io.StringIO()) as output:
            recorder.feed('WARN ADC READ FAIL; HOLD PWM P=0/0 EN=1')
            recorder.feed('A=80,90,3300,85,80 E2=0 D=2500 P=35/35 EN=1 TO_FORK')
        self.assertIn('WARN ADC READ FAIL', output.getvalue())
        self.assertIn('P=35/35 EN=1', output.getvalue())
        self.assertFalse(recorder.done)
        recorder.feed(frame(1000))
        self.assertEqual(recorder.samples, 1)

    def test_load_trigger_diagnostics_are_visible(self):
        recorder = self.recorder()
        with redirect_stdout(io.StringIO()) as output:
            recorder.feed('CAL LOADED OK=5/5 WHITE=1000,1000,1000,1000,1000 BLACK=3000,3000,3000,3000,3000')
            recorder.feed('LOAD DETECT ADC=1000,3000,3000,3000,1000')
            recorder.feed('LOAD SIGNAL x1000=0,1000,1000,1000,0 CONFIRM=3/3')
        self.assertIn('CAL LOADED', output.getvalue())
        self.assertIn('LOAD DETECT ADC=', output.getvalue())
        self.assertIn('CONFIRM=3/3', output.getvalue())
        self.assertFalse(recorder.done)

    def test_white_pause_and_resume_keep_same_session(self):
        recorder = self.recorder()
        recorder.feed(frame(1000, phase=3))
        for base in (1100, 1600):
            with redirect_stdout(io.StringIO()) as output:
                recorder.feed('WHITE PAUSE 5/5; WAITING FOR LINE')
                recorder.feed('STATE WHITE_PAUSE D=100 mm CARGO=RED COLOR=10/10 STOP=10/10')
                recorder.feed(frame(base, valid=0, phase=3, left=0, right=0))
                recorder.feed('LINE REACQUIRED; RESUME ALL 5 SENSORS')
                recorder.feed(frame(base+100, phase=3))
            self.assertIn('WHITE PAUSE 5/5', output.getvalue())
            self.assertIn('LINE REACQUIRED;', output.getvalue())
            self.assertFalse(recorder.done)
        recorder.close()
        self.assertEqual(len(read_csv(recorder.directory / 'e2_1.csv')), 5)
        self.assertEqual(len(read_csv(recorder.directory / 'wheel_speeds_1.csv')), 5)
        self.assertEqual(len(list(self.root.glob('run_*'))), 1)

    def test_plot_gaps(self):
        rows = [dict(time_s='0', e2_mm='2'), dict(time_s='.1', e2_mm=''),
                dict(time_s='2', e2_mm='-1')]
        t, e2 = series(rows, 'e2_mm')
        self.assertTrue(math.isnan(e2[1]))
        self.assertTrue(math.isnan(t[2]))
        self.assertEqual((t[-1], e2[-1]), (2, -1))

    def test_usb_reconnect_during_load_keeps_same_csv(self):
        import serial
        stream = mock.Mock()
        stream.is_open = False
        stream.in_waiting = 0
        stream.open.side_effect = lambda: setattr(stream, 'is_open', True)
        stream.close.side_effect = lambda: setattr(stream, 'is_open', False)
        stream.__enter__ = mock.Mock(return_value=stream)
        stream.__exit__ = mock.Mock(return_value=False)
        stream.read.side_effect = [
            (rpm_table(1000) + '\nSTATE STOP_LOAD\n' +
             rpm_table(1100, '---', 'STOP_LOAD', left=5, right=4) + '\n1200 |||').encode(),
            serial.SerialException('device disconnected'),
            b'',  # An ordinary UART read timeout must not end recording.
            ('garbled fragment\nSTATE READ_COLOR\n' +
             rpm_table(4100, '---', 'READ_COLOR', left=0, right=0) +
             '\nSTATE RUN_TO_FORK\n' + rpm_table(4200, state='RUN_TO_FORK') + '\nROBOT INIT\n').encode(),
        ]
        with (mock.patch.object(sys, 'argv', ['record_run.py', '--port', '/dev/test',
                                             '--output', str(self.root)]),
              mock.patch('serial.Serial', return_value=stream),
              mock.patch('record_run.time.sleep'),
              mock.patch('plot_run.render_run') as render,
              redirect_stderr(io.StringIO())):
            self.assertEqual(main(), 0)
        self.assertEqual(stream.open.call_count, 2)
        self.assertEqual(len(list(self.root.glob('run_*'))), 1)
        errors = read_csv(self.root / 'run_1/e2_1.csv')
        wheels = read_csv(self.root / 'run_1/wheel_speeds_1.csv')
        self.assertEqual([r['time_s'] for r in errors], ['0.000', '0.100', '3.100', '3.200'])
        self.assertEqual(len(wheels), 4)
        self.assertEqual([r['left_rpm'] for r in wheels], ['60', '5', '0', '60'])
        self.assertEqual([r['right_rpm'] for r in wheels], ['75', '4', '0', '75'])
        data = read_csv(self.root / 'run_1/data.csv')
        self.assertEqual(sum(r['record_type'] == 'sample' for r in data), 4)
        self.assertTrue(any(r['uart_line'] == 'garbled fragment' for r in data))
        render.assert_called_once_with(self.root / 'run_1', 1)

    def test_exactly_five_files_and_combined_rpm_plot(self):
        recorder = self.recorder()
        recorder.feed(rpm_table(1000))
        recorder.feed(rpm_table(1100, left=65, right=70))
        recorder.close()
        with mock.patch.dict(os.environ, {'MPLCONFIGDIR': str(self.root / 'cache')}):
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            try:
                with mock.patch.object(plt, 'close'):
                    render_run(recorder.directory, recorder.index)
                figure = plt.gcf()
                self.assertEqual(len(figure.axes), 1)
                axes = figure.axes[0]
                self.assertEqual(axes.get_ylabel(), 'Speed (rpm)')
                self.assertEqual(len(axes.lines), 2)
                self.assertEqual(list(axes.lines[0].get_ydata()), [60, 65])
                self.assertEqual(list(axes.lines[1].get_ydata()), [75, 70])
            finally:
                plt.close('all')
        self.assertEqual({p.name for p in recorder.directory.iterdir()}, {
            'data.csv', 'e2_1.csv', 'wheel_speeds_1.csv', 'e2_1.png', 'wheel_speeds_1.png',
        })
        for name in ('e2_1.png', 'wheel_speeds_1.png'):
            self.assertTrue((recorder.directory / name).read_bytes().startswith(b'\x89PNG\r\n\x1a\n'))


if __name__ == '__main__':
    unittest.main()
