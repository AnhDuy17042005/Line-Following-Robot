"""Kiểm thử hồi quy closed-loop có tính xác định, dùng C controller thực tế.

Plant đơn giản hóa theo Mục 6.2 này không phải kiểm chứng trên phần cứng: giả định
line liên tục, nhiễu vị trí +/-0.5 mm, lượng tử hóa 0.5/7.5 mm, đáp ứng bánh xe
bậc nhất, không trượt và phép đo encoder lượng tử hóa 1320 count/rev. Dừng tại
biên sensor +/-30 mm; không tích phân giá trị line giả vượt ngoài biên này.
Dùng --source PATH để so sánh với một phiên bản lyapunov.c khác đã lưu.
"""
import argparse
import ctypes
import math
import os
from pathlib import Path
import random
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def simulate(lib, speed, curvature, lag, offset, seed, resolution):
    lib.LineLyapunov_Reset()
    update = lib.LineLyapunov_Update
    error, heading, left, right = offset, 0.0, 0.0, 0.0
    rng = random.Random(seed)
    left_distance = right_distance = 0.0
    last_left_count = last_right_count = 0
    counts_per_meter = 1320 / (math.pi * 0.080)
    peak, squares, saturations = abs(error), [], 0
    for tick in range(1200):
        sample = round((error + rng.uniform(-0.0005, 0.0005)) / resolution) * resolution
        left_count = round(left_distance * counts_per_meter)
        right_count = round(right_distance * counts_per_meter)
        left_rpm = (left_count - last_left_count) * 60 / (1320 * 0.01)
        right_rpm = (right_count - last_right_count) * 60 / (1320 * 0.01)
        last_left_count, last_right_count = left_count, right_count
        command = update(sample, speed, left_rpm, right_rpm, 0.01)
        assert math.isfinite(command)
        limit = 2 * speed / 0.190
        saturations += abs(command) >= limit
        command = min(limit, max(-limit, command))
        # Bước mô phỏng plant là 1 ms; sampling time của controller/encoder vẫn là 10 ms.
        for _ in range(10):
            alpha = 1 - math.exp(-0.001 / lag) if lag else 1
            left += (speed - 0.095 * command - left) * alpha
            right += (speed + 0.095 * command - right) * alpha
            left_distance += left * 0.001
            right_distance += right * 0.001
            velocity = (left + right) / 2
            yaw = (right - left) / 0.190
            omega_ref = velocity * curvature if tick >= 400 else 0
            error += (velocity * math.sin(heading) - 0.183 * yaw) * 0.001
            heading += (omega_ref - yaw) * 0.001
        peak = max(peak, abs(error))
        if abs(error) > 0.030:
            return False, peak * 1000, None, saturations
        if tick > 1000:
            squares.append(error * error)
    rms = math.sqrt(sum(squares) / len(squares)) * 1000
    return True, peak * 1000, rms, saturations


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=ROOT / 'Core/Robot/lyapunov.c')
    args = parser.parse_args()
    failures, cases = 0, 0
    with tempfile.TemporaryDirectory(prefix='linerobot-simulation-') as directory:
        output = Path(directory) / 'controller.so'
        subprocess.run([os.environ.get('CC', 'cc'), '-shared', '-fPIC',
                        '-I' + str(ROOT / 'Core/Robot'), str(args.source),
                        '-lm', '-o', str(output)], check=True)
        lib = ctypes.CDLL(str(output))
        lib.LineLyapunov_Update.argtypes = [ctypes.c_float] * 5
        lib.LineLyapunov_Update.restype = ctypes.c_float
        for resolution in (0.0005, 0.0075):
            for speed in (0.10, 0.25, 0.35):
                for curvature in (0, 1.25, -1.25, 2, -2):
                    results = [simulate(lib, speed, curvature, lag, offset, seed, resolution)
                               for lag in (0, 0.05, 0.10, 0.20)
                               for offset in (0.005, 0.015, 0.025)
                               for seed in range(3)]
                    lost = sum(not result[0] for result in results)
                    failures += lost
                    cases += len(results)
                    rms = max((r[2] for r in results if r[2] is not None), default=math.nan)
                    print(f'q={resolution*1000:.1f}mm v={speed:.2f} curvature={curvature:+.2f}/m '
                          f'lost={lost}/{len(results)} '
                          f'peak={max(r[1] for r in results):.2f}mm '
                          f'max_final_rms={rms:.2f}mm')
    print(f'{cases - failures}/{cases} cases remained within the sensor span; '
          'simulation only, not a guarantee on hardware.')
    raise SystemExit(1 if failures else 0)


if __name__ == '__main__':
    main()
