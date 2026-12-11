# coding: UTF-8
"""
ライントレーサのCSVからセンサーの値とモーター指令値のグラフを作成します。
メインプログラムから呼び出して自動作成するほか、保存済みCSVを指定して単独実行できます。

実行例:
    python plot_eiclab_line_follower_log.py run_logs\\run_20261104_120000.csv
    python plot_eiclab_line_follower_log.py run_logs\\run_20261104_120000.csv --output sensors.png

画像データはPNGで保存され、CSV名_plot.pngとして保存します。
センサー値は上段、モーター指令値は下段に描画します。
"""

import argparse
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt

try:
    from pc.plot_font import JAPANESE_FONT_CANDIDATES, configure_japanese_font
except ImportError:
    from plot_font import JAPANESE_FONT_CANDIDATES, configure_japanese_font

REQUIRED_COLUMNS = ('time_s', 'sensor_0', 'sensor_1', 'sensor_2', 'sensor_3', 'motor_left', 'motor_right')
SENSOR_COLUMNS = ('sensor_0', 'sensor_1', 'sensor_2', 'sensor_3')


def read_measurements_extended(csv_path):
    """走行CSVを読み込み、基本4変数と任意の拡張テレメトリ辞書を返す。"""
    times = []
    sensors = {name: [] for name in SENSOR_COLUMNS}
    motor_left = []
    motor_right = []
    extras = {
        'error': [],
        'state': [],
        'rpm_left': [],
        'rpm_right': [],
    }
    present_extras = set()

    with Path(csv_path).open('r', newline='', encoding='utf-8-sig') as csv_file:
        reader = csv.DictReader(csv_file)
        if reader.fieldnames is None:
            raise ValueError('CSVに見出し行がありません')

        missing = [name for name in REQUIRED_COLUMNS if name not in reader.fieldnames]
        if missing:
            raise ValueError(
                'CSVに必要な列がありません: {}（必要な列: {}）'.format(
                    ', '.join(missing), ', '.join(REQUIRED_COLUMNS)
                )
            )
        for key in extras:
            if key in reader.fieldnames:
                present_extras.add(key)

        for line_number, row in enumerate(reader, start=2):
            try:
                values = [float(row[name]) for name in REQUIRED_COLUMNS]
            except (TypeError, ValueError):
                raise ValueError('{}行目に数値でない値があります'.format(line_number)) from None
            if not all(math.isfinite(value) for value in values):
                raise ValueError('{}行目に有限でない数値があります'.format(line_number))

            time_s, *sensor_values, left, right = values
            times.append(time_s)
            for name, value in zip(SENSOR_COLUMNS, sensor_values):
                sensors[name].append(value)
            motor_left.append(left)
            motor_right.append(right)

            for key in ('error', 'rpm_left', 'rpm_right'):
                if key in present_extras:
                    try:
                        val = float(row[key])
                    except (TypeError, ValueError):
                        raise ValueError('{}行目の{}が数値ではありません'.format(line_number, key)) from None
                    extras[key].append(val)
            if 'state' in present_extras:
                extras['state'].append(row['state'])

    if not times:
        raise ValueError('CSVに走行データがありません')
    return times, sensors, motor_left, motor_right, {k: extras[k] for k in present_extras}


def read_measurements(csv_path):
    """走行CSVの列を検証し、時間・センサー値・モーター指令値を読み込む。"""
    times, sensors, motor_left, motor_right, _ = read_measurements_extended(csv_path)
    return times, sensors, motor_left, motor_right


def plot_run_csv(csv_path, output_path=None):
    """走行CSVからPNGグラフを作成して保存パスを返す。"""
    configure_japanese_font()
    csv_path = Path(csv_path)
    times, sensors, motor_left, motor_right, extras = read_measurements_extended(csv_path)

    if output_path is None:
        output_path = csv_path.with_name(csv_path.stem + '_plot.png')
    else:
        output_path = Path(output_path)

    has_error = 'error' in extras and bool(extras['error'])
    has_rpm = ('rpm_left' in extras and 'rpm_right' in extras and bool(extras['rpm_left']))
    n_panels = 2 + (1 if has_error else 0) + (1 if has_rpm else 0)

    figure, axes = plt.subplots(n_panels, 1, sharex=True, figsize=(10, 3.4 * n_panels))
    ax_idx = 0
    sensor_axis = axes[ax_idx]
    ax_idx += 1
    motor_axis = axes[ax_idx]
    ax_idx += 1

    for index, name in enumerate(SENSOR_COLUMNS, start=1):
        sensor_axis.plot(times, sensors[name], label='センサー{}'.format(index))
    sensor_axis.set_ylabel('センサー値')
    sensor_axis.grid(True)
    sensor_axis.legend(title=' {}'.format(csv_path.name), loc='best')

    motor_axis.plot(times, motor_right, color='tab:blue', label='右モーター')
    motor_axis.plot(times, motor_left, color='tab:orange', label='左モーター')
    motor_axis.set_ylabel('モーター指令値')
    motor_axis.grid(True)
    motor_axis.legend(loc='best')

    if has_error:
        err_axis = axes[ax_idx]
        ax_idx += 1
        err_axis.axhline(0.0, color='gray', linestyle='--', linewidth=1)
        err_axis.plot(times, extras['error'], color='tab:green', label='偏差 error (黒重心)')
        err_axis.set_ylabel('ライン偏差')
        err_axis.grid(True)
        err_axis.legend(loc='best')

    if has_rpm:
        rpm_axis = axes[ax_idx]
        ax_idx += 1
        rpm_axis.plot(times, extras['rpm_right'], color='tab:blue', label='右実測 [rpm]')
        rpm_axis.plot(times, extras['rpm_left'], color='tab:orange', label='左実測 [rpm]')
        rpm_axis.set_ylabel('回転数 [rpm]')
        rpm_axis.grid(True)
        rpm_axis.legend(loc='best')

    axes[-1].set_xlabel('時間 [s]')
    figure.tight_layout()
    figure.savefig(output_path, dpi=150)
    plt.close(figure)
    return output_path


def main():
    configure_japanese_font()
    parser = argparse.ArgumentParser(
        description='ライントレーサの走行CSVからセンサー値とモーター指令値を描画します'
    )
    parser.add_argument('csv_file', type=Path, help='走行CSVファイル')
    parser.add_argument(
        '-o',
        '--output',
        type=Path,
        help='出力PNGファイル（省略時はCSVと同じ場所に保存）',
    )
    args = parser.parse_args()

    csv_path = args.csv_file
    if not csv_path.is_file():
        parser.error('CSVファイルが見つかりません: {}'.format(csv_path))

    try:
        output_path = plot_run_csv(csv_path, output_path=args.output)
    except (OSError, ValueError) as error:
        parser.error('CSVを読み込めません: {}'.format(error))

    print('{} にグラフを保存しました'.format(output_path))


if __name__ == '__main__':
    main()
