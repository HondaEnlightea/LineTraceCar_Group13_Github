#!/usr/bin/python3
# coding: UTF-8
"""
車体キャリブレーション統合・読み込み・補正モジュール

モータ特性試験（motor_char_*_calibration.json / *_summary.csv）と
フォトリフレクタ特性試験（sensor_char_*_calibration.json / *_summary.csv）を統合し、
走行プログラムへ適用できる係数を生成・保持します。

標準ライブラリのみで動作し、Raspberry Pi Zero 2 W と Windows PC の両方で利用できます。
"""

import argparse
import csv
import json
import math
import statistics
import time
from datetime import datetime
from pathlib import Path


NUM_CHANNELS = 4
DEFAULT_CHANNEL_LABELS = (
    'ch0(左外)',
    'ch1(左内)',
    'ch2(右内)',
    'ch3(右外)',
)


def _clamp(value, low, high):
    return max(low, min(high, value))


def _opt_float(val):
    if val is None or val == '':
        return None
    return float(val)


def _mean_or_none(values):
    valid = [v for v in values if v is not None]
    return statistics.fmean(valid) if valid else None


def _compute_scale_factors(rpm_left, rpm_right):
    if rpm_left <= 0.0 or rpm_right <= 0.0:
        return 1.0, 1.0
    if rpm_left >= rpm_right:
        return rpm_right / rpm_left, 1.0
    return 1.0, rpm_left / rpm_right


def _find_crossing_time(t_start, samples, value_index, target_rpm):
    if target_rpm <= 0.0 or not samples:
        return None
    prev_t = t_start
    prev_rpm = 0.0
    for sample in samples:
        t = sample[0]
        rpm = sample[value_index]
        if rpm >= target_rpm:
            if t <= prev_t or rpm <= prev_rpm:
                return max(0.0, t - t_start)
            frac = (target_rpm - prev_rpm) / (rpm - prev_rpm)
            t_cross = prev_t + frac * (t - prev_t)
            return max(0.0, t_cross - t_start)
        prev_t = t
        prev_rpm = rpm
    return None


def _read_dict_csv(csv_path):
    with Path(csv_path).open('r', newline='', encoding='utf-8-sig') as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)
    if not rows:
        raise ValueError('CSV にデータ行がありません: {}'.format(csv_path))
    return rows


def _estimate_rise_from_raw_csv(raw_csv_path, target_step_indices, steady_map):
    """従来の *_summary.csv しかない場合に隣接 *_raw.csv から立ち上がり指標を推定する。"""
    raw_path = Path(raw_csv_path)
    if not raw_path.is_file() or not target_step_indices:
        return {}

    grouped = {idx: [] for idx in target_step_indices}
    with raw_path.open('r', newline='', encoding='utf-8-sig') as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            step_idx = int(float(row['step_index']))
            if step_idx not in grouped:
                continue
            phase = row.get('phase', '')
            if phase not in ('settle', 'steady'):
                continue
            grouped[step_idx].append((
                float(row['time_s']),
                float(row['rpm_left']),
                float(row['rpm_right']),
                int(float(row.get('edges_left', 0) or 0)),
                int(float(row.get('edges_right', 0) or 0)),
            ))

    results = {}
    for step_idx, samples in grouped.items():
        if not samples:
            continue
        samples.sort(key=lambda item: item[0])
        t0 = samples[0][0]
        steady_l, steady_r = steady_map.get(step_idx, (0.0, 0.0))

        dead_l = None
        dead_r = None
        for t, rpm_l, rpm_r, ed_l, ed_r in samples:
            if dead_l is None and (ed_l > 0 or rpm_l > 0.0):
                dead_l = max(0.0, t - t0)
            if dead_r is None and (ed_r > 0 or rpm_r > 0.0):
                dead_r = max(0.0, t - t0)
            if dead_l is not None and dead_r is not None:
                break

        t63_l = _find_crossing_time(t0, samples, 1, 0.632 * steady_l) if steady_l >= 1.0 else None
        t63_r = _find_crossing_time(t0, samples, 2, 0.632 * steady_r) if steady_r >= 1.0 else None
        t90_l = _find_crossing_time(t0, samples, 1, 0.90 * steady_l) if steady_l >= 1.0 else None
        t90_r = _find_crossing_time(t0, samples, 2, 0.90 * steady_r) if steady_r >= 1.0 else None

        results[step_idx] = {
            'dead_time_left_s': dead_l,
            'dead_time_right_s': dead_r,
            't63_left_s': t63_l,
            't63_right_s': t63_r,
            't90_left_s': t90_l,
            't90_right_s': t90_r,
        }
    return results


def _load_sensor_section(sensor_path, bounds_mode='mean'):
    """sensor_char_*_calibration.json または *_summary.csv から4ch上下限を読み込む。"""
    if bounds_mode not in ('mean', 'minmax'):
        raise ValueError('sensor_bounds は "mean" または "minmax" を指定してください: {}'.format(bounds_mode))

    path = Path(sensor_path)
    if not path.is_file():
        raise FileNotFoundError('センサキャリブレーションファイルが見つかりません: {}'.format(path))

    channels_out = []
    if path.suffix.lower() == '.json':
        data = json.loads(path.read_text(encoding='utf-8'))
        if 'sensor' in data and isinstance(data['sensor'], dict) and 'channels' in data['sensor']:
            raw_channels = data['sensor']['channels']
        elif 'channels' in data:
            raw_channels = data['channels']
        else:
            raise ValueError('センサ JSON の形式が不正です: {}'.format(path))

        for ch in range(NUM_CHANNELS):
            entry = raw_channels[str(ch)] if isinstance(raw_channels, dict) else raw_channels[ch]
            w_mean = float(entry['white_mean'])
            b_mean = float(entry['black_mean'])
            w_min = float(entry.get('white_min', w_mean))
            w_max = float(entry.get('white_max', w_mean))
            b_min = float(entry.get('black_min', b_mean))
            b_max = float(entry.get('black_max', b_mean))
            if bounds_mode == 'minmax':
                white_val = w_max if w_mean >= b_mean else w_min
                black_val = b_min if w_mean >= b_mean else b_max
            else:
                white_val = w_mean
                black_val = b_mean
            channels_out.append({
                'channel': ch,
                'position_label': entry.get('position_label', DEFAULT_CHANNEL_LABELS[ch]),
                'white': white_val,
                'black': black_val,
                'white_mean': w_mean,
                'black_mean': b_mean,
                'white_min': w_min,
                'white_max': w_max,
                'black_min': b_min,
                'black_max': b_max,
                'midpoint': float(entry.get('midpoint', (white_val + black_val) / 2.0)),
                'contrast': abs(white_val - black_val),
                'ambient_mean': _opt_float(entry.get('ambient_mean')),
            })
    else:
        rows = _read_dict_csv(path)
        by_ch = {int(float(r['channel'])): r for r in rows}
        for ch in range(NUM_CHANNELS):
            if ch not in by_ch:
                raise ValueError('センサ CSV に channel={} がありません: {}'.format(ch, path))
            r = by_ch[ch]
            w_mean = float(r['white_mean'])
            b_mean = float(r['black_mean'])
            w_min = float(r['white_min']) if 'white_min' in r and r['white_min'] != '' else w_mean
            w_max = float(r['white_max']) if 'white_max' in r and r['white_max'] != '' else w_mean
            b_min = float(r['black_min']) if 'black_min' in r and r['black_min'] != '' else b_mean
            b_max = float(r['black_max']) if 'black_max' in r and r['black_max'] != '' else b_mean
            if bounds_mode == 'minmax':
                white_val = w_max if w_mean >= b_mean else w_min
                black_val = b_min if w_mean >= b_mean else b_max
            else:
                white_val = w_mean
                black_val = b_mean
            channels_out.append({
                'channel': ch,
                'position_label': r.get('position_label', DEFAULT_CHANNEL_LABELS[ch]),
                'white': white_val,
                'black': black_val,
                'white_mean': w_mean,
                'black_mean': b_mean,
                'white_min': w_min,
                'white_max': w_max,
                'black_min': b_min,
                'black_max': b_max,
                'midpoint': (white_val + black_val) / 2.0,
                'contrast': abs(white_val - black_val),
                'ambient_mean': _opt_float(r.get('ambient_mean')),
            })

    return channels_out


def _normalize_motor_steps_from_csv(csv_path):
    rows = _read_dict_csv(csv_path)
    steps = []
    steady_map = {}
    need_raw_indices = []
    for r in rows:
        step_idx = int(float(r['step_index']))
        rpm_l = float(r['rpm_left_count'])
        rpm_r = float(r['rpm_right_count'])
        steady_map[step_idx] = (rpm_l, rpm_r)
        step = {
            'step_index': step_idx,
            'motor_command': float(r['motor_command']),
            'condition': r.get('condition', ''),
            'rpm_left_count': rpm_l,
            'rpm_right_count': rpm_r,
            'pwm_scale_left': float(r['pwm_scale_left']) if r.get('pwm_scale_left') else 1.0,
            'pwm_scale_right': float(r['pwm_scale_right']) if r.get('pwm_scale_right') else 1.0,
            'dead_time_left_s': _opt_float(r.get('dead_time_left_s')),
            'dead_time_right_s': _opt_float(r.get('dead_time_right_s')),
            't63_left_s': _opt_float(r.get('t63_left_s')),
            't63_right_s': _opt_float(r.get('t63_right_s')),
            't90_left_s': _opt_float(r.get('t90_left_s')),
            't90_right_s': _opt_float(r.get('t90_right_s')),
        }
        if step['t63_left_s'] is None and step['t63_right_s'] is None:
            need_raw_indices.append(step_idx)
        steps.append(step)

    if need_raw_indices and csv_path.name.endswith('_summary.csv'):
        raw_candidate = csv_path.with_name(csv_path.name[:-len('_summary.csv')] + '_raw.csv')
        estimated = _estimate_rise_from_raw_csv(raw_candidate, need_raw_indices, steady_map)
        for step in steps:
            est = estimated.get(step['step_index'])
            if est:
                for key, val in est.items():
                    if step.get(key) is None:
                        step[key] = val

    return steps


def _summarize_motor_steps(steps, motor_pwm=None):
    if not steps:
        raise ValueError('モータ計測ステップが空です')

    deadband_l_cmds = [
        s['motor_command'] for s in steps
        if s['motor_command'] > 0.0 and s['rpm_left_count'] < 1.0
    ]
    deadband_r_cmds = [
        s['motor_command'] for s in steps
        if s['motor_command'] > 0.0 and s['rpm_right_count'] < 1.0
    ]
    deadband_l = max(deadband_l_cmds) if deadband_l_cmds else 0.0
    deadband_r = max(deadband_r_cmds) if deadband_r_cmds else 0.0

    active_fwd = [
        s for s in steps
        if s['motor_command'] > 0.0
        and s['rpm_left_count'] >= 1.0
        and s['rpm_right_count'] >= 1.0
    ]

    if motor_pwm is not None:
        target_rows = [
            s for s in steps if abs(s['motor_command'] - float(motor_pwm)) < 1e-3
        ]
        if not target_rows:
            raise ValueError('指定された PWM={:.2f} のステップが見つかりません'.format(motor_pwm))
        ref_rows = [
            s for s in target_rows
            if s['rpm_left_count'] >= 1.0 and s['rpm_right_count'] >= 1.0
        ]
        if not ref_rows:
            raise ValueError('指定された PWM={:.2f} は停止状態（< 1.0 rpm）です'.format(motor_pwm))
        working_rows = ref_rows
    else:
        working_rows = [s for s in active_fwd if s['motor_command'] >= 0.30] or active_fwd
        if active_fwd:
            max_cmd = max(s['motor_command'] for s in active_fwd)
            ref_rows = [s for s in active_fwd if abs(s['motor_command'] - max_cmd) < 1e-6]
        else:
            ref_rows = []

    if working_rows:
        sum_l = sum(s['rpm_left_count'] for s in working_rows)
        sum_r = sum(s['rpm_right_count'] for s in working_rows)
        scale_l, scale_r = _compute_scale_factors(sum_l, sum_r)
    else:
        scale_l, scale_r = 1.0, 1.0

    metrics = {}
    startup_boost_l = 0.0
    startup_boost_r = 0.0
    startup_boost_duration_s = 0.0

    if ref_rows:
        rpm_l_avg = statistics.fmean(s['rpm_left_count'] for s in ref_rows)
        rpm_r_avg = statistics.fmean(s['rpm_right_count'] for s in ref_rows)
        dead_l = _mean_or_none([s.get('dead_time_left_s') for s in ref_rows])
        dead_r = _mean_or_none([s.get('dead_time_right_s') for s in ref_rows])
        t63_l = _mean_or_none([s.get('t63_left_s') for s in ref_rows])
        t63_r = _mean_or_none([s.get('t63_right_s') for s in ref_rows])
        t90_l = _mean_or_none([s.get('t90_left_s') for s in ref_rows])
        t90_r = _mean_or_none([s.get('t90_right_s') for s in ref_rows])

        metrics = {
            'reference_pwm': ref_rows[0]['motor_command'],
            'steady_rpm_left': rpm_l_avg,
            'steady_rpm_right': rpm_r_avg,
            'dead_time_left_s': dead_l,
            'dead_time_right_s': dead_r,
            't63_left_s': t63_l,
            't63_right_s': t63_r,
            't90_left_s': t90_l,
            't90_right_s': t90_r,
        }

        delta_rise = (t63_r - t63_l) if (t63_l is not None and t63_r is not None) else None
        if delta_rise is None and t90_l is not None and t90_r is not None:
            delta_rise = t90_r - t90_l
        if delta_rise is not None and abs(delta_rise) >= 0.03:
            boost = round(min(0.15, abs(delta_rise) * 0.5), 4)
            duration = round(min(0.25, abs(delta_rise)), 4)
            startup_boost_duration_s = duration
            if delta_rise > 0.0:
                startup_boost_r = boost
            else:
                startup_boost_l = boost

    return {
        'pwm_scale_left': scale_l,
        'pwm_scale_right': scale_r,
        'deadband_left': deadband_l,
        'deadband_right': deadband_r,
        'startup_boost_left': startup_boost_l,
        'startup_boost_right': startup_boost_r,
        'startup_boost_duration_s': startup_boost_duration_s,
        'metrics': metrics,
    }


def _load_motor_section(motor_path, motor_pwm=None):
    """motor_char_*_calibration.json または *_summary.csv からモータ係数を読み込む。"""
    path = Path(motor_path)
    if not path.is_file():
        raise FileNotFoundError('モータキャリブレーションファイルが見つかりません: {}'.format(path))

    if path.suffix.lower() == '.json':
        data = json.loads(path.read_text(encoding='utf-8'))
        if 'motor' in data and isinstance(data['motor'], dict) and 'pwm_scale_left' in data['motor']:
            motor_sec = dict(data['motor'])
            if motor_pwm is not None:
                raise ValueError('統合 JSON に対して --motor-pwm は指定できません（元の summary CSV または motor calibration JSON を指定してください）')
            return motor_sec
        if 'summary' in data and 'steps' in data:
            if motor_pwm is not None:
                return _summarize_motor_steps(data['steps'], motor_pwm=motor_pwm)
            summary = data['summary']
            fs = summary.get('full_speed_step') or {}
            metrics = {}
            if fs:
                metrics = {
                    'reference_pwm': fs.get('motor_command'),
                    'steady_rpm_left': fs.get('rpm_left_count'),
                    'steady_rpm_right': fs.get('rpm_right_count'),
                    'dead_time_left_s': fs.get('dead_time_left_s'),
                    'dead_time_right_s': fs.get('dead_time_right_s'),
                    't63_left_s': fs.get('t63_left_s'),
                    't63_right_s': fs.get('t63_right_s'),
                    't90_left_s': fs.get('t90_left_s'),
                    't90_right_s': fs.get('t90_right_s'),
                }
            return {
                'pwm_scale_left': float(summary['recommended_pwm_scale_left']),
                'pwm_scale_right': float(summary['recommended_pwm_scale_right']),
                'deadband_left': float(summary.get('deadband_left', 0.0)),
                'deadband_right': float(summary.get('deadband_right', 0.0)),
                'startup_boost_left': float(summary.get('startup_boost_left', 0.0)),
                'startup_boost_right': float(summary.get('startup_boost_right', 0.0)),
                'startup_boost_duration_s': float(summary.get('startup_boost_duration_s', 0.0)),
                'metrics': metrics,
            }
        raise ValueError('モータ JSON の形式が不正です: {}'.format(path))

    steps = _normalize_motor_steps_from_csv(path)
    return _summarize_motor_steps(steps, motor_pwm=motor_pwm)


class VehicleCalibration:
    """走行プログラムへ適用するセンサ・モータ統合キャリブレーション。"""

    def __init__(
        self,
        *,
        sensor_channels=None,
        sensor_bounds_mode='mean',
        clamp_sensor=True,
        pwm_scale_left=1.0,
        pwm_scale_right=1.0,
        deadband_left=0.0,
        deadband_right=0.0,
        startup_boost_left=0.0,
        startup_boost_right=0.0,
        startup_boost_duration_s=0.0,
        motor_metrics=None,
        sources=None,
    ):
        if sensor_channels is not None and len(sensor_channels) != NUM_CHANNELS:
            raise ValueError('sensor_channels は 4 要素である必要があります')
        self.sensor_channels = sensor_channels
        self.sensor_bounds_mode = sensor_bounds_mode
        self.clamp_sensor = bool(clamp_sensor)
        self.pwm_scale_left = float(pwm_scale_left)
        self.pwm_scale_right = float(pwm_scale_right)
        self.deadband_left = float(deadband_left)
        self.deadband_right = float(deadband_right)
        self.startup_boost_left = float(startup_boost_left)
        self.startup_boost_right = float(startup_boost_right)
        self.startup_boost_duration_s = float(startup_boost_duration_s)
        self.motor_metrics = dict(motor_metrics or {})
        self.sources = dict(sources or {})

        self._moving_left = False
        self._moving_right = False
        self._start_time_left = None
        self._start_time_right = None

    @classmethod
    def identity(cls):
        """補正なし（パススルー）の既定キャリブレーションを返す。"""
        return cls()

    @classmethod
    def from_dict(cls, data):
        """統合 JSON または単体（センサ／モータ）JSON の辞書から構築する。"""
        if 'sensor' in data or 'motor' in data:
            sensor_sec = data.get('sensor') or {}
            motor_sec = data.get('motor') or {}
            sensor_channels = sensor_sec.get('channels')
            return cls(
                sensor_channels=sensor_channels,
                sensor_bounds_mode=sensor_sec.get('bounds_mode', 'mean'),
                clamp_sensor=sensor_sec.get('clamp', True),
                pwm_scale_left=motor_sec.get('pwm_scale_left', 1.0),
                pwm_scale_right=motor_sec.get('pwm_scale_right', 1.0),
                deadband_left=motor_sec.get('deadband_left', 0.0),
                deadband_right=motor_sec.get('deadband_right', 0.0),
                startup_boost_left=motor_sec.get('startup_boost_left', 0.0),
                startup_boost_right=motor_sec.get('startup_boost_right', 0.0),
                startup_boost_duration_s=motor_sec.get('startup_boost_duration_s', 0.0),
                motor_metrics=motor_sec.get('metrics'),
                sources=(data.get('metadata') or {}).get('sources'),
            )

        if 'channels' in data:
            raw_ch = data['channels']
            channels_out = []
            for ch in range(NUM_CHANNELS):
                entry = raw_ch[str(ch)] if isinstance(raw_ch, dict) else raw_ch[ch]
                w_val = float(entry['white_mean'])
                b_val = float(entry['black_mean'])
                channels_out.append({
                    'channel': ch,
                    'position_label': entry.get('position_label', DEFAULT_CHANNEL_LABELS[ch]),
                    'white': w_val,
                    'black': b_val,
                    'white_mean': w_val,
                    'black_mean': b_val,
                    'white_min': float(entry.get('white_min', w_val)),
                    'white_max': float(entry.get('white_max', w_val)),
                    'black_min': float(entry.get('black_min', b_val)),
                    'black_max': float(entry.get('black_max', b_val)),
                    'midpoint': float(entry.get('midpoint', (w_val + b_val) / 2.0)),
                    'contrast': abs(w_val - b_val),
                    'ambient_mean': _opt_float(entry.get('ambient_mean')),
                })
            return cls(sensor_channels=channels_out)

        if 'summary' in data and 'steps' in data:
            summary = data['summary']
            fs = summary.get('full_speed_step') or {}
            return cls(
                pwm_scale_left=summary.get('recommended_pwm_scale_left', 1.0),
                pwm_scale_right=summary.get('recommended_pwm_scale_right', 1.0),
                deadband_left=summary.get('deadband_left', 0.0),
                deadband_right=summary.get('deadband_right', 0.0),
                startup_boost_left=summary.get('startup_boost_left', 0.0),
                startup_boost_right=summary.get('startup_boost_right', 0.0),
                startup_boost_duration_s=summary.get('startup_boost_duration_s', 0.0),
                motor_metrics={
                    'reference_pwm': fs.get('motor_command'),
                    'steady_rpm_left': fs.get('rpm_left_count'),
                    'steady_rpm_right': fs.get('rpm_right_count'),
                    'dead_time_left_s': fs.get('dead_time_left_s'),
                    'dead_time_right_s': fs.get('dead_time_right_s'),
                    't63_left_s': fs.get('t63_left_s'),
                    't63_right_s': fs.get('t63_right_s'),
                    't90_left_s': fs.get('t90_left_s'),
                    't90_right_s': fs.get('t90_right_s'),
                } if fs else {},
            )

        raise ValueError('キャリブレーション JSON の形式を判別できません')

    @classmethod
    def from_json(cls, path):
        """JSON ファイルから VehicleCalibration を読み込む。"""
        p = Path(path)
        if not p.is_file():
            raise FileNotFoundError('キャリブレーション JSON が見つかりません: {}'.format(p))
        data = json.loads(p.read_text(encoding='utf-8'))
        cal = cls.from_dict(data)
        if not cal.sources:
            cal.sources = {'calibration_json': str(p)}
        return cal

    def to_dict(self):
        """統合 JSON 用の辞書を返す。"""
        return {
            'metadata': {
                'created_at': datetime.now().isoformat(timespec='seconds'),
                'schema_version': 1,
                'sources': self.sources,
            },
            'sensor': {
                'enabled': self.sensor_channels is not None,
                'bounds_mode': self.sensor_bounds_mode,
                'clamp': self.clamp_sensor,
                'normalization_formula': '(raw - black) / (white - black)  [0=black, 1=white]',
                'channels': self.sensor_channels,
            },
            'motor': {
                'pwm_scale_left': self.pwm_scale_left,
                'pwm_scale_right': self.pwm_scale_right,
                'deadband_left': self.deadband_left,
                'deadband_right': self.deadband_right,
                'startup_boost_left': self.startup_boost_left,
                'startup_boost_right': self.startup_boost_right,
                'startup_boost_duration_s': self.startup_boost_duration_s,
                'metrics': self.motor_metrics,
            },
        }

    def save_json(self, path):
        """統合キャリブレーションを JSON ファイルへ保存する。"""
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(
            json.dumps(self.to_dict(), ensure_ascii=False, indent=2) + '\n',
            encoding='utf-8',
        )
        return out_path

    def reset_motor_state(self):
        """立ち上がりブーストの経過状態（停止中リセット）を初期化する。"""
        self._moving_left = False
        self._moving_right = False
        self._start_time_left = None
        self._start_time_right = None

    def max_common_rpm(self, default=215.0):
        """左右で共通に達成できる最大基準回転数 [rpm] を返す。"""
        rpm_l = self.motor_metrics.get('steady_rpm_left')
        rpm_r = self.motor_metrics.get('steady_rpm_right')
        ref_pwm = self.motor_metrics.get('reference_pwm') or 1.0
        if rpm_l and rpm_r and rpm_l > 1.0 and rpm_r > 1.0 and ref_pwm > 0.0:
            return min(float(rpm_l), float(rpm_r)) / float(ref_pwm)
        return float(default)

    def normalize_sensors(self, raw_values):
        """4ch 生値から [0=黒, 1=白] へ正規化したリストを返す。"""
        if len(raw_values) != NUM_CHANNELS:
            raise ValueError('4ch 分のセンサ値が必要です (受信: {})'.format(len(raw_values)))
        if self.sensor_channels is None:
            return [float(v) for v in raw_values]

        normed = []
        for raw, ch_info in zip(raw_values, self.sensor_channels):
            val = float(raw)
            white = float(ch_info['white'])
            black = float(ch_info['black'])
            denom = white - black
            if abs(denom) > 1e-6:
                n = (val - black) / denom
            else:
                n = val
            if self.clamp_sensor:
                n = _clamp(n, 0.0, 1.0)
            normed.append(n)
        return normed

    def _compensate_wheel(self, cmd, scale, deadband, boost, was_moving, start_t, now):
        cmd_f = float(cmd)
        if abs(cmd_f) < 1e-6:
            return 0.0, False, None

        u = cmd_f * scale
        if deadband > 0.0:
            u = math.copysign(deadband + (1.0 - deadband) * abs(u), u)

        if not was_moving:
            was_moving = True
            start_t = now

        if (
            self.startup_boost_duration_s > 0.0
            and boost > 0.0
            and start_t is not None
            and (now - start_t) < self.startup_boost_duration_s
        ):
            u += math.copysign(boost, u)

        return _clamp(u, -1.0, 1.0), was_moving, start_t

    def compensate_motors(self, left_cmd, right_cmd, now=None):
        """左右指令値へスケール・不感帯・立ち上がりブースト補正を適用して返す。"""
        t_now = time.monotonic() if now is None else float(now)
        left_out, self._moving_left, self._start_time_left = self._compensate_wheel(
            left_cmd,
            self.pwm_scale_left,
            self.deadband_left,
            self.startup_boost_left,
            self._moving_left,
            self._start_time_left,
            t_now,
        )
        right_out, self._moving_right, self._start_time_right = self._compensate_wheel(
            right_cmd,
            self.pwm_scale_right,
            self.deadband_right,
            self.startup_boost_right,
            self._moving_right,
            self._start_time_right,
            t_now,
        )
        return left_out, right_out

    def summary_text(self):
        """設定済み係数の確認用テキストを返す。"""
        lines = ['=== 車体キャリブレーション係数 ===']
        if self.sensor_channels is not None:
            lines.append('センサ正規化 ({}, clamp={}):'.format(self.sensor_bounds_mode, self.clamp_sensor))
            for ch in self.sensor_channels:
                lines.append(
                    '  {}: black={:.4f}, white={:.4f}, contrast={:.4f}'.format(
                        ch['position_label'], ch['black'], ch['white'], ch['contrast']
                    )
                )
        else:
            lines.append('センサ正規化: 無効（生値パススルー）')

        lines.append(
            'モータ補正: scale=(L:{:.4f}, R:{:.4f}), deadband=(L:{:.3f}, R:{:.3f}), '
            'startup_boost=(L:{:.3f}, R:{:.3f}, dur={:.3f}s)'.format(
                self.pwm_scale_left,
                self.pwm_scale_right,
                self.deadband_left,
                self.deadband_right,
                self.startup_boost_left,
                self.startup_boost_right,
                self.startup_boost_duration_s,
            )
        )
        if self.motor_metrics:
            lines.append(
                '参考モータ計測 (PWM={}): steady=(L:{}, R:{}) rpm, t63=(L:{}, R:{}) s'.format(
                    self.motor_metrics.get('reference_pwm'),
                    self.motor_metrics.get('steady_rpm_left'),
                    self.motor_metrics.get('steady_rpm_right'),
                    self.motor_metrics.get('t63_left_s'),
                    self.motor_metrics.get('t63_right_s'),
                )
            )
        return '\n'.join(lines)


def build_vehicle_calibration(
    motor_path=None,
    sensor_path=None,
    *,
    sensor_bounds='mean',
    motor_pwm=None,
    clamp_sensor=True,
):
    """モータおよび／またはセンサの試験結果から VehicleCalibration を構築する。"""
    if motor_path is None and sensor_path is None:
        raise ValueError('motor_path と sensor_path の少なくとも一方を指定してください')

    sensor_channels = None
    sources = {}
    if sensor_path is not None:
        sensor_channels = _load_sensor_section(sensor_path, bounds_mode=sensor_bounds)
        sources['sensor'] = str(sensor_path)

    motor_sec = {}
    if motor_path is not None:
        motor_sec = _load_motor_section(motor_path, motor_pwm=motor_pwm)
        sources['motor'] = str(motor_path)

    return VehicleCalibration(
        sensor_channels=sensor_channels,
        sensor_bounds_mode=sensor_bounds,
        clamp_sensor=clamp_sensor,
        pwm_scale_left=motor_sec.get('pwm_scale_left', 1.0),
        pwm_scale_right=motor_sec.get('pwm_scale_right', 1.0),
        deadband_left=motor_sec.get('deadband_left', 0.0),
        deadband_right=motor_sec.get('deadband_right', 0.0),
        startup_boost_left=motor_sec.get('startup_boost_left', 0.0),
        startup_boost_right=motor_sec.get('startup_boost_right', 0.0),
        startup_boost_duration_s=motor_sec.get('startup_boost_duration_s', 0.0),
        motor_metrics=motor_sec.get('metrics'),
        sources=sources,
    )


def build_parser():
    """CLI 引数パーサを作成する。"""
    parser = argparse.ArgumentParser(
        description='モータ・センサ特性試験の結果を統合し vehicle_calibration.json を生成します'
    )
    parser.add_argument(
        '--motor',
        type=Path,
        default=None,
        help='motor_char_*_calibration.json または motor_char_*_summary.csv',
    )
    parser.add_argument(
        '--sensor',
        type=Path,
        default=None,
        help='sensor_char_*_calibration.json または sensor_char_*_summary.csv',
    )
    parser.add_argument(
        '--sensor-bounds',
        choices=('mean', 'minmax'),
        default='mean',
        help='センサ上下限の選び方（mean: 平均値、minmax: 白最大/黒最小、既定: mean）',
    )
    parser.add_argument(
        '--motor-pwm',
        type=float,
        default=None,
        help='モータ補正係数の算出に使う特定 PWM ステップ（例: 1.0。省略時は自動総合）',
    )
    parser.add_argument(
        '--no-clamp',
        action='store_true',
        help='センサ正規化結果を [0, 1] にクリップしない',
    )
    parser.add_argument(
        '-o',
        '--output',
        type=Path,
        default=Path('vehicle_calibration.json'),
        help='出力統合 JSON パス（既定: vehicle_calibration.json）',
    )
    return parser


def main(argv=None):
    """メイン関数。"""
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.motor is None and args.sensor is None:
        parser.error('--motor と --sensor の少なくとも一方を指定してください')

    try:
        cal = build_vehicle_calibration(
            motor_path=args.motor,
            sensor_path=args.sensor,
            sensor_bounds=args.sensor_bounds,
            motor_pwm=args.motor_pwm,
            clamp_sensor=not args.no_clamp,
        )
        out_path = cal.save_json(args.output)
    except (OSError, ValueError, KeyError) as exc:
        parser.error('キャリブレーション統合に失敗しました: {}'.format(exc))

    print(cal.summary_text())
    print('\n保存先: {}'.format(out_path))


if __name__ == '__main__':
    main()
