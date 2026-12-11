# coding: UTF-8
"""
特性試験スクリプト（モータ回転数・フォトリフレクタ感度・描画）のユニットテスト
"""

import contextlib
import csv
import io
import json
import math
import subprocess
import sys
import tempfile
import threading
import unittest
import warnings
from pathlib import Path

from pi.characterization import (
    measure_motor_characteristics as motor_char,
    measure_sensor_characteristics as sensor_char,
)
from pi.driving import (
    calibration_profile,
    eiclab_line_follower_advanced as lf_adv,
    eiclab_line_follower_log as lf_log,
    line_follower_controller as lf_ctrl,
)
from pc import (
    plot_characteristics,
    plot_eiclab_line_follower_log,
    plot_font,
    plot_rotary_encoder,
)
import matplotlib.pyplot as plt


class FakeClock:
    """sleep 呼び出しに連動して決定的・高速に時刻を進める仮想クロック。"""

    def __init__(self, start=100.0):
        self.now = start

    def __call__(self):
        return self.now

    def advance(self, dt):
        self.now += dt


class FakePinDevice:
    """DigitalInputDevice の最小モック。"""

    def __init__(self, pin):
        self.pin = pin
        self.when_activated = None
        self.when_deactivated = None
        self.closed = False

    def trigger(self):
        if self.when_activated is not None:
            self.when_activated()

    def close(self):
        self.closed = True


class FakeRobot:
    """gpiozero.Robot のモック。"""

    def __init__(self):
        self.commands = []
        self.stopped = False
        self.closed = False
        self.current = (0.0, 0.0)

    @property
    def value(self):
        return self.current

    @value.setter
    def value(self, val):
        self.current = val
        self.commands.append(val)

    def stop(self):
        self.current = (0.0, 0.0)
        self.stopped = True

    def close(self):
        self.closed = True


class FakeEncoder:
    """ロボットの PWM 指令値に比例してエッジが進む仮想エンコーダ。"""

    def __init__(self, pin, rate_hz_per_pwm, clock, cpr=32):
        self.pin = pin
        self.rate_hz_per_pwm = rate_hz_per_pwm
        self.clock = clock
        self.cpr = cpr
        self.total_edges = 0
        self.rpm = 0.0
        self.closed = False
        self.reset_count = 0
        self.last_t = clock()
        self.robot = None

    def reset(self):
        self.total_edges = 0
        self.rpm = 0.0
        self.reset_count += 1
        self.last_t = self.clock()

    def snapshot(self):
        now = self.clock()
        dt = max(0.0, now - self.last_t)
        self.last_t = now
        cmd = abs(self.robot.current[0]) if self.robot is not None else 0.0
        if cmd > 0.0:
            edge_rate = cmd * self.rate_hz_per_pwm
            self.total_edges += int(round(edge_rate * dt))
            self.rpm = 60.0 * edge_rate / float(self.cpr)
        else:
            self.rpm = 0.0
        return self.total_edges, self.rpm

    def close(self):
        self.closed = True


class InterruptingEncoder(FakeEncoder):
    """2 回目の reset 時に KeyboardInterrupt を発生させるモック。"""

    def reset(self):
        super().reset()
        if self.reset_count >= 2:
            raise KeyboardInterrupt


class FirstOrderLagEncoder:
    """無駄時間 + 1次遅れで立ち上がる仮想エンコーダ。"""

    def __init__(self, pin, steady_hz_per_pwm, dead_time_s, tau_s, clock, cpr=32):
        self.pin = pin
        self.steady_hz_per_pwm = steady_hz_per_pwm
        self.dead_time_s = dead_time_s
        self.tau_s = tau_s
        self.clock = clock
        self.cpr = float(cpr)
        self.robot = None
        self.closed = False
        self.reset()

    def reset(self):
        self.total_edges = 0
        self.rpm = 0.0
        self.t_step = self.clock()
        self.last_t = self.t_step
        self._first_edge_t = None

    def first_edge_time(self):
        return self._first_edge_t

    def snapshot(self):
        now = self.clock()
        dt = max(0.0, now - self.last_t)
        self.last_t = now
        cmd = abs(self.robot.current[0]) if self.robot is not None else 0.0
        elapsed = now - self.t_step
        if cmd <= 0.0 or elapsed < self.dead_time_s:
            self.rpm = 0.0
        else:
            active_t = elapsed - self.dead_time_s
            frac = 1.0 - math.exp(-active_t / self.tau_s) if self.tau_s > 0.0 else 1.0
            hz = cmd * self.steady_hz_per_pwm * frac
            edges_now = int(round(hz * dt))
            if edges_now > 0 and self._first_edge_t is None:
                self._first_edge_t = self.t_step + self.dead_time_s
            self.total_edges += edges_now
            self.rpm = 60.0 * hz / self.cpr
        return self.total_edges, self.rpm

    def close(self):
        self.closed = True


class FakeADC:
    """MCP3004 のモック。"""

    def __init__(self, channel, provider):
        self.channel = channel
        self.provider = provider
        self.closed = False

    @property
    def value(self):
        return self.provider(self.channel)

    @property
    def raw_value(self):
        return int(round(self.value * 1023))

    def close(self):
        self.closed = True


class FakeLED:
    """gpiozero.LED の状態遷移記録用モック。"""

    def __init__(self, pin):
        self.pin = pin
        self.events = []
        self.closed = False

    def on(self):
        self.events.append('on')

    def off(self):
        self.events.append('off')

    def blink(self, **_kwargs):
        self.events.append('blink')

    def close(self):
        self.closed = True
        self.events.append('close')


class TestCharacterizationEncoder(unittest.TestCase):
    def test_edge_counting_glitch_filter_reset_and_timeout(self):
        clock = FakeClock(0.0)
        enc = motor_char.CharacterizationEncoder(
            17,
            cpr=32,
            edges_per_calc=4,
            timeout_s=0.5,
            min_edge_interval_s=0.001,
            clock=clock,
            device_cls=FakePinDevice,
        )
        try:
            # 最初のエッジで基準時刻が記録される
            enc._on_edge()
            edges, rpm = enc.snapshot()
            self.assertEqual(edges, 1)
            self.assertEqual(rpm, 0.0)

            # 0.0002 s 後のグリッチは無視されるべき
            clock.advance(0.0002)
            enc._on_edge()
            self.assertEqual(enc.snapshot()[0], 1)

            # 最初の有効エッジを t=0.01 s に合わせ、合計 dt = 0.04 s で 4 エッジ進める -> RPM = 60 * (4/0.04) / 32 = 187.5
            clock.advance(0.0098)
            enc._on_edge()
            for _ in range(3):
                clock.advance(0.01)
                enc._on_edge()

            edges, rpm = enc.snapshot()
            self.assertEqual(edges, 5)
            self.assertAlmostEqual(rpm, 187.5, places=3)

            # タイムアウト超過後は 0.0 rpm を返すがエッジ数は保持される
            clock.advance(0.6)
            edges_after_to, rpm_after_to = enc.snapshot()
            self.assertEqual(edges_after_to, 5)
            self.assertEqual(rpm_after_to, 0.0)

            # reset で全状態がクリアされる
            enc.reset()
            self.assertEqual(enc.snapshot(), (0, 0.0))
            self.assertIsNone(enc.first_edge_time())
        finally:
            enc.close()
        self.assertTrue(enc.dev.closed)

    def test_first_edge_time_tracked_and_cleared_on_reset(self):
        clock = FakeClock(10.0)
        enc = motor_char.CharacterizationEncoder(
            22,
            cpr=32,
            edges_per_calc=4,
            min_edge_interval_s=0.0,
            clock=clock,
            device_cls=FakePinDevice,
        )
        try:
            self.assertIsNone(enc.first_edge_time())
            clock.advance(0.12)
            enc._on_edge()
            self.assertAlmostEqual(enc.first_edge_time(), 10.12, places=6)
            clock.advance(0.05)
            enc._on_edge()
            self.assertAlmostEqual(enc.first_edge_time(), 10.12, places=6)
            enc.reset()
            self.assertIsNone(enc.first_edge_time())
        finally:
            enc.close()


class TestMotorCharacterization(unittest.TestCase):
    def test_up_down_and_reverse_sweep_produces_valid_csv_and_scales(self):
        clock = FakeClock(0.0)
        robot = FakeRobot()
        # 左: 160 Hz/PWM (=300 rpm at 1.0), 右: 192 Hz/PWM (=360 rpm at 1.0)
        enc_l = FakeEncoder(22, 160.0, clock)
        enc_r = FakeEncoder(17, 192.0, clock)
        enc_l.robot = robot
        enc_r.robot = robot

        def enc_factory(pin):
            return enc_l if pin == 22 else enc_r

        with tempfile.TemporaryDirectory() as tmpdir:
            res = motor_char.run_motor_test(
                pwms=[0.4, 0.8],
                up_down=True,
                include_reverse=True,
                settle_s=0.2,
                measure_s=0.5,
                rest_s=0.1,
                sample_interval_s=0.1,
                output_dir=tmpdir,
                yes=True,
                robot_factory=lambda: robot,
                encoder_factory=enc_factory,
                clock=clock,
                sleep_fn=clock.advance,
            )

            self.assertFalse(res['aborted'])
            self.assertTrue(robot.stopped)
            self.assertTrue(robot.closed)
            self.assertTrue(enc_l.closed)
            self.assertTrue(enc_r.closed)

            # [0.4, 0.8, 0.4, -0.4, -0.8, -0.4] の 6 ステップ
            self.assertEqual(len(res['summary_rows']), 6)
            cmds = [r['motor_command'] for r in res['summary_rows']]
            self.assertEqual(cmds, [0.4, 0.8, 0.4, -0.4, -0.8, -0.4])

            # サマリ CSV の数値検証（L=300*0.8=240 rpm, R=360*0.8=288 rpm -> 速い右側を落として scale=(1.0, 0.8333)）
            with res['summary_path'].open('r', encoding='utf-8') as f:
                summary_csv_rows = list(csv.DictReader(f))
            self.assertEqual(len(summary_csv_rows), 6)
            step2 = summary_csv_rows[1]
            self.assertAlmostEqual(float(step2['rpm_left_count']), 240.0, delta=15.0)
            self.assertAlmostEqual(float(step2['rpm_right_count']), 288.0, delta=15.0)
            self.assertAlmostEqual(float(step2['pwm_scale_left']), 1.0, places=3)
            self.assertLess(float(step2['pwm_scale_right']), 0.90)

            # raw CSV が既存の plot_rotary_encoder.read_measurements と互換であること
            times, raw_l, raw_r = plot_rotary_encoder.read_measurements(res['raw_path'])
            self.assertGreater(len(times), 10)
            self.assertEqual(len(raw_l), len(times))
            self.assertEqual(len(raw_r), len(times))

    def test_keyboard_interrupt_stops_and_closes_devices(self):
        clock = FakeClock(0.0)
        robot = FakeRobot()
        enc_l = InterruptingEncoder(22, 160.0, clock)
        enc_r = FakeEncoder(17, 160.0, clock)
        enc_l.robot = robot
        enc_r.robot = robot

        with tempfile.TemporaryDirectory() as tmpdir:
            res = motor_char.run_motor_test(
                pwms=[0.4, 0.8],
                settle_s=0.1,
                measure_s=0.3,
                rest_s=0.1,
                sample_interval_s=0.1,
                output_dir=tmpdir,
                yes=True,
                robot_factory=lambda: robot,
                encoder_factory=lambda pin: enc_l if pin == 22 else enc_r,
                clock=clock,
                sleep_fn=clock.advance,
            )

        self.assertTrue(res['aborted'])
        self.assertEqual(len(res['summary_rows']), 1)
        self.assertTrue(robot.stopped)
        self.assertTrue(robot.closed)
        self.assertTrue(enc_l.closed)
        self.assertTrue(enc_r.closed)

    def test_headless_start_delay_led_and_auto_poweroff(self):
        clock = FakeClock(0.0)
        robot = FakeRobot()
        enc_l = FakeEncoder(22, 160.0, clock)
        enc_r = FakeEncoder(17, 160.0, clock)
        enc_l.robot = robot
        enc_r.robot = robot

        leds = []
        poweroff_calls = []

        def led_factory(pin):
            led = FakeLED(pin)
            leds.append(led)
            return led

        with tempfile.TemporaryDirectory() as tmpdir:
            res = motor_char.run_motor_test(
                pwms=[0.4],
                settle_s=0.1,
                measure_s=0.2,
                rest_s=0.1,
                sample_interval_s=0.1,
                output_dir=tmpdir,
                yes=True,
                start_delay_s=0.5,
                led_pin=23,
                auto_poweroff=True,
                robot_factory=lambda: robot,
                encoder_factory=lambda pin: enc_l if pin == 22 else enc_r,
                led_factory=led_factory,
                poweroff_fn=lambda: poweroff_calls.append('poweroff'),
                clock=clock,
                sleep_fn=clock.advance,
            )

        self.assertFalse(res['aborted'])
        self.assertEqual(poweroff_calls, ['poweroff'])
        self.assertEqual(len(leds), 1)
        self.assertTrue(leds[0].closed)
        self.assertEqual(leds[0].events, ['blink', 'on', 'off', 'close'])
        self.assertGreaterEqual(clock(), 0.9)

    def test_auto_poweroff_skipped_when_aborted(self):
        clock = FakeClock(0.0)
        robot = FakeRobot()
        enc_l = InterruptingEncoder(22, 160.0, clock)
        enc_r = FakeEncoder(17, 160.0, clock)
        enc_l.robot = robot
        enc_r.robot = robot
        poweroff_calls = []

        with tempfile.TemporaryDirectory() as tmpdir:
            res = motor_char.run_motor_test(
                pwms=[0.4, 0.8],
                settle_s=0.1,
                measure_s=0.2,
                rest_s=0.1,
                sample_interval_s=0.1,
                output_dir=tmpdir,
                yes=True,
                auto_poweroff=True,
                robot_factory=lambda: robot,
                encoder_factory=lambda pin: enc_l if pin == 22 else enc_r,
                poweroff_fn=lambda: poweroff_calls.append('poweroff'),
                clock=clock,
                sleep_fn=clock.advance,
            )

        self.assertTrue(res['aborted'])
        self.assertEqual(poweroff_calls, [])

    def test_full_step_rise_metrics_and_motor_calibration_json(self):
        clock = FakeClock(0.0)
        robot = FakeRobot()
        # 左: 速く立ち上がり (dead=0.04s, tau=0.08s), 160Hz (=300rpm)
        # 右: 立ち上がり遅め (dead=0.08s, tau=0.18s), 192Hz (=360rpm)
        enc_l = FirstOrderLagEncoder(22, 160.0, dead_time_s=0.04, tau_s=0.08, clock=clock)
        enc_r = FirstOrderLagEncoder(17, 192.0, dead_time_s=0.08, tau_s=0.18, clock=clock)
        enc_l.robot = robot
        enc_r.robot = robot

        with tempfile.TemporaryDirectory() as tmpdir:
            res = motor_char.run_motor_test(
                pwms=[1.0],
                repeats=2,
                settle_s=1.0,
                measure_s=1.0,
                rest_s=0.2,
                sample_interval_s=0.02,
                output_dir=tmpdir,
                yes=True,
                robot_factory=lambda: robot,
                encoder_factory=lambda pin: enc_l if pin == 22 else enc_r,
                clock=clock,
                sleep_fn=clock.advance,
            )

            self.assertFalse(res['aborted'])
            self.assertEqual(len(res['summary_rows']), 2)
            self.assertTrue(res['calibration_path'].is_file())

            row0 = res['summary_rows'][0]
            self.assertAlmostEqual(row0['dead_time_left_s'], 0.04, places=2)
            self.assertAlmostEqual(row0['dead_time_right_s'], 0.08, places=2)
            self.assertLess(row0['t63_left_s'], row0['t63_right_s'])
            self.assertLess(row0['t90_left_s'], row0['t90_right_s'])
            self.assertGreater(row0['t63_diff_r_minus_l_s'], 0.05)

            cal_data = json.loads(res['calibration_path'].read_text(encoding='utf-8'))
            summary = cal_data['summary']
            self.assertAlmostEqual(summary['recommended_pwm_scale_left'], 1.0, places=3)
            self.assertLess(summary['recommended_pwm_scale_right'], 0.90)
            self.assertGreater(summary['startup_boost_right'], 0.0)
            self.assertEqual(summary['startup_boost_left'], 0.0)
            self.assertGreater(summary['startup_boost_duration_s'], 0.0)
            self.assertEqual(summary['full_speed_step']['repeats_averaged'], 2)

    def test_full_step_cli_preset_resolution(self):
        parser = motor_char.build_parser()
        args = parser.parse_args(['--full-step', '--repeats', '3'])
        pwms, sample_interval, edges_per_calc = motor_char.resolve_cli_args(parser, args)
        self.assertEqual(pwms, [1.0])
        self.assertAlmostEqual(sample_interval, 0.02, places=6)
        self.assertEqual(edges_per_calc, 2)

        default_args = parser.parse_args([])
        d_pwms, d_interval, d_edges = motor_char.resolve_cli_args(parser, default_args)
        self.assertEqual(d_pwms, list(motor_char.DEFAULT_PWMS))
        self.assertAlmostEqual(d_interval, 0.1, places=6)
        self.assertEqual(d_edges, 4)


class TestSensorCharacterization(unittest.TestCase):
    def test_static_each_mode_symmetry_and_warnings(self):
        clock = FakeClock(0.0)
        robot = FakeRobot()
        # 対話プロンプトの進行に応じて白/黒/外乱/ノイズ状態を模擬
        phase_values = [
            # 0: white
            [0.85, 0.84, 0.86, 0.85],
            # 1..4: black_ch0..ch3（ch3 が黒で下がり切らない非対称・低コントラスト設定）
            [0.15, 0.83, 0.85, 0.84],
            [0.84, 0.16, 0.85, 0.84],
            [0.85, 0.83, 0.18, 0.84],
            [0.84, 0.84, 0.85, 0.68],
            # 5: ambient
            [0.05, 0.05, 0.05, 0.05],
        ]
        state = {'idx': -1, 'noise_tick': 0}

        def prompt_handler(_msg):
            state['idx'] += 1
            return ''

        def value_provider(ch):
            idx = state['idx']
            if idx < len(phase_values):
                return phase_values[idx][ch]
            # motor noise step: motor_on の間に少しゆらぎを加える
            state['noise_tick'] += 1
            base = 0.85
            if robot.current[0] != 0.0:
                return base + (0.02 if state['noise_tick'] % 2 == 0 else -0.02)
            return base

        created_adcs = []

        def adc_factory(ch):
            dev = FakeADC(ch, value_provider)
            created_adcs.append(dev)
            return dev

        with tempfile.TemporaryDirectory() as tmpdir:
            res = sensor_char.run_static_test(
                samples=10,
                interval_s=0.05,
                black_mode='each',
                include_ambient=True,
                check_motor_noise=True,
                noise_pwm=0.5,
                output_dir=tmpdir,
                yes=False,
                adc_factory=adc_factory,
                robot_factory=lambda: robot,
                input_fn=prompt_handler,
                clock=clock,
                sleep_fn=clock.advance,
            )

            self.assertFalse(res['aborted'])
            self.assertTrue(all(d.closed for d in created_adcs))
            self.assertTrue(robot.stopped)
            self.assertTrue(robot.closed)
            self.assertEqual(len(res['channel_stats']), 4)

            # ch3 はコントラスト 0.17、ch0 は 0.70 なので外側非対称警告が出るはず
            joined_warnings = '\n'.join(res['warnings'])
            self.assertIn('左右非対称', joined_warnings)
            self.assertIsNotNone(res['motor_noise'])
            self.assertEqual(len(res['motor_noise']['channels']), 4)

            # calibration.json が有効に書き出されているか確認
            cal = json.loads(res['calibration_path'].read_text(encoding='utf-8'))
            self.assertAlmostEqual(cal['channels']['0']['white_mean'], 0.85, places=3)
            self.assertAlmostEqual(cal['channels']['0']['black_mean'], 0.15, places=3)
            self.assertAlmostEqual(cal['channels']['0']['ambient_mean'], 0.05, places=3)

    def test_static_all_mode_and_stuck_channel_warning(self):
        clock = FakeClock(0.0)
        # ch2 が 0.01 に張り付いた状態を模擬
        mode_map = {'step': -1}

        def value_provider(ch):
            if mode_map['step'] == 0:
                return [0.90, 0.88, 0.01, 0.89][ch]
            return [0.10, 0.12, 0.01, 0.11][ch]

        def next_prompt(_msg):
            mode_map['step'] += 1
            return ''

        with tempfile.TemporaryDirectory() as tmpdir:
            res = sensor_char.run_static_test(
                samples=6,
                interval_s=0.02,
                black_mode='all',
                output_dir=tmpdir,
                yes=False,
                adc_factory=lambda ch: FakeADC(ch, value_provider),
                input_fn=next_prompt,
                clock=clock,
                sleep_fn=clock.advance,
            )

        self.assertTrue(any('飽和/固着' in w for w in res['warnings']))

    def test_sweep_mode_writes_expected_samples(self):
        clock = FakeClock(0.0)
        created_adcs = []

        def adc_factory(ch):
            dev = FakeADC(ch, lambda c: 0.2 * (c + 1))
            created_adcs.append(dev)
            return dev

        with tempfile.TemporaryDirectory() as tmpdir:
            res = sensor_char.run_sweep_test(
                duration_s=0.25,
                interval_s=0.05,
                output_dir=tmpdir,
                adc_factory=adc_factory,
                clock=clock,
                sleep_fn=clock.advance,
            )

            self.assertFalse(res['aborted'])
            self.assertEqual(res['sample_count'], 5)
            self.assertTrue(all(d.closed for d in created_adcs))
            with res['csv_path'].open('r', encoding='utf-8') as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 5)
            self.assertAlmostEqual(float(rows[0]['s0']), 0.2, places=3)

    def test_headless_static_step_wait_led_and_auto_poweroff(self):
        clock = FakeClock(0.0)
        leds = []
        poweroff_calls = []

        def fail_if_prompted(_msg):
            raise AssertionError('yes=True なのに input_fn が呼ばれました')

        def led_factory(pin):
            led = FakeLED(pin)
            leds.append(led)
            return led

        with tempfile.TemporaryDirectory() as tmpdir:
            res = sensor_char.run_static_test(
                samples=3,
                interval_s=0.05,
                black_mode='each',
                output_dir=tmpdir,
                yes=True,
                start_delay_s=0.5,
                step_wait_s=0.5,
                led_pin=23,
                auto_poweroff=True,
                adc_factory=lambda ch: FakeADC(ch, lambda c: 0.8 if clock() < 0.7 else 0.2),
                led_factory=led_factory,
                poweroff_fn=lambda: poweroff_calls.append('poweroff'),
                input_fn=fail_if_prompted,
                clock=clock,
                sleep_fn=clock.advance,
            )

        self.assertFalse(res['aborted'])
        self.assertEqual(poweroff_calls, ['poweroff'])
        self.assertEqual(len(leds), 1)
        self.assertTrue(leds[0].closed)
        # 1回(white前) + 4回(black_ch0..3前) の blink -> on が交互に入る
        self.assertEqual(leds[0].events.count('blink'), 5)
        self.assertEqual(leds[0].events.count('on'), 5)
        self.assertEqual(leds[0].events[-2:], ['off', 'close'])

    def test_sweep_headless_start_delay_and_auto_poweroff(self):
        clock = FakeClock(0.0)
        leds = []
        poweroff_calls = []

        def led_factory(pin):
            led = FakeLED(pin)
            leds.append(led)
            return led

        with tempfile.TemporaryDirectory() as tmpdir:
            res = sensor_char.run_sweep_test(
                duration_s=0.2,
                interval_s=0.05,
                output_dir=tmpdir,
                start_delay_s=0.5,
                led_pin=23,
                auto_poweroff=True,
                adc_factory=lambda ch: FakeADC(ch, lambda c: 0.4),
                led_factory=led_factory,
                poweroff_fn=lambda: poweroff_calls.append('poweroff'),
                clock=clock,
                sleep_fn=clock.advance,
            )

        self.assertFalse(res['aborted'])
        self.assertEqual(res['sample_count'], 4)
        self.assertEqual(poweroff_calls, ['poweroff'])
        self.assertEqual(leds[0].events, ['blink', 'on', 'off', 'close'])


class TestPlotCharacteristics(unittest.TestCase):
    def test_plots_generated_for_motor_and_sensor_outputs(self):
        clock = FakeClock(0.0)
        robot = FakeRobot()
        enc_l = FakeEncoder(22, 160.0, clock)
        enc_r = FakeEncoder(17, 180.0, clock)
        enc_l.robot = robot
        enc_r.robot = robot

        with tempfile.TemporaryDirectory() as tmpdir:
            motor_res = motor_char.run_motor_test(
                pwms=[0.3, 0.6],
                settle_s=0.1,
                measure_s=0.3,
                rest_s=0.1,
                sample_interval_s=0.1,
                output_dir=tmpdir,
                yes=True,
                robot_factory=lambda: robot,
                encoder_factory=lambda pin: enc_l if pin == 22 else enc_r,
                clock=clock,
                sleep_fn=clock.advance,
            )

            motor_png = plot_characteristics.plot_motor_summary(motor_res['summary_path'])
            self.assertTrue(motor_png.is_file())
            self.assertGreater(motor_png.stat().st_size, 0)

            sensor_res = sensor_char.run_static_test(
                samples=5,
                interval_s=0.02,
                black_mode='all',
                output_dir=tmpdir,
                yes=True,
                adc_factory=lambda ch: FakeADC(ch, lambda c: 0.8 if clock() < 0.6 else 0.1),
                clock=clock,
                sleep_fn=clock.advance,
            )
            sensor_png = plot_characteristics.plot_sensor_summary(sensor_res['summary_path'])
            self.assertTrue(sensor_png.is_file())
            self.assertGreater(sensor_png.stat().st_size, 0)

            sweep_res = sensor_char.run_sweep_test(
                duration_s=0.2,
                interval_s=0.05,
                calibration_path=sensor_res['calibration_path'],
                output_dir=tmpdir,
                adc_factory=lambda ch: FakeADC(ch, lambda c: 0.5),
                clock=clock,
                sleep_fn=clock.advance,
            )
            sweep_png = plot_characteristics.plot_sensor_sweep(
                sweep_res['csv_path'],
                calibration_json=sensor_res['calibration_path'],
            )
            self.assertTrue(sweep_png.is_file())
            self.assertGreater(sweep_png.stat().st_size, 0)

    def test_plot_legacy_sample_motor_summary_with_raw(self):
        sample_summary = Path(__file__).resolve().parent.parent / 'data' / 'samples' / 'sample_motor_summary.csv'
        with tempfile.TemporaryDirectory() as tmpdir:
            out_png = Path(tmpdir) / 'sample_motor_plot.png'
            res_png = plot_characteristics.plot_motor_summary(
                sample_summary,
                output_path=out_png,
            )
            self.assertTrue(res_png.is_file())
            self.assertGreater(res_png.stat().st_size, 0)

    def test_japanese_font_configuration_and_missing_warning(self):
        prev_family = list(plt.rcParams['font.family'])
        prev_sans = list(plt.rcParams['font.sans-serif'])
        prev_minus = plt.rcParams['axes.unicode_minus']
        try:
            selected = plot_font.configure_japanese_font()
            self.assertIn(selected, plot_font.JAPANESE_FONT_CANDIDATES)
            self.assertEqual(plt.rcParams['font.sans-serif'][0], selected)
            self.assertFalse(plt.rcParams['axes.unicode_minus'])

            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter('always')
                missing = plot_font.configure_japanese_font(ttflist=[])
            self.assertIsNone(missing)
            self.assertTrue(any(issubclass(w.category, UserWarning) for w in caught))
        finally:
            plt.rcParams['font.family'] = prev_family
            plt.rcParams['font.sans-serif'] = prev_sans
            plt.rcParams['axes.unicode_minus'] = prev_minus
            plot_font.configure_japanese_font(warn_if_missing=False)

    def test_all_plotters_render_japanese_without_missing_glyph_warnings(self):
        sample_summary = (
            Path(__file__).resolve().parent.parent
            / 'data'
            / 'samples'
            / 'sample_motor_summary.csv'
        )
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            run_csv = tmp / 'run_test.csv'
            with run_csv.open('w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(lf_log.RunLogger.HEADER)
                writer.writerow([0.0, 0.9, 0.1, 0.1, 0.9, 0.5, 0.5])
                writer.writerow([0.1, 0.8, 0.2, 0.2, 0.8, 0.6, 0.4])

            rotary_csv = tmp / 'rotary_test.csv'
            with rotary_csv.open('w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(['time_s', 'rpm_left', 'rpm_right'])
                writer.writerow([0.0, 120.0, 130.0])
                writer.writerow([0.1, 200.0, 210.0])

            motor_png = tmp / 'motor_test_plot.png'
            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter('always')
                run_png = plot_eiclab_line_follower_log.plot_run_csv(run_csv)
                rotary_png = plot_rotary_encoder.plot_rotary_csv(rotary_csv)
                out_motor_png = plot_characteristics.plot_motor_summary(
                    sample_summary,
                    output_path=motor_png,
                )

            glyph_warnings = [
                str(w.message)
                for w in caught
                if 'glyph' in str(w.message).lower()
                or 'missing from font' in str(w.message).lower()
            ]
            self.assertEqual(glyph_warnings, [])
            for png in (run_png, rotary_png, out_motor_png):
                self.assertTrue(png.is_file())
                self.assertGreater(png.stat().st_size, 0)

    def test_plot_scripts_run_directly_via_cli(self):
        repo_root = Path(__file__).resolve().parent.parent
        pc_dir = repo_root / 'pc'
        sample_summary = repo_root / 'data' / 'samples' / 'sample_motor_summary.csv'
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            run_csv = tmp / 'run_cli.csv'
            with run_csv.open('w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(lf_log.RunLogger.HEADER)
                writer.writerow([0.0, 0.9, 0.1, 0.1, 0.9, 0.5, 0.5])

            rotary_csv = tmp / 'rotary_cli.csv'
            with rotary_csv.open('w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(['time_s', 'rpm_left', 'rpm_right'])
                writer.writerow([0.0, 150.0, 160.0])

            jobs = (
                (pc_dir / 'plot_eiclab_line_follower_log.py', run_csv, tmp / 'run_cli.png'),
                (pc_dir / 'plot_rotary_encoder.py', rotary_csv, tmp / 'rotary_cli.png'),
                (pc_dir / 'plot_characteristics.py', sample_summary, tmp / 'motor_cli.png'),
            )
            for script_path, csv_in, out_png in jobs:
                subprocess.run(
                    [sys.executable, str(script_path), str(csv_in), '-o', str(out_png)],
                    check=True,
                    capture_output=True,
                    text=True,
                )
                self.assertTrue(out_png.is_file())
                self.assertGreater(out_png.stat().st_size, 0)


class TestCalibrationProfileAndDriving(unittest.TestCase):
    def test_build_merge_save_and_apply_calibration(self):
        clock = FakeClock(0.0)
        robot = FakeRobot()
        enc_l = FirstOrderLagEncoder(22, 160.0, dead_time_s=0.04, tau_s=0.08, clock=clock)
        enc_r = FirstOrderLagEncoder(17, 192.0, dead_time_s=0.08, tau_s=0.18, clock=clock)
        enc_l.robot = robot
        enc_r.robot = robot

        phase = {'idx': -1}

        def next_prompt(_msg):
            phase['idx'] += 1
            return ''

        def sensor_provider(ch):
            if phase['idx'] == 0:
                return [0.80, 0.85, 0.90, 0.75][ch]
            return [0.10, 0.15, 0.10, 0.15][ch]

        with tempfile.TemporaryDirectory() as tmpdir:
            motor_res = motor_char.run_motor_test(
                pwms=[1.0],
                settle_s=1.0,
                measure_s=1.0,
                rest_s=0.1,
                sample_interval_s=0.02,
                output_dir=tmpdir,
                yes=True,
                robot_factory=lambda: robot,
                encoder_factory=lambda pin: enc_l if pin == 22 else enc_r,
                clock=clock,
                sleep_fn=clock.advance,
            )
            sensor_res = sensor_char.run_static_test(
                samples=4,
                interval_s=0.02,
                black_mode='all',
                output_dir=tmpdir,
                yes=False,
                adc_factory=lambda ch: FakeADC(ch, sensor_provider),
                input_fn=next_prompt,
                clock=clock,
                sleep_fn=clock.advance,
            )

            cal = calibration_profile.build_vehicle_calibration(
                motor_path=motor_res['calibration_path'],
                sensor_path=sensor_res['calibration_path'],
            )
            merged_path = cal.save_json(Path(tmpdir) / 'vehicle_calibration.json')
            loaded = calibration_profile.VehicleCalibration.from_json(merged_path)

            # センサ上下限の正規化とクリッピング検証
            norm_white = loaded.normalize_sensors([0.80, 0.85, 0.90, 0.75])
            norm_black = loaded.normalize_sensors([0.10, 0.15, 0.10, 0.15])
            norm_over = loaded.normalize_sensors([0.95, 0.05, 1.00, 0.00])
            for v in norm_white:
                self.assertAlmostEqual(v, 1.0, places=3)
            for v in norm_black:
                self.assertAlmostEqual(v, 0.0, places=3)
            self.assertEqual(norm_over, [1.0, 0.0, 1.0, 0.0])

            # モータ補正（定常スケール＋立ち上がりブースト開始・終了・停止リセット）
            l0, r0 = loaded.compensate_motors(0.5, 0.5, now=10.0)
            self.assertAlmostEqual(l0, 0.5, places=3)
            self.assertGreater(r0, 0.5 * loaded.pwm_scale_right)
            # ブースト期間経過後は定常スケール値に戻る
            l1, r1 = loaded.compensate_motors(0.5, 0.5, now=11.0)
            self.assertAlmostEqual(l1, 0.5, places=3)
            self.assertAlmostEqual(r1, 0.5 * loaded.pwm_scale_right, places=3)
            # 停止で再リセットされる
            self.assertEqual(loaded.compensate_motors(0.0, 0.0, now=11.1), (0.0, 0.0))
            _, r2 = loaded.compensate_motors(0.5, 0.5, now=11.2)
            self.assertGreater(r2, r1)

    def test_merge_sample_csv_and_json_and_reversed_polarity(self):
        samples_dir = Path(__file__).resolve().parent.parent / 'data' / 'samples'
        cal = calibration_profile.build_vehicle_calibration(
            motor_path=samples_dir / 'sample_motor_summary.csv',
            sensor_path=samples_dir / 'sample_sensor_calibration.json',
            motor_pwm=1.0,
        )
        self.assertAlmostEqual(cal.pwm_scale_left, 1.0, places=3)
        self.assertAlmostEqual(cal.pwm_scale_right, 216.25 / 230.92, places=3)
        self.assertIsNotNone(cal.motor_metrics.get('t63_left_s'))

        # 極性反転（白 < 黒）でも white->1.0, black->0.0 に正規化される
        rev_cal = calibration_profile.VehicleCalibration(
            sensor_channels=[
                {'channel': i, 'position_label': f'ch{i}', 'white': 0.2, 'black': 0.8, 'contrast': 0.6}
                for i in range(4)
            ],
        )
        self.assertEqual(rev_cal.normalize_sensors([0.2, 0.5, 0.8, 0.2]), [1.0, 0.5, 0.0, 1.0])

    def test_line_follower_applies_calibration_to_sensors_and_motors(self):
        cal = calibration_profile.VehicleCalibration(
            sensor_channels=[
                {'channel': 0, 'position_label': 'ch0', 'white': 0.8, 'black': 0.2, 'contrast': 0.6},
                {'channel': 1, 'position_label': 'ch1', 'white': 0.8, 'black': 0.2, 'contrast': 0.6},
                {'channel': 2, 'position_label': 'ch2', 'white': 0.8, 'black': 0.2, 'contrast': 0.6},
                {'channel': 3, 'position_label': 'ch3', 'white': 0.8, 'black': 0.2, 'contrast': 0.6},
            ],
            pwm_scale_left=1.0,
            pwm_scale_right=0.8,
            deadband_left=0.1,
            deadband_right=0.1,
        )
        # 全白 (raw=0.8 -> norm=1.0) を入力すると mat_A 行和は (1.0, 1.0)
        # speed_scale=0.5 なので指令 (0.5, 0.5) -> deadband(0.1) + scale -> L=0.55, R=0.46
        clock = FakeClock(0.0)
        adcs = [FakeADC(ch, lambda _c: 0.8) for ch in range(4)]
        lf = lf_adv.LineFollower(adcs, calibration=cal, speed_scale=0.5, clock=clock)
        left, right = lf.prs2mtrs()
        self.assertAlmostEqual(left, 0.55, places=4)
        self.assertAlmostEqual(right, 0.46, places=4)

        # 未指定時は identity (生値 0.8 * 1.0 = 0.8)
        lf_id = lf_adv.LineFollower(adcs, clock=clock)
        id_l, id_r = lf_id.prs2mtrs()
        self.assertAlmostEqual(id_l, 0.8, places=4)
        self.assertAlmostEqual(id_r, 0.8, places=4)

    def test_duration_and_start_delay_cli_parsing_and_validation(self):
        parser = lf_adv.build_parser()
        args = parser.parse_args(['--duration', '20', '--start-delay', '5', '--no-plot'])
        cal = lf_adv.load_calibration_from_args(parser, args)
        self.assertIsInstance(cal, calibration_profile.VehicleCalibration)
        self.assertEqual(args.duration, 20.0)
        self.assertEqual(args.start_delay, 5.0)
        self.assertTrue(args.no_plot)

        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                bad_dur = parser.parse_args(['--duration', '0'])
                lf_adv.load_calibration_from_args(parser, bad_dur)
            with self.assertRaises(SystemExit):
                bad_delay = parser.parse_args(['--start-delay', '-1'])
                lf_adv.load_calibration_from_args(parser, bad_delay)

    def test_wait_start_delay_and_wait_for_stop(self):
        ev = threading.Event()
        self.assertTrue(lf_adv.wait_start_delay(ev, 0.03, poll_interval=0.01))

        ev_abort = threading.Event()
        ev_abort.set()
        self.assertFalse(lf_adv.wait_start_delay(ev_abort, 0.5, poll_interval=0.01))

        ev_dur = threading.Event()
        reason = lf_adv.wait_for_stop(ev_dur, duration_s=0.04, poll_interval=0.01)
        self.assertEqual(reason, 'duration')
        self.assertTrue(ev_dur.is_set())

        ev_ext = threading.Event()
        ev_ext.set()
        self.assertEqual(
            lf_adv.wait_for_stop(ev_ext, duration_s=1.0, poll_interval=0.01),
            'stopped',
        )

        ev_err = threading.Event()

        def _boom():
            raise RuntimeError('loop error')

        with self.assertRaises(RuntimeError):
            lf_adv.wait_for_stop(ev_err, duration_s=0.5, poll_interval=0.01, check_errors=_boom)

    def test_default_motor_pinout_and_aliases_across_scripts(self):
        for parser in (
            motor_char.build_parser(),
            sensor_char.build_parser(),
            lf_adv.build_parser(),
        ):
            args = parser.parse_args([])
            self.assertEqual((args.left_fwd, args.left_bwd), (27, 26))
            self.assertEqual((args.right_fwd, args.right_bwd), (5, 6))

            alias_args = parser.parse_args(['--ain1', '6', '--ain2', '5', '--bin1', '26', '--bin2', '27'])
            self.assertEqual((alias_args.left_fwd, alias_args.left_bwd), (6, 5))
            self.assertEqual((alias_args.right_fwd, alias_args.right_bwd), (26, 27))


class TestPIDControllerAndTelemetry(unittest.TestCase):
    def _make_calibrated(self):
        return calibration_profile.VehicleCalibration(
            sensor_channels=[
                {
                    'channel': i,
                    'position_label': f'ch{i}',
                    'white': 0.9,
                    'black': 0.1,
                    'white_mean': 0.9,
                    'black_mean': 0.1,
                    'ambient_mean': 0.02,
                    'contrast': 0.8,
                }
                for i in range(4)
            ],
            pwm_scale_left=0.95,
            pwm_scale_right=1.0,
            motor_metrics={
                'reference_pwm': 1.0,
                'steady_rpm_left': 220.0,
                'steady_rpm_right': 210.0,
            },
        )

    def test_single_phase_speed_estimator_rpm_glitch_timeout_and_reset(self):
        clock = FakeClock(0.0)
        est = lf_ctrl.SinglePhaseSpeedEstimator(
            cpr=32,
            min_edge_interval_s=0.001,
            window_edges=4,
            timeout_s=0.25,
            ema_alpha=1.0,
            clock=clock,
        )
        # 0.01s 間隔で 5 エッジ (= 4 区間 = 0.04s) -> 60*(4/0.04)/32 = 187.5 rpm
        est.on_edge(0.00)
        clock.advance(0.0003)
        est.on_edge()  # グリッチ無視
        self.assertEqual(est.total_edges(), 1)
        clock.advance(0.0097)
        est.on_edge()  # t=0.0100
        for _ in range(3):
            clock.advance(0.01)
            est.on_edge()
        self.assertEqual(est.total_edges(), 5)
        self.assertAlmostEqual(est.read_rpm(), 187.5, places=2)

        clock.advance(0.30)
        self.assertEqual(est.read_rpm(), 0.0)
        est.reset()
        self.assertEqual(est.total_edges(), 0)
        self.assertEqual(est.read_rpm(), 0.0)

    def test_wheel_speed_pi_trim_and_reverse_bypass(self):
        pi = lf_ctrl.WheelSpeedPI(kp=0.25, ki=0.40, max_trim=0.25, min_active_cmd=0.15)
        # 目標 0.5 * 200 = 100 rpm に対し実測 60 rpm -> 正の追加出力
        trim_slow = pi.compute_trim(0.5, 60.0, 200.0, 0.02, enabled=True)
        self.assertGreater(trim_slow, 0.0)
        # 実測 160 rpm -> 負の抑制出力
        pi.reset()
        trim_fast = pi.compute_trim(0.5, 160.0, 200.0, 0.02, enabled=True)
        self.assertLess(trim_fast, 0.0)
        # 後退・低指令時は 0.0 かつ積分リセット
        self.assertEqual(pi.compute_trim(-0.4, 50.0, 200.0, 0.02, enabled=True), 0.0)
        self.assertEqual(pi.compute_trim(0.1, 10.0, 200.0, 0.02, enabled=True), 0.0)

    def test_pid_steering_curve_deceleration_and_d_term(self):
        cal = self._make_calibrated()
        ctrl = lf_ctrl.PIDLineController(calibration=cal, speed_fb_enabled=False)

        # 中央直進 [白, 黒, 黒, 白] -> error=0, 速い直進
        res_straight = ctrl.step([0.9, 0.1, 0.1, 0.9], dt=0.02)
        self.assertEqual(res_straight['state'], 'TRACK')
        self.assertAlmostEqual(res_straight['error'], 0.0, places=4)
        avg_straight = (res_straight['left'] + res_straight['right']) / 2.0

        # 左内側ずれ [白, 黒, 白, 白] -> error=-0.5 -> 左へ穏やかに旋回
        res_inner = ctrl.step([0.9, 0.1, 0.9, 0.9], dt=0.02)
        self.assertLess(res_inner['error'], 0.0)
        self.assertLess(res_inner['left'], res_inner['right'])

        # 左外側ずれ [黒, 白, 白, 白] -> error=-2.0 -> 大きく減速し、D項込みでさらに強く左旋回
        res_outer = ctrl.step([0.1, 0.9, 0.9, 0.9], dt=0.02)
        avg_outer = (res_outer['left'] + res_outer['right']) / 2.0
        self.assertAlmostEqual(res_outer['error'], -2.0, places=4)
        self.assertLess(avg_outer, avg_straight)
        self.assertGreater(
            res_outer['right'] - res_outer['left'],
            res_inner['right'] - res_inner['left'],
        )

    def test_line_lost_brake_back_turn_spin_recovery_and_timeout(self):
        cal = self._make_calibrated()
        ctrl = lf_ctrl.PIDLineController(
            calibration=cal,
            speed_fb_enabled=False,
            lost_debounce_s=0.04,
            brake_s=0.06,
            back_turn_s=0.10,
            spin_timeout_s=0.20,
        )
        # まず左外側でラインを見た状態を記録 (last_dir = -1.0)
        ctrl.step([0.1, 0.9, 0.9, 0.9], dt=0.02)
        self.assertEqual(ctrl.last_dir, -1.0)

        # 全白で debounce -> LOST_BRAKE -> LOST_BACK_TURN (左バック速め, 右バック遅め)
        ctrl.step([0.9, 0.9, 0.9, 0.9], dt=0.02)
        self.assertEqual(ctrl.state, 'TRACK')
        r_brake = ctrl.step([0.9, 0.9, 0.9, 0.9], dt=0.02)
        self.assertEqual(r_brake['state'], 'LOST_BRAKE')
        self.assertEqual((r_brake['left'], r_brake['right']), (0.0, 0.0))

        for _ in range(4):
            r_back = ctrl.step([0.9, 0.9, 0.9, 0.9], dt=0.02)
        self.assertEqual(r_back['state'], 'LOST_BACK_TURN')
        # 左へ外れたので left がより大きく後退 (left < right < 0)
        self.assertLess(r_back['left'], r_back['right'])
        self.assertLess(r_back['right'], 0.0)

        # 黒ラインを再捕捉したら即座に TRACK へ復帰
        r_rec = ctrl.step([0.9, 0.1, 0.1, 0.9], dt=0.02)
        self.assertEqual(r_rec['state'], 'TRACK')
        self.assertFalse(r_rec['should_stop'])

        # そのまま見失い続けると LOST_SPIN -> LOST_STOP で安全停止
        ctrl.step([0.1, 0.9, 0.9, 0.9], dt=0.02)
        for _ in range(25):
            r_to = ctrl.step([0.9, 0.9, 0.9, 0.9], dt=0.02)
            if r_to['should_stop']:
                break
        self.assertEqual(r_to['state'], 'LOST_STOP')
        self.assertEqual(r_to['stop_reason'], 'line_lost_timeout')
        self.assertTrue(r_to['should_stop'])

    def test_lift_off_safety_stop_vs_brief_intersection(self):
        cal = self._make_calibrated()
        ctrl = lf_ctrl.PIDLineController(
            calibration=cal,
            speed_fb_enabled=False,
            lift_ambient_hold_s=0.30,
            lift_all_black_hold_s=0.50,
        )
        # 短い全黒交差点 (0.10s) では停止しない
        for _ in range(5):
            res_cross = ctrl.step([0.1, 0.1, 0.1, 0.1], dt=0.02)
            self.assertFalse(res_cross['should_stop'])
        # 白黒復帰でタイマリセット
        ctrl.step([0.9, 0.1, 0.1, 0.9], dt=0.02)

        # 空中持ち上げ値 (ambient=0.02 < (0.10+0.02)/2=0.06) が 0.30s 続くと LIFT_STOP
        for i in range(20):
            res_lift = ctrl.step([0.02, 0.02, 0.02, 0.02], dt=0.02)
            if res_lift['should_stop']:
                break
        self.assertTrue(res_lift['should_stop'])
        self.assertEqual(res_lift['state'], 'LIFT_STOP')
        self.assertEqual(res_lift['stop_reason'], 'lift_off')
        self.assertEqual((res_lift['left'], res_lift['right']), (0.0, 0.0))

    def test_encoder_speed_feedback_and_stall_stop(self):
        cal = self._make_calibrated()
        ctrl_fb = lf_ctrl.PIDLineController(
            calibration=cal,
            speed_fb_enabled=True,
            stall_timeout_s=0.20,
        )
        ctrl_no_fb = lf_ctrl.PIDLineController(
            calibration=cal,
            speed_fb_enabled=False,
        )
        # 実回転数が低い場合、速度FBありの方が大きな出力を出す
        r_no = ctrl_no_fb.step([0.9, 0.1, 0.1, 0.9], dt=0.02)
        r_fb = ctrl_fb.step([0.9, 0.1, 0.1, 0.9], dt=0.02, rpm_left=60.0, rpm_right=60.0)
        self.assertGreater(r_fb['left'], r_no['left'])
        self.assertGreater(r_fb['right'], r_no['right'])

        # 高出力なのに 0 rpm が続くと STALL_STOP
        for _ in range(15):
            r_stall = ctrl_fb.step([0.9, 0.1, 0.1, 0.9], dt=0.02, rpm_left=0.0, rpm_right=0.0)
            if r_stall['should_stop']:
                break
        self.assertTrue(r_stall['should_stop'])
        self.assertEqual(r_stall['state'], 'STALL_STOP')
        self.assertEqual(r_stall['stop_reason'], 'motor_stall')

    def test_pid_cli_validation_and_extended_run_logger_plotting(self):
        default_ctrl = lf_ctrl.PIDLineController()
        self.assertAlmostEqual(default_ctrl.kp, 0.16)
        self.assertAlmostEqual(default_ctrl.ki, 0.0)
        self.assertAlmostEqual(default_ctrl.kd, 0.012)
        self.assertAlmostEqual(default_ctrl.base_speed, 0.58)
        self.assertAlmostEqual(default_ctrl.min_speed, 0.33)
        self.assertFalse(default_ctrl.speed_fb_enabled)

        parser = lf_adv.build_parser()
        default_args = parser.parse_args([])
        self.assertAlmostEqual(default_args.kp, 0.16)
        self.assertAlmostEqual(default_args.ki, 0.0)
        self.assertAlmostEqual(default_args.kd, 0.012)
        self.assertAlmostEqual(default_args.base_speed, 0.58)
        self.assertAlmostEqual(default_args.min_speed, 0.33)
        self.assertFalse(default_args.speed_fb)
        self.assertTrue(parser.parse_args(['--speed-fb']).speed_fb)
        self.assertFalse(parser.parse_args(['--no-speed-fb']).speed_fb)
        self.assertFalse(parser.parse_args(['--speed-fb', '--no-speed-fb']).speed_fb)

        args = parser.parse_args(['--control', 'pid', '--kp', '0.4', '--kd', '0.05', '--base-speed', '0.7'])
        lf_adv.load_calibration_from_args(parser, args)
        self.assertEqual(args.control, 'pid')
        self.assertAlmostEqual(args.kp, 0.4)

        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                bad = parser.parse_args(['--base-speed', '0.2', '--min-speed', '0.4'])
                lf_adv.load_calibration_from_args(parser, bad)

        with tempfile.TemporaryDirectory() as tmpdir:
            logger = lf_log.RunLogger(
                log_dir=tmpdir,
                extra_columns=('error', 'state', 'rpm_left', 'rpm_right'),
            )
            logger.start()
            logger.record([0.9, 0.0, 0.0, 0.9], 0.6, 0.6, extra=('0.0000', 'TRACK', '140.00', '142.00'))
            logger.record([0.9, 0.9, 0.0, 0.0], 0.7, 0.3, extra=('1.0000', 'TRACK', '160.00', '80.00'))
            logger.close()

            png_path = plot_eiclab_line_follower_log.plot_run_csv(logger.csv_path)
            self.assertTrue(png_path.is_file())
            self.assertGreater(png_path.stat().st_size, 0)


if __name__ == '__main__':
    unittest.main()
