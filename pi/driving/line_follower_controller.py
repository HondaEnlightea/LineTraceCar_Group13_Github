#!/usr/bin/python3
# coding: UTF-8
"""
PID ライントレース制御・単相エンコーダ速度フィードバックモジュール

標準ライブラリのみで動作し、Raspberry Pi Zero 2 W と Windows PC（テスト）の両方で利用できます。
"""

import time
from collections import deque
from threading import Lock

try:
    from .calibration_profile import VehicleCalibration
except ImportError:
    from calibration_profile import VehicleCalibration


def clamp(value, low, high):
    return max(low, min(high, value))


class SinglePhaseSpeedEstimator:
    """単相ロータリーエンコーダ（CPR=32 想定）から瞬時回転数 [rpm] を推定する。"""

    def __init__(
        self,
        *,
        cpr=32,
        min_edge_interval_s=0.0005,
        window_edges=4,
        timeout_s=0.25,
        ema_alpha=0.35,
        clock=time.monotonic,
    ):
        self.cpr = float(cpr)
        self.min_edge_interval_s = float(min_edge_interval_s)
        self.window_edges = max(1, int(window_edges))
        self.timeout_s = float(timeout_s)
        self.ema_alpha = float(ema_alpha)
        self._clock = clock
        self._lock = Lock()

        self._timestamps = deque(maxlen=self.window_edges + 1)
        self._last_edge = None
        self._total_edges = 0
        self._rpm = 0.0
        self._has_rpm = False

    def on_edge(self, t=None):
        """エッジ割り込み時に呼び出し、グリッチ除去のうえ RPM を更新する。"""
        now = self._clock() if t is None else float(t)
        with self._lock:
            if (
                self._last_edge is not None
                and self.min_edge_interval_s > 0.0
                and (now - self._last_edge) < self.min_edge_interval_s
            ):
                return
            self._last_edge = now
            self._total_edges += 1
            self._timestamps.append(now)

            if len(self._timestamps) >= 2:
                dt = self._timestamps[-1] - self._timestamps[0]
                if dt > 0.0 and self.cpr > 0.0:
                    span_edges = len(self._timestamps) - 1
                    inst_rpm = 60.0 * (span_edges / dt) / self.cpr
                    if not self._has_rpm:
                        self._rpm = inst_rpm
                        self._has_rpm = True
                    else:
                        self._rpm += self.ema_alpha * (inst_rpm - self._rpm)

    def read_rpm(self, now=None):
        """最新の推定回転数 [rpm] を返す（タイムアウト超過時は 0.0）。"""
        t_now = self._clock() if now is None else float(now)
        with self._lock:
            if self._last_edge is None or (t_now - self._last_edge) > self.timeout_s:
                self._rpm = 0.0
                self._has_rpm = False
                return 0.0
            return self._rpm

    def total_edges(self):
        """有効エッジ累計数を返す。"""
        with self._lock:
            return self._total_edges

    def reset(self):
        """計測状態を初期化する。"""
        with self._lock:
            self._timestamps.clear()
            self._last_edge = None
            self._total_edges = 0
            self._rpm = 0.0
            self._has_rpm = False


class WheelSpeedPI:
    """片輪用の内側速度 PI フィードバック補償器（前進方向のみ有効）。"""

    def __init__(
        self,
        *,
        kp=0.25,
        ki=0.40,
        max_trim=0.25,
        max_integral_out=0.20,
        min_active_cmd=0.15,
    ):
        self.kp = float(kp)
        self.ki = float(ki)
        self.max_trim = float(max_trim)
        self.max_integral_out = float(max_integral_out)
        self.min_active_cmd = float(min_active_cmd)
        self._integral = 0.0

    def reset(self):
        """積分状態をリセットする。"""
        self._integral = 0.0

    def compute_trim(self, target_cmd, measured_rpm_abs, max_rpm, dt, enabled=True):
        """目標指令と実測 RPM の差から PWM トリム量（加算値）を返す。"""
        if (
            not enabled
            or target_cmd < self.min_active_cmd
            or max_rpm <= 1.0
            or dt <= 0.0
        ):
            self._integral = 0.0
            return 0.0

        target_rpm = target_cmd * max_rpm
        err_norm = (target_rpm - float(measured_rpm_abs)) / max_rpm
        p_term = self.kp * err_norm

        if self.ki > 0.0:
            self._integral += err_norm * dt
            max_i = self.max_integral_out / self.ki
            self._integral = clamp(self._integral, -max_i, max_i)
            i_term = self.ki * self._integral
        else:
            self._integral = 0.0
            i_term = 0.0

        return clamp(p_term + i_term, -self.max_trim, self.max_trim)


class PIDLineController:
    """
    黒重心偏差 PID + カーブ自動減速 + バック旋回ライン復帰 + 持ち上げ安全停止 + 内側速度 PI 制御器。
    """

    TERMINAL_STATES = ('LIFT_STOP', 'LOST_STOP', 'STALL_STOP')
    RECOVERY_STATES = ('LOST_BRAKE', 'LOST_BACK_TURN', 'LOST_SPIN')

    def __init__(
        self,
        *,
        calibration=None,
        weights=(-2.0, -0.5, 0.5, 2.0),
        kp=0.16,
        ki=0.0,
        kd=0.012,
        d_lpf_tau_s=0.04,
        integral_limit=0.5,
        base_speed=0.58,
        min_speed=0.33,
        speed_scale=1.0,
        min_wheel_cmd=-0.35,
        lost_threshold=0.25,
        recover_threshold=0.35,
        lost_debounce_s=0.04,
        brake_s=0.08,
        back_turn_s=0.30,
        back_fast=0.45,
        back_slow=0.12,
        spin_speed=0.35,
        spin_timeout_s=1.80,
        lift_stop_enabled=True,
        lift_ambient_hold_s=0.30,
        lift_all_black_hold_s=0.50,
        speed_fb_enabled=False,
        vel_kp=0.25,
        vel_ki=0.40,
        stall_timeout_s=1.5,
    ):
        self.calibration = (
            calibration if calibration is not None else VehicleCalibration.identity()
        )
        self.weights = tuple(float(w) for w in weights)
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.d_lpf_tau_s = float(d_lpf_tau_s)
        self.integral_limit = float(integral_limit)
        self.base_speed = float(base_speed)
        self.min_speed = float(min_speed)
        self.speed_scale = float(speed_scale)
        self.min_wheel_cmd = float(min_wheel_cmd)

        self.lost_threshold = float(lost_threshold)
        self.recover_threshold = float(recover_threshold)
        self.lost_debounce_s = float(lost_debounce_s)
        self.brake_s = float(brake_s)
        self.back_turn_s = float(back_turn_s)
        self.back_fast = float(back_fast)
        self.back_slow = float(back_slow)
        self.spin_speed = float(spin_speed)
        self.spin_timeout_s = float(spin_timeout_s)

        self.lift_stop_enabled = bool(lift_stop_enabled)
        self.lift_ambient_hold_s = float(lift_ambient_hold_s)
        self.lift_all_black_hold_s = float(lift_all_black_hold_s)

        self.speed_fb_enabled = bool(speed_fb_enabled)
        self.stall_timeout_s = float(stall_timeout_s)

        self._vel_left = WheelSpeedPI(kp=vel_kp, ki=vel_ki)
        self._vel_right = WheelSpeedPI(kp=vel_kp, ki=vel_ki)
        self.reset()

    def reset(self):
        """内部制御状態・タイマを初期化する。"""
        self.state = 'TRACK'
        self.last_error = 0.0
        self.last_dir = 1.0
        self.prev_error = None
        self.integral = 0.0
        self.d_filtered = 0.0
        self.should_stop = False
        self.stop_reason = None

        self._last_left_cmd = 0.0
        self._last_right_cmd = 0.0
        self._lost_debounce_timer = 0.0
        self._state_timer = 0.0
        self._lift_amb_timer = 0.0
        self._lift_blk_timer = 0.0
        self._stall_timer = 0.0
        self._vel_left.reset()
        self._vel_right.reset()
        self.calibration.reset_motor_state()

    def _check_lift_off(self, raw_values, norm_vec, dt):
        if not self.lift_stop_enabled:
            return False

        channels = self.calibration.sensor_channels
        if channels is not None and all(
            ch.get('ambient_mean') is not None
            and float(ch['black_mean']) > float(ch['ambient_mean']) + 0.005
            for ch in channels
        ):
            is_amb = all(
                float(raw) < (float(ch['black_mean']) + float(ch['ambient_mean'])) * 0.5
                for raw, ch in zip(raw_values, channels)
            )
            self._lift_amb_timer = (self._lift_amb_timer + dt) if is_amb else 0.0
        else:
            self._lift_amb_timer = 0.0

        is_all_black = all(n < 0.05 for n in norm_vec)
        self._lift_blk_timer = (self._lift_blk_timer + dt) if is_all_black else 0.0

        return (
            self._lift_amb_timer >= self.lift_ambient_hold_s
            or self._lift_blk_timer >= self.lift_all_black_hold_s
        )

    def _compute_track_commands(self, blacks, b_sum, dt):
        error = sum(w * b for w, b in zip(self.weights, blacks)) / b_sum
        if abs(error) > 0.05:
            self.last_dir = -1.0 if error < 0.0 else 1.0
        self.last_error = error

        if self.prev_error is None:
            d_raw = 0.0
        else:
            d_raw = (error - self.prev_error) / dt
        alpha = dt / (self.d_lpf_tau_s + dt)
        self.d_filtered += alpha * (d_raw - self.d_filtered)
        self.integral = clamp(
            self.integral + error * dt,
            -self.integral_limit,
            self.integral_limit,
        )
        self.prev_error = error

        max_w = max(abs(w) for w in self.weights)
        norm_err = min(1.0, abs(error) / max_w)
        v_trans = (
            self.min_speed
            + (self.base_speed - self.min_speed) * ((1.0 - norm_err) ** 1.5)
        ) * self.speed_scale
        turn = (
            self.kp * error + self.ki * self.integral + self.kd * self.d_filtered
        ) * self.speed_scale

        left_cmd = clamp(v_trans + turn, self.min_wheel_cmd, 1.0)
        right_cmd = clamp(v_trans - turn, self.min_wheel_cmd, 1.0)
        self._last_left_cmd = left_cmd
        self._last_right_cmd = right_cmd
        return left_cmd, right_cmd, error

    def _step_recovery(self, blacks, b_sum, dt):
        if b_sum >= self.recover_threshold:
            self.state = 'TRACK'
            self._lost_debounce_timer = 0.0
            self._state_timer = 0.0
            self.integral = 0.0
            self.d_filtered = 0.0
            self.prev_error = None
            return self._compute_track_commands(blacks, b_sum, dt)

        self._state_timer += dt
        if self.state == 'LOST_BRAKE':
            if self._state_timer >= self.brake_s:
                self.state = 'LOST_BACK_TURN'
                self._state_timer = 0.0
            return 0.0, 0.0, self.last_error

        if self.state == 'LOST_BACK_TURN':
            if self.last_dir < 0.0:
                left_cmd = -self.back_fast * self.speed_scale
                right_cmd = -self.back_slow * self.speed_scale
            else:
                left_cmd = -self.back_slow * self.speed_scale
                right_cmd = -self.back_fast * self.speed_scale
            if self._state_timer >= self.back_turn_s:
                self.state = 'LOST_SPIN'
                self._state_timer = 0.0
            return left_cmd, right_cmd, self.last_error

        # LOST_SPIN
        if self._state_timer >= self.spin_timeout_s:
            self.state = 'LOST_STOP'
            self.should_stop = True
            self.stop_reason = 'line_lost_timeout'
            return 0.0, 0.0, self.last_error
        left_cmd = self.last_dir * self.spin_speed * self.speed_scale
        right_cmd = -self.last_dir * self.spin_speed * self.speed_scale
        return left_cmd, right_cmd, self.last_error

    def _result(self, left, right, norm_vec, error):
        return {
            'left': left,
            'right': right,
            'norm_sensors': norm_vec,
            'error': error,
            'state': self.state,
            'should_stop': self.should_stop,
            'stop_reason': self.stop_reason,
        }

    def step(self, raw_values, dt, rpm_left=None, rpm_right=None, now=None):
        """1 制御周期分のセンサ入力・エンコーダ速度から左右指令値を計算する。"""
        dt = clamp(float(dt), 0.001, 0.2)
        norm_vec = self.calibration.normalize_sensors(raw_values)
        blacks = [1.0 - n for n in norm_vec]
        b_sum = sum(blacks)

        if self.state in self.TERMINAL_STATES:
            return self._result(0.0, 0.0, norm_vec, self.last_error)

        if self._check_lift_off(raw_values, norm_vec, dt):
            self.state = 'LIFT_STOP'
            self.should_stop = True
            self.stop_reason = 'lift_off'
            self._vel_left.reset()
            self._vel_right.reset()
            return self._result(0.0, 0.0, norm_vec, self.last_error)

        if self.state == 'TRACK':
            if b_sum < self.lost_threshold:
                self._lost_debounce_timer += dt
                if self._lost_debounce_timer >= self.lost_debounce_s:
                    self.state = 'LOST_BRAKE'
                    self._state_timer = 0.0
                    self.integral = 0.0
                    self._vel_left.reset()
                    self._vel_right.reset()
                    left_cmd, right_cmd, err = 0.0, 0.0, self.last_error
                else:
                    left_cmd, right_cmd, err = (
                        self._last_left_cmd,
                        self._last_right_cmd,
                        self.last_error,
                    )
            else:
                self._lost_debounce_timer = 0.0
                left_cmd, right_cmd, err = self._compute_track_commands(blacks, b_sum, dt)
        else:
            left_cmd, right_cmd, err = self._step_recovery(blacks, b_sum, dt)

        if self.state in self.TERMINAL_STATES:
            return self._result(0.0, 0.0, norm_vec, err)

        l_ff, r_ff = self.calibration.compensate_motors(left_cmd, right_cmd, now=now)
        use_vel_fb = (
            self.speed_fb_enabled
            and self.state == 'TRACK'
            and rpm_left is not None
            and rpm_right is not None
        )
        max_rpm = self.calibration.max_common_rpm()
        l_trim = self._vel_left.compute_trim(
            left_cmd, rpm_left or 0.0, max_rpm, dt, enabled=use_vel_fb
        )
        r_trim = self._vel_right.compute_trim(
            right_cmd, rpm_right or 0.0, max_rpm, dt, enabled=use_vel_fb
        )
        l_out = clamp(l_ff + l_trim, -1.0, 1.0)
        r_out = clamp(r_ff + r_trim, -1.0, 1.0)

        if (
            self.stall_timeout_s > 0.0
            and self.state == 'TRACK'
            and rpm_left is not None
            and rpm_right is not None
        ):
            if (
                abs(l_out) >= 0.35
                and abs(r_out) >= 0.35
                and rpm_left < 5.0
                and rpm_right < 5.0
            ):
                self._stall_timer += dt
                if self._stall_timer >= self.stall_timeout_s:
                    self.state = 'STALL_STOP'
                    self.should_stop = True
                    self.stop_reason = 'motor_stall'
                    return self._result(0.0, 0.0, norm_vec, err)
            else:
                self._stall_timer = 0.0
        else:
            self._stall_timer = 0.0

        return self._result(l_out, r_out, norm_vec, err)
