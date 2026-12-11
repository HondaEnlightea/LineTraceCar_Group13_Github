#!/usr/bin/python3
# coding: UTF-8
"""
ライントレーサー（スレッド版クラス実装）

「電子情報通信設計製図」新潟大学工学部工学科電子情報通信プログラム

元の走行制御に、走行データのCSV記録と終了後のグラフ作成を追加しました。
記録処理は eiclab_line_follower_log.py、グラフ作成処理は
plot_eiclab_line_follower_log.py に分けています。

参考サイト
        https://gpiozero.readthedocs.io/en/stable/index.html
        https://gpiozero.readthedocs.io/en/stable/recipes_advanced.html#bluedot-robot

実行例:
    python3 eiclab_line_follower_advanced.py
    python3 eiclab_line_follower_advanced.py --calibration vehicle_calibration.json --no-plot
    python3 eiclab_line_follower_advanced.py --motor-calibration motor_char_..._calibration.json --sensor-calibration sensor_char_..._calibration.json --no-plot
"""
import argparse
import signal
import sys
import time
from pathlib import Path
from subprocess import CalledProcessError
from threading import Event

from gpiozero import DigitalInputDevice, MCP3004, Robot

try:
        from .calibration_profile import VehicleCalibration, build_vehicle_calibration
        from .eiclab_line_follower_log import RunLogger, plot_run_log
        from .line_follower_controller import PIDLineController, SinglePhaseSpeedEstimator
except ImportError:
        from calibration_profile import VehicleCalibration, build_vehicle_calibration
        from eiclab_line_follower_log import RunLogger, plot_run_log
        from line_follower_controller import PIDLineController, SinglePhaseSpeedEstimator

class LineFollower:

        def __init__(
                self,
                photorefs,
                run_logger=None,
                motors=None,
                stop_event=None,
                calibration=None,
                speed_scale=1.0,
                clock=time.monotonic,
        ):
                self.prs = photorefs
                self.run_logger = run_logger
                self.motors = motors
                self.stop_event = stop_event
                self.calibration = (
                        calibration if calibration is not None else VehicleCalibration.identity()
                )
                self.speed_scale = float(speed_scale)
                self._clock = clock
                self.error = None
                
        def prs2mtrs(self):
                """ フォトリフレクタの値を正規化し、モータ補正を適用して指令値を返す """
                raw_vec = [ float(self.prs[idx].value) for idx in range(len(self.prs)) ]
                norm_vec = self.calibration.normalize_sensors(raw_vec)
                
                # モーター制御の強度値を計算（ここを工夫）
                mat_A = (
                        (0.4, 0.3, 0.2, 0.1),
                        (0.1, 0.2, 0.3, 0.4),
                )
                left = sum(w * x for w, x in zip(mat_A[0], norm_vec)) * self.speed_scale
                right = sum(w * x for w, x in zip(mat_A[1], norm_vec)) * self.speed_scale
                left, right = self.calibration.compensate_motors(
                        left, right, now=self._clock()
                )

                # 出力範囲を[-1,1]に直して出力
                left, right = clamped(left), clamped(right)
                # 追加機能: 正規化後センサー値と補正後モーター指令値をロガーへ渡し、CSVに記録する。
                if self.run_logger is not None:
                        self.run_logger.record(norm_vec, left, right)
                return (left,right)
                  
        def line_follow(self):
                while True:
                        try:
                                motor_values = self.prs2mtrs()
                        except Exception as exc:
                                self.error = exc
                                try:
                                        if self.motors is not None:
                                                self.motors.stop()
                                finally:
                                        if self.stop_event is not None:
                                                self.stop_event.set()
                                raise
                        yield motor_values

def clamped(v):
        return max(-1,min(1,v))

class EncoderReader:
        """ 単相エンコーダピンと SinglePhaseSpeedEstimator を接続する軽量ラッパー """

        def __init__(self, pin, cpr=32, device_cls=DigitalInputDevice, clock=time.monotonic):
                self.estimator = SinglePhaseSpeedEstimator(cpr=cpr, clock=clock)
                self.dev = device_cls(pin)
                self.dev.when_activated = self.estimator.on_edge
                self.dev.when_deactivated = self.estimator.on_edge

        def read_rpm(self, now=None):
                return self.estimator.read_rpm(now=now)

        def reset(self):
                """計測済みのエッジ時刻・回転数状態を初期化する。"""
                self.estimator.reset()

        def close(self):
                try:
                        self.dev.when_activated = None
                        self.dev.when_deactivated = None
                finally:
                        self.dev.close()

def build_parser():
        """ CLI 引数パーサを作成する """
        parser = argparse.ArgumentParser(
                description='キャリブレーション係数を反映してライントレース走行を実行します'
        )
        parser.add_argument(
                '--calibration',
                type=Path,
                default=None,
                help='統合 vehicle_calibration.json（または単体 JSON）',
        )
        parser.add_argument(
                '--motor-calibration',
                type=Path,
                default=None,
                help='モータ特性試験結果 (motor_char_*_calibration.json または *_summary.csv)',
        )
        parser.add_argument(
                '--sensor-calibration',
                type=Path,
                default=None,
                help='センサ特性試験結果 (sensor_char_*_calibration.json または *_summary.csv)',
        )
        parser.add_argument(
                '--sensor-bounds',
                choices=('mean', 'minmax'),
                default='mean',
                help='センサ上下限の選択方法（mean / minmax、既定: mean）',
        )
        parser.add_argument(
                '--motor-pwm',
                type=float,
                default=None,
                help='モータ補正係数の基準にする PWM ステップ（例: 1.0）',
        )
        parser.add_argument(
                '--speed-scale',
                type=float,
                default=1.0,
                help='全体速度スケール (0.0 < speed_scale <= 1.0、既定: 1.0)',
        )
        parser.add_argument(
                '--duration',
                type=float,
                default=None,
                help='走行時間 [s]（指定秒数後に自動停止、省略時は Ctrl+C まで継続）',
        )
        parser.add_argument(
                '--start-delay',
                type=float,
                default=0.0,
                help='走行開始前の待機時間 [s]（既定: 0.0）',
        )
        parser.add_argument(
                '--no-plot',
                action='store_true',
                help='終了後の Matplotlib グラフ自動生成をスキップする（ヘッドレス PiZeroW 向け）',
        )
        parser.add_argument(
                '--log-dir',
                type=Path,
                default=None,
                help='走行ログ CSV の保存先フォルダ（既定: run_logs/）',
        )
        parser.add_argument(
                '--control',
                choices=('pid', 'matrix'),
                default='pid',
                help='制御アルゴリズム（pid: 黒重心PID+復帰+安全停止, matrix: 旧線形行列, 既定: pid）',
        )
        parser.add_argument('--kp', type=float, default=0.16, help='PID 比例ゲイン Kp（既定: 0.16）')
        parser.add_argument('--ki', type=float, default=0.0, help='PID 積分ゲイン Ki（既定: 0.0）')
        parser.add_argument('--kd', type=float, default=0.012, help='PID 微分ゲイン Kd（既定: 0.012）')
        parser.add_argument('--base-speed', type=float, default=0.58, help='直線時の基準速度 PWM (既定: 0.58)')
        parser.add_argument('--min-speed', type=float, default=0.33, help='急カーブ時の最低並進速度 PWM (既定: 0.33)')
        parser.add_argument('--loop-hz', type=float, default=50.0, help='PID 制御周期 [Hz]（既定: 50.0）')
        parser.add_argument('--enc-left', type=int, default=22, help='左エンコーダ BCM ピン（既定: 22）')
        parser.add_argument('--enc-right', type=int, default=17, help='右エンコーダ BCM ピン（既定: 17）')
        parser.add_argument(
                '--speed-fb',
                dest='speed_fb',
                action='store_true',
                default=False,
                help='エンコーダによる内側速度 PI フィードバックを有効化する（既定: 無効）',
        )
        parser.add_argument(
                '--no-speed-fb',
                dest='speed_fb',
                action='store_false',
                help='エンコーダによる内側速度 PI フィードバックを無効化する（既定、互換用）',
        )
        parser.add_argument(
                '--no-encoders',
                action='store_true',
                help='エンコーダの初期化と速度取得を行わない',
        )
        parser.add_argument(
                '--no-lift-stop',
                action='store_true',
                help='車体持ち上げ検知による自動安全停止を無効化する',
        )
        parser.add_argument(
                '--stall-timeout',
                type=float,
                default=1.5,
                help='高出力時のスタック検知停止時間 [s]（0 で無効、既定: 1.5）',
        )
        parser.add_argument('--left-fwd', '--ain1', dest='left_fwd', type=int, default=27, help='左モータ前進側 BCM (実機 BOUT2/BIN2=27)')
        parser.add_argument('--left-bwd', '--ain2', dest='left_bwd', type=int, default=26, help='左モータ後退側 BCM (実機 BOUT1/BIN1=26)')
        parser.add_argument('--right-fwd', '--bin1', dest='right_fwd', type=int, default=5, help='右モータ前進側 BCM (実機 AOUT2/AIN2=5)')
        parser.add_argument('--right-bwd', '--bin2', dest='right_bwd', type=int, default=6, help='右モータ後退側 BCM (実機 AOUT1/AIN1=6)')
        return parser

def load_calibration_from_args(parser, args):
        """ CLI 引数から VehicleCalibration を読み込む """
        if not (0.0 < args.speed_scale <= 1.0):
                parser.error('--speed-scale は 0.0 より大きく 1.0 以下で指定してください')
        if args.duration is not None and args.duration <= 0.0:
                parser.error('--duration は正の数を指定してください')
        if args.start_delay < 0.0:
                parser.error('--start-delay は 0 以上を指定してください')
        if not (0.0 < args.base_speed <= 1.0):
                parser.error('--base-speed は 0.0 より大きく 1.0 以下で指定してください')
        if not (0.0 <= args.min_speed <= args.base_speed):
                parser.error('--min-speed は 0.0 以上かつ --base-speed 以下で指定してください')
        if args.kp < 0.0 or args.ki < 0.0 or args.kd < 0.0:
                parser.error('--kp, --ki, --kd は 0 以上を指定してください')
        if args.loop_hz <= 0.0:
                parser.error('--loop-hz は正の数を指定してください')
        if args.stall_timeout < 0.0:
                parser.error('--stall-timeout は 0 以上を指定してください')
        if args.calibration is not None and (
                args.motor_calibration is not None or args.sensor_calibration is not None
        ):
                parser.error('--calibration と --motor-calibration / --sensor-calibration は同時に指定できません')

        try:
                if args.calibration is not None:
                        return VehicleCalibration.from_json(args.calibration)
                if args.motor_calibration is not None or args.sensor_calibration is not None:
                        return build_vehicle_calibration(
                                motor_path=args.motor_calibration,
                                sensor_path=args.sensor_calibration,
                                sensor_bounds=args.sensor_bounds,
                                motor_pwm=args.motor_pwm,
                        )
        except (OSError, ValueError, KeyError) as exc:
                parser.error('キャリブレーションの読み込みに失敗しました: {}'.format(exc))
        return VehicleCalibration.identity()

def wait_start_delay(stop_event, delay_s, *, poll_interval=0.25, clock=time.monotonic):
        """ 走行開始前に指定秒数待機する（中断時は False を返す） """
        if delay_s <= 0.0:
                return not stop_event.is_set()
        deadline = clock() + delay_s
        while not stop_event.is_set():
                remaining = deadline - clock()
                if remaining <= 1e-9:
                        return True
                if stop_event.wait(min(poll_interval, remaining)):
                        return False
        return False

def wait_for_stop(stop_event, *, duration_s=None, poll_interval=0.25, check_errors=None, clock=time.monotonic):
        """ 停止イベントまたは指定走行時間の満了まで待機する """
        deadline = (clock() + duration_s) if duration_s is not None else None
        while not stop_event.is_set():
                if check_errors is not None:
                        check_errors()
                if deadline is not None:
                        remaining = deadline - clock()
                        if remaining <= 1e-9:
                                stop_event.set()
                                return 'duration'
                        wait_s = min(poll_interval, remaining)
                else:
                        wait_s = poll_interval
                stop_event.wait(wait_s)
        if check_errors is not None:
                check_errors()
        return 'stopped'

def main(argv=None):
        """ メイン関数 """
        parser = build_parser()
        args = parser.parse_args(argv)
        calibration = load_calibration_from_args(parser, args)

        # モータードライバ接続ピン（実機配線: 左=B側 BOUT2(+)/BOUT1(-)=27/26, 右=A側 AOUT2(+)/AOUT1(-)=5/6）
        LEFT_PINS = (args.left_fwd, args.left_bwd)
        RIGHT_PINS = (args.right_fwd, args.right_bwd)

        # A/D変換チャネル数
        NUM_CH = 4

        # 追加機能: CSVと実行ログの保存先を用意する。
        extra_cols = ('error', 'state', 'rpm_left', 'rpm_right') if args.control == 'pid' else ()
        run_logger = RunLogger(log_dir=args.log_dir, extra_columns=extra_cols)
        motors = None
        photorefs = []
        enc_left = None
        enc_right = None
        recording_started = False
        stop_event = Event()
        previous_sigterm = signal.getsignal(signal.SIGTERM)
        signal.signal(signal.SIGTERM, lambda _signum, _frame: stop_event.set())
        lf = None
        try:
                run_logger.log.info('Program started')
                run_logger.log.info('Control mode: %s', args.control)
                run_logger.log.info('Motor pins: left=%s, right=%s', LEFT_PINS, RIGHT_PINS)
                run_logger.log.info('Speed scale: %.3f', args.speed_scale)
                for line in calibration.summary_text().splitlines():
                        run_logger.log.info('%s', line)
                motors = Robot(left=LEFT_PINS, right=RIGHT_PINS) #, \
                               # pwm=True)
                motors.stop()

                # フォトリフレクタ（複数）設定（A/D変換）
                for idx in range(NUM_CH):
                        photorefs.append(MCP3004(channel=idx))
                initial_values = [ pr.value for pr in photorefs ]
                run_logger.log.info('Sensors initialized: %s', initial_values)

                if args.control == 'pid' and not args.no_encoders:
                        enc_left = EncoderReader(args.enc_left)
                        enc_right = EncoderReader(args.enc_right)
                        run_logger.log.info('Encoders initialized: left=BCM%d, right=BCM%d', args.enc_left, args.enc_right)

                if args.control == 'matrix':
                        lf = LineFollower(
                                photorefs,
                                run_logger,
                                motors,
                                stop_event,
                                calibration=calibration,
                                speed_scale=args.speed_scale,
                        )
                else:
                        controller = PIDLineController(
                                calibration=calibration,
                                kp=args.kp,
                                ki=args.ki,
                                kd=args.kd,
                                base_speed=args.base_speed,
                                min_speed=args.min_speed,
                                speed_scale=args.speed_scale,
                                lift_stop_enabled=not args.no_lift_stop,
                                speed_fb_enabled=args.speed_fb and (not args.no_encoders),
                                stall_timeout_s=args.stall_timeout,
                        )
                        run_logger.log.info(
                                'PID params: kp=%.3f ki=%.3f kd=%.3f base=%.2f min=%.2f hz=%.1f speed_fb=%s lift_stop=%s',
                                args.kp, args.ki, args.kd, args.base_speed, args.min_speed,
                                args.loop_hz, controller.speed_fb_enabled, controller.lift_stop_enabled,
                        )

                if args.start_delay > 0.0:
                        print('走行開始まで {:.1f} 秒待機します...'.format(args.start_delay), flush=True)
                        run_logger.log.info('Waiting start delay: %.2f s', args.start_delay)
                        wait_start_delay(stop_event, args.start_delay)

                def _check_errors():
                        if lf is not None and lf.error is not None:
                                raise RuntimeError('Sensor or control loop failed') from lf.error
                        if run_logger.error is not None:
                                raise RuntimeError('CSV logging failed') from run_logger.error

                if not stop_event.is_set():
                        # 待機中の車体設置等で拾ったエッジを破棄してから走行・記録を開始する。
                        if enc_left is not None:
                                enc_left.reset()
                        if enc_right is not None:
                                enc_right.reset()
                        # センサー・モーターの準備後に記録を開始し、走行データの時刻計測を始める。
                        run_logger.start()
                        recording_started = True
                        run_logger.log.info(
                                'Driving started (duration=%s)',
                                '{:.2f} s'.format(args.duration) if args.duration is not None else 'unlimited',
                        )

                        if args.control == 'matrix':
                                motors.source = lf.line_follow()
                                reason = wait_for_stop(
                                        stop_event,
                                        duration_s=args.duration,
                                        check_errors=_check_errors,
                                )
                                if reason == 'duration':
                                        run_logger.log.info('Driving duration reached (%.2f s); stopping', args.duration)
                        else:
                                period_s = 1.0 / args.loop_hz
                                t_start = time.monotonic()
                                prev_t = t_start
                                next_tick = t_start
                                deadline = (t_start + args.duration) if args.duration is not None else None
                                while not stop_event.is_set():
                                        now = time.monotonic()
                                        if deadline is not None and now >= deadline:
                                                run_logger.log.info('Driving duration reached (%.2f s); stopping', args.duration)
                                                stop_event.set()
                                                break
                                        dt = now - prev_t
                                        prev_t = now
                                        raw_vec = [ float(pr.value) for pr in photorefs ]
                                        rpm_l = enc_left.read_rpm(now=now) if enc_left is not None else None
                                        rpm_r = enc_right.read_rpm(now=now) if enc_right is not None else None

                                        res = controller.step(
                                                raw_vec,
                                                dt,
                                                rpm_left=rpm_l,
                                                rpm_right=rpm_r,
                                                now=now,
                                        )
                                        motors.value = (res['left'], res['right'])
                                        run_logger.record(
                                                res['norm_sensors'],
                                                res['left'],
                                                res['right'],
                                                extra=(
                                                        '{:.4f}'.format(res['error']),
                                                        res['state'],
                                                        '{:.2f}'.format(rpm_l if rpm_l is not None else 0.0),
                                                        '{:.2f}'.format(rpm_r if rpm_r is not None else 0.0),
                                                ),
                                        )
                                        if res['should_stop']:
                                                motors.stop()
                                                msg = 'Safety stop triggered: {} ({})'.format(res['stop_reason'], res['state'])
                                                print(msg, flush=True)
                                                run_logger.log.warning('%s', msg)
                                                stop_event.set()
                                                break
                                        _check_errors()
                                        next_tick += period_s
                                        wait_s = next_tick - time.monotonic()
                                        if wait_s > 0.0:
                                                stop_event.wait(wait_s)
        except KeyboardInterrupt:
                run_logger.log.info('KeyboardInterrupt received')
        except Exception:
                run_logger.log.exception('Program failed')
                raise
        finally:
                stop_event.set()
                for dev in (motors,):
                        if dev is not None:
                                try:
                                        dev.stop()
                                        run_logger.log.info('Motors stopped')
                                except Exception:
                                        run_logger.log.exception('Failed to stop motors')
                for dev in [enc_left, enc_right, *photorefs, motors]:
                        if dev is not None:
                                try:
                                        dev.close()
                                except Exception:
                                        run_logger.log.exception('Failed to close device')
                try:
                        # 追加機能: CSVを確定してから、そのCSVを使って走行グラフを作る。
                        run_logger.stop_recording()
                        if recording_started and not args.no_plot:
                                try:
                                        graph_path = plot_run_log(run_logger.csv_path)
                                except (OSError, CalledProcessError):
                                        run_logger.log.exception('Automatic graph generation failed')
                                        print('グラフの自動作成に失敗しました。実行ログを確認してください。', file=sys.stderr)
                                else:
                                        run_logger.log.info('Graph saved: %s', graph_path)
                                        print('グラフを保存しました: {}'.format(graph_path))
                finally:
                        try:
                                run_logger.close()
                        finally:
                                signal.signal(signal.SIGTERM, previous_sigterm)

if __name__ == '__main__':
        main()
