# 引き継ぎコンテキスト: 新潟大学「電子情報通信設計製図」Group 13 ライントレースカー

最終更新: 2026-12-11

## 1. プロジェクト概要・環境・厳守制約

- **対象機体**: Raspberry Pi Zero 2 W 搭載ライントレースカー（ディスプレイ・キーボード・マウス非接続のヘッドレス運用）
- **SSH 接続**: Windows PowerShell から `ssh car13main`（`~/.ssh/config` に公開鍵認証設定済み、ユーザー `group13`。※パスワードは記載しない・自動入力しない）
- **開発 PC**: Windows / PowerShell 5.1（`&&` / `||` 非対応のため `;` と `$LASTEXITCODE` を使用）
- **役割分離方針**:
  - **Raspberry Pi (`car13main`)**: 計測・走行の軽量実行のみ（標準ライブラリ + `gpiozero`）。`~/EicDesignLab/dev13/` には案内用 `README.md` と `pi/` の軽量スクリプトのみ置く。HTML / PDF / 作図スクリプト / 過去データ（CSV・PNG・ZIP）は送らない。
  - **Windows PC**: NumPy / Matplotlib によるグラフ描画、マニュアル生成、データ保管、Git 管理。

### リポジトリ構成と厳守ルール
1. **正本（Single Source of Truth / Push 先）**:
   - パス: `C:\Users\Owner\Desktop\2026講義資料\設計\LineTraceCar_Group13_Github`
   - Remote `origin`: `https://github.com/HondaEnlightea/LineTraceCar_Group13_Github.git`
   - 構成: `pi/characterization/`, `pi/driving/`, `pc/`, `docs/`, `data/` (`logs/`, `rotary_20261028/`, `samples/`), `reference/`, `tests/`
   - 現在状態（2026-12-11 更新）: エンコーダ左右修正（`左=BCM22, 右=BCM17`）3 ファイルおよび `docs/HANDOFF.md` を `main` へコミット済み。
2. **教員共有リポジトリ（Push 厳禁・上流編集厳禁）**:
   - パス: `C:\Users\Owner\Desktop\2026講義資料\設計\EicDesignLab`（`origin` = `https://github.com/msiplab/EicDesignLab.git`, `dev` ブランチ）
   - **禁止**: `origin` への Push、PR 作成、および既存教員ファイル（`rotary_encoder_value_loop.py` 等）の変更。
   - また、`EicDesignLab/mbd_phs5/` にユーザー作業中ファイルがあるため触れないこと。
   - 今後の開発は `LineTraceCar_Group13_Github` を正本とし、`EicDesignLab/dev13/` は必要時のみ同期する（二重管理ドリフト防止）。

---

## 2. 確定済みハードウェア仕様・ピン割り当て

| 系統 | 機能 | BCM (`GPIO`) | Pi 物理ピン | 状態・備考 |
|---|---|---:|---:|---|
| モータ (`DRV8835` **B側**) | **左モータ** `BIN2`(+) / `BIN1`(-) | **`27` / `26`** | 13 / 37 | ✅ 2026-12-11 片輪確認済み（`left=(27, 26)` で前進、左エンコーダ `L=40, R=0`。※Fritzing 上の旧 `GPIO17` 記載要修正） |
| モータ (`DRV8835` **A側**) | **右モータ** `AIN2`(+) / `AIN1`(-) | **`5` / `6`** | 29 / 31 | ✅ 2026-12-11 片輪確認済み（`right=(5, 6)` で前進、右エンコーダ `L=12, R=37`） |
| モータ (`DRV8835`) | `MODE` / `VCC` / `VM` | `GND` / `3.3V` / `3V電池` | — | IN/IN モード（`gpiozero.Robot` 対応） |
| エンコーダ（単相, `CPR=32`） | **左エンコーダ** | **`22`** | **15** | ✅ 2026-12-09 に左右入れ替え修正・実機確認済み |
| エンコーダ（単相, `CPR=32`） | **右エンコーダ** | **`17`** | **11** | ✅ 2026-12-09 に左右入れ替え修正・実機確認済み |
| フォトリフレクタ (`MCP3004`, 14ピン) | `CH0..3` | SPI0 (`CE0`) | — | `ch0=左外(1番)`, `ch1=左内(2番)`, `ch2=右内(3番)`, `ch3=右外(4番)`。LED `330Ω`、受光エミッタ `10kΩ`（白で電圧上昇） |
| `MCP3004` SPI0 | `CS(8)`/`DIN(9)`/`DOUT(10)`/`CLK(11)` | `8`/`10`/`9`/`11` | 24/19/21/23 | ✅ `CS` が `BCM14` 誤接続だったのを `BCM8` へ修正し、4ch 正常読み取り確認済み（2026-12-11） |
| `MCP3004` 電源 | `VDD(14)`/`VREF(13)` / `DGND(7)`/`AGND(12)` | `3.3V` / `GND` | 1(or17) / GND | ✅ 電圧降下解消・SPI 通信疎通確認済み |
| 電源ボタン (`S1`) | シャットダウンボタン | `3` | 5 | `eiclab_shutdown_button.py`（長押し 2 秒） |

※ 教員既存ファイル `EicDesignLab/rotary_encoder_value_loop.py` は未変更のため旧ピン設定（`左=17, 右=22`）のまま残っている点に注意。

### 車体物理寸法（2026-12-11 メモ）

| 項目 | 実測値 | mm 換算 | 備考・導出値 |
|---|---:|---:|---|
| 駆動輪間隔（トレッド幅） | `10.0 cm` | `100 mm` | 車体中心から左右各 `±5.0 cm` |
| 内側センサ〜駆動輪中心（車体の長さ基準） | `15.0 cm` | `150 mm` | `ch1(左内)`, `ch2(右内)` |
| 外側センサ〜駆動輪中心 | `13.5 cm` | `135 mm` | `ch0(左外)`, `ch3(右外)`（内側より `1.5 cm` 駆動輪寄り） |
| 内側センサ間隔（`ch1`–`ch2`） | `2.4 cm` | `24 mm` | 車体中心から左右各 `±1.2 cm` |
| 外側センサ間隔（`ch0`–`ch3`） | `7.0 cm` | `70 mm` | 車体中心から左右各 `±3.5 cm`（片側の内外センサ横間隔は `2.3 cm`） |

- **座標整理（参考）**: 駆動輪車軸中心を原点 `(0, 0)`（前方を `+x`、右方を `+y`）とし、センサ〜駆動輪中心の距離を車体前後方向の投影距離とみなすと、各センサ位置は `ch0(左外)=(13.5, -3.5)`, `ch1(左内)=(15.0, -1.2)`, `ch2(右内)=(15.0, +1.2)`, `ch3(右外)=(13.5, +3.5)` [cm]。
- **制御設計向けメモ**: 実測の横方向位置比（外側/内側）は `3.5 / 1.2 ≈ 2.92`（現行 `pi/driving/line_follower_controller.py` の既定 `weights=(-2.0, -0.5, 0.5, 2.0)` は比 `4.0`）。
- **未記録・要確認事項**:
  - 「駆動輪中心まで」の計測基準が「車軸線からの前後方向距離」か「車軸中点からの直線距離」か未確認（直線距離の場合、外側センサの前後投影距離は `√(13.5² - 3.5²) ≈ 13.04 cm`）。
  - 速度・距離換算や動力学モデルに必要な「タイヤ外径」「車体質量・重心位置」「コースのライン幅」は未記録。

---

## 3. これまでの検討事項・確定済みステータス

1. **実機デプロイ済みスクリプト（`car13main:~/EicDesignLab/dev13/pi/`）**:
   - ✅ 2026-12-11 16:00 時点で全 7 本の Python ファイル（`measure_motor_characteristics.py`, `measure_sensor_characteristics.py`, `calibration_profile.py`, `line_follower_controller.py`, `eiclab_line_follower_advanced.py`, `eiclab_line_follower_log.py`, `rotary_encoder.py`）および `vehicle_calibration.json`（= `data/logs/vehicle_calibration_20261211.json`）がローカル正本と SHA-256 完全一致であることを確認済み。
   - `~/EicDesignLab/dev13/README.md`（GitHub URL と PC/Pi 役割分担の案内）配置済み。
2. **自動起動サービス状態**:
   - `linefollower.service`（`eiclab_line_follower_advanced.py`）が `GPIO5,6,26,27` を占有して `GPIO busy` を起こしていたため、`sudo systemctl disable --now linefollower.service` で停止・自動起動解除済み（`inactive`）。
   - 走行試験で自動起動に戻す場合のみ `sudo systemctl enable --now linefollower.service` を実行。
3. **モータ・エンコーダ（✅ 回転方向・左右対応修正済み）**:
   - エンコーダは単相のため回転数（絶対値）のみ計測可能。
   - **2026-12-11 14:27 確定**: 実機配線は `DRV8835` **B側（`BOUT2`=`+`）が左モータ**・**A側（`AOUT2`=`+`）が右モータ**になっていたため、旧デフォルト `left=(6,5), right=(26,27)` では左右かつ前後が逆になっていた。
   - `Robot(left=(27, 26), right=(5, 6))` での片輪テストにより、**左（`L=40, R=0`）・右（`L=12, R=37`）の順で正しく前進回転**することを確認し、全実機スクリプト（`measure_motor_characteristics.py`, `measure_sensor_characteristics.py`, `eiclab_line_follower_advanced.py`）のデフォルト値を根本修正した。
   - 2026-12-11 計測済みデータ: `motor_char_20261211_133703`（`0.15..1.00` 上昇・下降、`deadband=0.15`, `scale=(L:0.9328, R:1.0)`）および `motor_char_20261211_141742`（`--full-step` 3回、`t63=(L:0.111s, R:0.107s)`, `scale=(L:0.9364, R:1.0)`）。
4. **フォトリフレクタ・`MCP3004`（✅ 計測・校正統合済み）**:
   - 2026-12-11 `sensor_char_20261211_141147`（実コース黒白＋外乱光）計測完了。全 4ch とも白>黒で正常（ただし `ch3(右外)` は白 `0.665` と他 `0.87〜0.91` より低め）。
   - `data/logs/vehicle_calibration_20261211.json` を生成済み。
5. **調整済み PID 3 条件比較結果（2026-12-11、共通条件 `kp=0.16, kd=0.012, base=0.58, min=0.33`）**:
   - **① 無補正（`run_20261211_155555`）**: `ch3` 感度低下と左モータ過速により直線でも左外 `ch0` へオフセット走行（直線 `true_err=-0.279` / `ch0=0.540`）、カーブ最大 `true_err=+1.982`（全区間 `+2.000`）、全区間 `true_err RMS=1.000`（先頭 28s `0.932`）、推定 1 周 `9.18 s`（全区間 `9.04 s`）。
   - **② 静特性補正のみ（`run_20261211_155439`, 現既定・最良）**: `true_err` 範囲 `-0.145 .. +1.255`、零交差 `2` 回、`true_err RMS=0.780`、`ch0` 黒滞在 `0.0%`、推定 1 周 `9.26 s`（120 rpm 平均級・最安定）。
   - **③ 静特性＋速度 PI（`run_20261211_160518`, `--speed-fb`）**: 線形 `target_cmd * max_common_rpm` 仮定が DC モータ非線形特性より低めに出るため直線で負トリム（`L=-0.045, R=-0.019`）が入り、カーブ慣性遅れと重なって右輪不感帯落ち `50.1%`・零交差 `23` 回・推定 1 周 `9.59 s` へ悪化（比較図: `data/logs/comparison_20261211_3modes.png`）。
6. **参考コードの扱い**:
   - `reference/eiclab_line_follower_pid.py`（実機 `line_follwer_pid` より回収）は未修正参考コードのため、そのまま実機へ入れず PID 設計の参考にのみ用いる。

---

## 4. 作業状況と次回以降の残タスク

### ✅ 2026-12-11 までに完了した作業
- Step 0: 実機 `~/EicDesignLab/dev13/pi/logs/*20261209*.csv` の旧デバッグ CSV を削除済み。
- Step 1〜4（主要試験）: センサ静特性（`141147`）・モータスイープ（`133703`）・モータ立ち上がり（`141742`）の実機計測・統合 JSON 生成・黒重心 PID 制御反映・実コースゲイン調整・3 条件比較走行（`155555`, `155439`, `160518`）および持ち上げ安全停止（`LIFT_STOP`）動作確認をすべて完了し、全ログと PNG グラフをローカルへ回収済み。

### ⏳ 次回以降の残タスク（優先度・任意区分）
- **任意の実機追加試験**:
  - センサ連続掃引（`--mode sweep`）とモータ駆動ノイズ確認（`--check-motor-noise`）
  - モータ定常・立ち上がりの「前進方向」での再計測（`133703`/`141742` は 14:27 の配線修正前＝逆転方向計測のため）
  - 全白ラインロスト復帰（`LOST_BACK_TURN` / `LOST_SPIN`）の実コース動作確認（単体テストは通過済み）
- **環境整備・メンテナンス**:
  - `systemd` 残骸整理（`BootCar.service` / `linefolloer.service` 整理、`shutdownbutton.service` の `/usr/local/sbin/eiclab_shutdown_button.py` 配置修復。※現状 S1 ボタンは無効のため必ず `sudo poweroff` を使用）
  - `~/EicDesignLab/run_logs/`（約 388 MB の旧実験ログ）の不要データ整理
  - `sudo systemctl enable --now linefollower.service`（必要な場合のみ自動起動を再有効化）
- **記録・ドキュメント整理**:
  - Fritzing 回路図の `BIN2`（`GPIO17` → `GPIO27`）およびエンコーダ（`GPIO22`, `GPIO17`）記載を更新。
  - 未記録物理寸法（タイヤ外径・車体質量・コース黒ライン幅）の実測・追記。
  - GitHub リポジトリ `LineTraceCar_Group13_Github` の公開範囲（Public / Private）と班員への権限設定。

---

## 5. 次の AI が厳守すべき注意点・ハマりどころ

1. **反復的な実機確認を AI 経由で行わない（重要）**
   - AI 経由の SSH 実行は毎回サンドボックス制限と承認往復が発生し、ユーザーに大きな手間をかける。
   - **実機での計測・通電の反復確認はユーザーが直接 PowerShell / SSH で実行できるコマンドを提示**し、AI は「コード設計・校正/PID 実装・回収データ解析・異常原因の切り分け」に注力すること。
2. **電源断ルール（SD カード破損防止）**
   - マイコン用電源（単3×3本 → TPS63000 5V）の直接遮断は厳禁。必ず `sudo poweroff`（または `BCM3` ボタン長押し / `--auto-poweroff`）後、**Pi 本体の緑色 LED 完全消灯を確認してから**電池を外す。
   - モータ用電源（単3×2本 → DRV8835 VM）のみ、緊急停止としていつでも切って安全。
3. **非対話 SSH と `sudo` の制約**
   - `measure_sensor_characteristics.py`（既定 `static` モード）および `measure_motor_characteristics.py`（`--yes` なし）は `input()` を待つため、非対話 SSH で走らせると `EOFError` になる。
   - `group13` の `sudo` はパスワード必須（`sudo -n` は失敗）。パスワードは`group13`
4. **Windows PowerShell 5.1 + `ssh.exe` の罠**
   - PowerShell 5.1 で `&&` / `||` は使えない（`;` を使う）。
   - PowerShell のシングルクォート引数 `'...'` を `ssh.exe` に渡す際、内部にダブルクォート `"` を含めると引数解釈が崩れるため避ける。
5. **走行制御 (`pi/driving/eiclab_line_follower_advanced.py` + `line_follower_controller.py`)**:
   - 2026-12-11 試走ログ（`run_20261211_143940.csv`）の解析により旧 `mat_A` がカーブ外れかけ時に加速＆旋回低下する構造欠陥を確認したため、既定制御を **黒重心 PID（D項 LPF 付き）＋カーブ連続減速＋ブレーキ→バック旋回→旋回探索復帰＋持ち上げ安全停止**（`--control pid`）へ刷新。
   - 2026-12-11 午後 実コース試走比較（`151840`〜`154447`）の結果、過大ゲインによる 2 Hz リミットサイクル解消およびカーブ失速防止のため、既定値を **`kp=0.16, ki=0.0, kd=0.012, base_speed=0.58, min_speed=0.33, speed_fb=False`**（有効化は `--speed-fb`）へ調整済み。
6. **未確認・保留事項**
   - **任意追加試験**: `--mode sweep` / `--check-motor-noise` / 前進方向モータ再計測 / 全白ラインロスト復帰 (`LOST_BACK_TURN`) 実機確認。
   - **速度 PI 改善案（将来拡張）**: `--speed-fb` を再活用する場合は、線形目標回転数ではなく `motor_char` スイープ補間マップ参照とカーブ減速中の不感帯下限クリップを追加する。
   - **`systemd` 残骸整理**: `BootCar.service`（`enabled` / `failed`）、`shutdownbutton.service`（`/usr/local/sbin/eiclab_shutdown_button.py` 不在で `failed`）、`linefolloer.service`（スペルミス）の整理。
   - GitHub リポジトリ `LineTraceCar_Group13_Github` の公開範囲（Public / Private）と班員への権限設定。
