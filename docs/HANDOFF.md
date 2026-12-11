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
| モータ (`DRV8835`) | 左 `AIN1` / `AIN2` | `6` / `5` | 31 / 29 | ✅ 動作確認・前進方向一致確認済み |
| モータ (`DRV8835`) | 右 `BIN1` / `BIN2` | `26` / **`27`** | 37 / 13 | ✅ 動作確認・前進方向一致確認済み（※Fritzing 回路図上のみ `GPIO17` 誤記のため要修正） |
| モータ (`DRV8835`) | `MODE` / `VCC` / `VM` | `GND` / `3.3V` / `3V電池` | — | IN/IN モード（`gpiozero.Robot` 対応） |
| エンコーダ（単相, `CPR=32`） | **左エンコーダ** | **`22`** | **15** | ✅ 2026-12-09 に左右入れ替え修正・実機確認済み |
| エンコーダ（単相, `CPR=32`） | **右エンコーダ** | **`17`** | **11** | ✅ 2026-12-09 に左右入れ替え修正・実機確認済み |
| フォトリフレクタ (`MCP3004`, 14ピン) | `CH0..3` | SPI0 (`CE0`) | — | `ch0=左外(1番)`, `ch1=左内(2番)`, `ch2=右内(3番)`, `ch3=右外(4番)`。LED `330Ω`、受光エミッタ `10kΩ`（白で電圧上昇） |
| `MCP3004` SPI0 | `CS(8)`/`DIN(9)`/`DOUT(10)`/`CLK(11)` | `8`/`10`/`9`/`11` | 24/19/21/23 | OS 側 `/dev/spidev0.0`, `0.1` 有効確認済み |
| `MCP3004` 電源 | `VDD(14)`/`VREF(13)` / `DGND(7)`/`AGND(12)` | `3.3V` / `GND` | 1(or17) / GND | 下記 `1.99V` 配線不良を修正済み（修正後の実測読み取り未実施） |
| 電源ボタン (`S1`) | シャットダウンボタン | `3` | 5 | `eiclab_shutdown_button.py`（長押し 2 秒） |

※ 教員既存ファイル `EicDesignLab/rotary_encoder_value_loop.py` は未変更のため旧ピン設定（`左=17, 右=22`）のまま残っている点に注意。

---

## 3. これまでの検討事項・確定済みステータス

1. **実機デプロイ済みスクリプト（`car13main:~/EicDesignLab/dev13/pi/`）**:
   - `measure_motor_characteristics.py`（`左=22, 右=17` 修正版を転送・`py_compile` 通過済み、ローカル単体テスト 13/13 OK）
   - `measure_sensor_characteristics.py`（`py_compile` 通過済み）
   - `~/EicDesignLab/dev13/README.md`（GitHub URL と PC/Pi 役割分担の案内）
2. **自動起動サービス状態**:
   - `linefollower.service`（`eiclab_line_follower_advanced.py`）が `GPIO5,6,26,27` を占有して `GPIO busy` を起こしていたため、`sudo systemctl disable --now linefollower.service` で停止・自動起動解除済み（`inactive`）。
   - 走行試験で自動起動に戻す場合のみ `sudo systemctl enable --now linefollower.service` を実行。
3. **モータ・エンコーダ（✅ 動作確認完了）**:
   - 2026-12-09 18:02 に `PWM=±0.40` 各 0.35 秒で確認済み（`+0.40`: L=74.96, R=69.61 rpm / `-0.40`: L=53.55, R=58.90 rpm）。
   - 左右タイヤの回転方向一致（`+0.40` で前進、`-0.40` で後退）もユーザー目視で確認済み。
4. **フォトリフレクタ・`MCP3004`（配線修正済み・実測未確認）**:
   - 2026-12-09 の実測では全 4ch が `raw=0`（`0.0005`）固定だったが、原因だった電源ラインの電圧降下（Pi 1番 `3.3V` に対し `MCP3004` とフォトリフレクタが `1.99V`）は**配線不良としてユーザー側で解決済み**。
   - 修正後の実機での出力確認はまだ未実施（次回の最初に実施）。
5. **参考コードの扱い**:
   - `reference/eiclab_line_follower_pid.py`（実機 `line_follwer_pid` より回収）は未修正参考コードのため、そのまま実機へ入れず PID 設計の参考にのみ用いる。

---

## 4. これからすべき作業（実行順 TODO）

### Step 0: 実機上の前回デバッグログ整理（最優先）
- 2026-12-09 の通電確認で溜まった確認用 CSV が本計測データに混ざるのを防ぐため、最初に削除する（Pi 側）:
  ```bash
  ls -la ~/EicDesignLab/dev13/pi/logs/
  rm -f ~/EicDesignLab/dev13/pi/logs/*20261209*.csv
  ```

### Step 1: フォトリフレクタ疎通・応答確認（Pi 側）
- 白紙・黒紙を近づけて 4ch の数値変動をリアルタイム確認（`--duration 0` は `Ctrl+C` まで連続表示）:
  ```bash
  cd ~/EicDesignLab
  python3 dev13/pi/measure_sensor_characteristics.py --mode sweep --duration 5 --interval 0.05
  ```

### Step 2: フォトリフレクタ精密計測＆校正ファイル作成（Pi 側・対話実行）
- 白路面・各 ch の黒紙／黒ライン・外乱光・モータ駆動ノイズを計測し、`calibration.json` と `summary.csv` を生成:
  ```bash
  python3 dev13/pi/measure_sensor_characteristics.py --include-ambient --check-motor-noise
  ```
- 続けて校正済み正規化値を確認しながら黒ライン横切り応答を取得:
  ```bash
  python3 dev13/pi/measure_sensor_characteristics.py --mode sweep --duration 15 --calibration dev13/pi/logs/sensor_char_YYYYMMDD_HHMMSS_calibration.json
  ```

### Step 3: モータ定常特性の本計測（Pi 側・必ず台上でタイヤを浮かせて実行）
- モータ用電池 ON・空転状態で上昇／下降スイープを実行（必要なら `--include-reverse` 追加）:
  ```bash
  python3 dev13/pi/measure_motor_characteristics.py --up-down --condition noload
  ```

### Step 4: PC 回収・グラフ確認・補正値組み込み・走行試験完了
1. Windows PowerShell でログ回収・グラフ生成:
   ```powershell
   cd C:\Users\Owner\Desktop\2026講義資料\設計\LineTraceCar_Group13_Github
   scp -r car13main:~/EicDesignLab/dev13/pi/logs/* .\data\logs\
   python pc\plot_characteristics.py data\logs\motor_char_YYYYMMDD_HHMMSS_summary.csv
   python pc\plot_characteristics.py data\logs\sensor_char_YYYYMMDD_HHMMSS_summary.csv
   python pc\plot_characteristics.py data\logs\sensor_sweep_YYYYMMDD_HHMMSS.csv --calibration data\logs\sensor_char_YYYYMMDD_HHMMSS_calibration.json
   ```
2. 得られた **センサ校正値（`white_mean`, `black_mean` による `[0, 1]` 正規化）** と **左右モータ補正係数（`Scale(L, R)` および不感帯考慮）** を走行プログラム（`pi/driving/`）へ組み込み、`car13main` へ転送して実コース走行試験を実施・完了する。
3. 走行ログは `pc/plot_eiclab_line_follower_log.py` で検証し、必要に応じて `sudo systemctl enable --now linefollower.service` で自動起動を復帰する。

### Step 5: リポジトリ整理・GitHub Push・回路図更新
- 次回取得する計測データ・校正済み走行コードをコミット＆`git push origin main`（`EicDesignLab` のリモートへの Push・PR は禁止）。
  - ※ 大量 PNG/ZIP による肥大化を防ぐため、試行錯誤用画像は `.gitignore` 運用を検討。
- Fritzing 回路図の `BIN2`（`GPIO17` → `GPIO27`）およびエンコーダ（`GPIO22`, `GPIO17`）記載を更新。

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
5. **未確認事項（次回最初に確認要）**
   - `1.99V` 配線修正後のフォトリフレクタ 4ch 実測値（正常な値域・白黒コントラスト・左右対称性が出るか）。
   - GitHub リポジトリ `LineTraceCar_Group13_Github` の公開範囲（Public / Private）と班員への権限設定。
