# /cmd_vel 応答試験：PID / ADRC 制御状態付きデータ収集

対象：`zlac_can_bringup` の `main`（スクリプト `scripts/run_cmdvel_trial.py`）。モータ制御器は別端末の `ros2_control_node` で稼働していることを前提とする。

## 1. 機能・保存形式

従来どおり `--linear`, `--angular`, `--duration`, `--arm` を指定し、/cmd_vel を20 Hzで送信する。終了時に /cmd_vel=0 を送信し、既定で3秒の停止応答を記録する。別ノードの /cmd_vel 競合、/joint_states タイムアウト、車輪周速度1.5 m/s以上で試験を中断する。制御器の起動やモード変更はしない。

**追加機能:** 起動済みの `ros2_control_node` プロセスの `ZLAC_CONTROL_MODE` 環境変数（記録プログラム自身の環境変数ではない）を読み取る。見つからない場合はインストール済みURDFの制御モード既定値を参照するが、根拠・不確実性をJSONに残す。**実行されたプラグインのコンパイル済み制御モードを直接取得する機構ではない**ため、起動ログのマーカーによる照合も行うこと。複数の`ros2_control_node`を検出した場合は安全上試験を拒否する。

| 保存ファイル | 主な内容 |
| --- | --- |
| `commands.csv` | 指令時刻、`v_ref`, `omega_ref` |
| `joint_states.csv` | 車輪角速度・位置、実電流、車輪由来の機体速度 |
| `odom.csv` | オドメトリXY位置と姿勢、速度 |
| `metadata.json` | モード判定結果・判定根拠、コントローラPID/再起動判定、URDFパラメータ、ゲイン・制限、サンプル数、RMSE、停止/異常状態 |
| `hardware_controller_200hz.csv` | 制御器が出力した**累積**CSVのコピー（入手可能時） |
| `hardware_trial_200hz.csv` | 試験開始前の記録済みファイル末尾以後に追加された**おおよその試験区間**のCSV（入手可能時） |

内部CSVは選択した制御モードの実データをそのままコピーする。PIDの積分状態・微分フィルタ値、ADRCのESO推定速度・推定外乱、左右指令電流・実電流、安全ラッチ等は、それぞれ対応した列を持つ。**PIDの`hat_d_*`列はESO推定値ではない。** ハードウェアログがないと積分状態・ESOの実記録は取得できない。

ログファイルは制御器の起動時から追記される場合があり、試験専用抽出の先頭境界はC++の出力バッファ処理により厳密ではない。C++の `time_s` とROSレコーダの `t_s` は同じ時間原点を共有しない。単純結合せず、必要なら信号変化の時刻で別途同期する。

### 対応制御モードと自動ログ選択

| `ZLAC_CONTROL_MODE` | 実測電流/内部状態の保存元 |
| --- | --- |
| `mimo_pid_no_breakaway` | `/tmp/mimo_pid_no_breakaway_200hz.csv` |
| `mimo_ladrc_no_breakaway_actual_current` | `/tmp/mimo_ladrc_no_breakaway_actual_current_200hz.csv` |
| `mimo_ladrc_no_breakaway` | `/tmp/mimo_ladrc_no_breakaway_200hz.csv` |
| `mimo_pid_torque` | `/tmp/mimo_pid_track_200hz.csv` |
| `mimo_ladrc_torque` | `/tmp/mimo_ladrc_track_200hz.csv` |
| `pid_torque` / `ladrc_torque` | `/tmp/pid_track_200hz.csv` / `/tmp/ladrc_track_200hz.csv` |
| `velocity` | 200 Hz外部電流制御CSVなし。ROSデータのみ。 |

ファイルが存在しない、今回の試験で更新されていない、ヘッダーが期待と異なる、コントローラプロセスが再起動した場合は不正なCSVをコピーせず`hardware_csv.reason`に理由を記録する。

## 2. 更新・ビルド

試験ノード、モータ制御を停止した状態で変更する。

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws/src/zlac8015d_can_bringup
git switch main
git pull --ff-only origin main

python3 -m unittest discover -s tests -p 'test_cmdvel_trial*.py' -v

cd ~/ros2_ws
colcon build --packages-select zlac_can_bringup --symlink-install
source install/setup.bash
```

PID/LADRCハードウェア側は対応する実験ブランチ `experiment/mimo-ladrc-no-breakaway-actual-current-eso` のビルドを利用する。READMEの記載だけではプラグイン更新は完了しないので、ハードウェアも別途ビルドしておく。

## 3. 起動（端末1、必要な安全確認後のみ）

PID実験：

```bash
ZLAC_CONTROL_MODE=mimo_pid_no_breakaway \
  ros2 launch zlac_can_bringup zlac_can_bringup.launch.py
```

ADRC実験（別起動）：

```bash
ZLAC_CONTROL_MODE=mimo_ladrc_no_breakaway_actual_current \
  ros2 launch zlac_can_bringup zlac_can_bringup.launch.py
```

**同時に起動しない。** PIDなら `MIMO_PID_NO_BREAKAWAY_ZERO_REFERENCE_20261126_R1`、ADRCなら `MIMO_LADRC_ZERO_REFERENCE_CLOSED_LOOP_20261125_R1` の起動ログと実際の稼働状況を確認する。

## 4. 試験（端末2、元のコマンドのまま）

```bash
ros2 run zlac_can_bringup run_cmdvel_trial.py \
  --linear 1.0 --angular 0.0 --duration 5.0 --arm
```

出力先：`~/ros2_ws/mimo_cmdvel_trials/YYYYMMDDTHHMMSSZ_v..._w..._00/`。各試験で必ず一意のフォルダーが作られる。

### 任意の検証オプション

```bash
# プロセス環境と異なれば、走行前に拒否
ros2 run zlac_can_bringup run_cmdvel_trial.py \
  --linear 0.1 --angular 0.0 --duration 3.0 \
  --control-mode mimo_pid_no_breakaway --arm

# 既定の自動選択が使えない場合のみパスを手動指定
ros2 run zlac_can_bringup run_cmdvel_trial.py \
  --linear 0.1 --angular 0.0 --duration 3.0 \
  --hardware-log /tmp/mimo_pid_no_breakaway_200hz.csv --arm
```

`--control-mode` はオペレーターの申告であり、プラグイン実行状態の直接証明ではない。モードとログの取り違えを避けるには起動識別ログも保存すること。

## 5. 注意点

- 空転・車輪浮上試験のエンコーダ速度は地上に対する移動速度の真値ではない。
- ADRCとPIDでゲイン調整・物理条件・指令系列を記録し、同一条件・評価窓を用いて比較すること。
- 実機の停止を保証するのはROSの0速度指令ではなく、別系統の適切な非常停止装置である。
- 初回は車輪浮上・低速から検証し、指令競合・車輪拘束・転倒リスクを避けること。


---

## GPS対応版：run_cmdvel_trial_gps.py

元の `run_cmdvel_trial.py` は変更せず、別のROS 2実行ファイルとして追加しています。既存の試験中の安全監視、`/cmd_vel`の送信、`/odom`（ホイールオドメトリー）、`/joint_states`、PID/ADRCのハードウェアCSV、メタデータ保存は元の実装を継承します。

**前提：** RTK-GNSS側で `/odom/UM982` が **`nav_msgs/msg/Odometry`** として公開されている必要があります。添付のUM982 Pythonライブラリでは `/gps_raw` を `std_msgs/msg/String` として公開する例がありますが、`/odom/UM982` を生成するROSノードそのものは含まれていません。変換ノードは既存環境で別途起動してください。

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 topic type /odom/UM982
ros2 topic hz /odom/UM982

# 別端末で制御器とRTK-GNSS側の既存ノードを起動した状態で：
ros2 run zlac_can_bringup run_cmdvel_trial_gps.py \
  --linear 0.2 --angular 0.0 --duration 5.0 --arm
```

| 保存ファイル | データ |
| --- | --- |
| `commands.csv` | 指令並進速度と旋回角速度、送信時刻 |
| `joint_states.csv` | 車輪角速度・位置・実電流 |
| `odom.csv` | 既存の `/odom`（ホイールオドメトリー） |
| `gps_odom.csv` | `/odom/UM982` の生のオドメトリー（位置・姿勢・速度・共分散・ヘッダ時刻・フレーム名・受信時刻） |
| `gps_raw.csv` | `/gps_raw` の受信文字列。任意、トピックがなければヘッダのみ |
| `metadata.json` | GPS受信数、受信時間の空白区間、フレーム名、従来の制御モード・RMSEなど |
| `hardware_controller_200hz.csv`, `hardware_trial_200hz.csv` | PID/LADRC内部CSV（存在・検証できる場合） |


### 計測後のCSV自動品質検査

GPS対応版 `run_cmdvel_trial_gps.py` は、走行と停止後観測が終了し、すべてのCSVとハードウェアCSVのコピー処理が完了した後、`trial_data_quality.py` で品質検査します。通常の実験コマンドに追加オプションは不要です。**元の `run_cmdvel_trial.py` にはこの処理を追加していません。**

| 追加ファイル | 内容 |
| --- | --- |
| `quality_report.json` | 総合判定、検査項目、各試行のサンプル数・移動量・GPS更新ギャップ |
| `quality_checks.csv` | 判定（PASS / WARN / FAIL）、チェック識別子、理由 |
| `metadata.json` 内の `quality_check` | 品質判定、レポートファイル名とチェック件数 |

チェック対象は必須CSVの存在・列・行数・数値と時刻順序、走行中のGPS・ホイールオドメトリー受信数、GPSヘッダ時刻、NMEA GGA品質、PID/ADRC内部CSVの保存などです。特に、**直進中にホイールオドメトリーが0.5 m以上移動しているのにGPS位置変化総量が0.05 m未満の場合をFAIL**とします。GPS生のGGA座標が直進中に固定されている場合も検出します。閾値は保守的な初期値であり、環境に応じて検証してください。

超信地旋回ではGPSアンテナ中心のXY位置がほぼ一定でも正常な場合があるため、**旋回中の位置不変だけではFAILにしません**。一方、GPS方位が変化しない場合にはWARNを出します。GPSの姿勢が元々更新されない方式ではこのWARNを評価目的に合わせて解釈してください。

出力の読み方：
- `PASS`：これらのデータ整合性チェックで明らかな問題なし（位置精度やRTK FIXの保証ではない）。
- `WARN`：任意GPS生データなし、GPS方位固定、内部ログ欠損など、個別の確認が必要。
- `FAIL`：必須データ欠損、CSV形式・時刻異常、直進中のGPS位置固定など。該当データを軌跡比較に使う前に原因を調査する。

試験の `completed` と品質判定は**独立**です。品質がFAILでも、既に終了した試験の状態を `aborted` に書き換えたり、停止動作を再実行したりしません。終了後に端末へ `[GPS QUALITY] FAIL ...` 等が表示されます。

オフライン単体テスト：

```bash
cd ~/ros2_ws/src/zlac8015d_can_bringup
python3 -m unittest discover -s tests -p 'test_trial_data_quality.py' -v
```

過去に保存した試行フォルダを後から再検査する場合：

```bash
python3 ~/ros2_ws/src/zlac8015d_can_bringup/scripts/trial_data_quality.py \
  ~/ros2_ws/mimo_cmdvel_trials/<試行フォルダ名>
```

このコマンドも `quality_report.json` と `quality_checks.csv` を作成または更新します。再検査後の最新判定はレポートを参照してください。

GPS関連オプション：`--gps-topic /odom/UM982`、`--gps-raw-topic /gps_raw`、`--gps-wait 12`、`--gps-timeout 2`。GPSを使用しないことを明示して試験を進めたい場合のみ `--allow-missing-gps`。GPSの生メッセージ記録を不要にするなら `--gps-raw-topic ""`。

GPS版は走行開始前にGPSオドメトリーの有効なXY位置を2件以上受信し、直近2秒以内に有効データがあることを要求します。GPSが途絶えた場合でも、走行中の速度制御は変更せず、既存の車輪速度・トピック競合に関する安全停止条件を継承します。GPS断により自動停止する機能ではありません。

**座標と時間の注意：** `odom.csv` と `gps_odom.csv` はそれぞれ到着したメッセージをそのまま保存します。`t_s` と `epoch_s` はレコーダの受信時間、`header_sec` と `header_nanosec` は送信元のROSヘッダ時刻です。`frame_id` やGPS原点と車輪オドメトリーの原点が異なる場合、両CSVの `x_m,y_m` をそのまま引き算・重ね描きせず、適切な座標変換を行ってください。`nav_msgs/msg/Odometry` 自体はRTK Fix/Float状態を保証しません。必要なら `/gps_raw` やGNSS側の品質情報を併用してください。

元の `run_cmdvel_trial.py` と同様、このスクリプトは `/cmd_vel` を実際に配信します。既存の自律走行・経路追従ノードが同じトピックを発行しているときは実行しないでください。
