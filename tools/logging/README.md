# tools/logging

ログ収集・変換・可視化のホスト側ツールを配置します。

## 現在の内容

- `serial_capture_csv.py`: シリアル受信をCSVへ保存
- `analyze_trace_csv.py`: trace CSVをflags位相で要約（idle/forward/coast/reverse/smoke）
- `analyze_turn_csv.py`: F413ターン調整用に角速度積分・最終角度誤差・オーバーシュート等を要約
- `analyze_wall_end_csv.py`: F413壁切れの微分値・検出位置・次ターンまでの距離と90度ターン前後オフセットを要約
- `analyze_front_match_csv.py`: 前壁位置合わせテストの状態遷移・距離誤差・指令追従を要約
- `analyze_search_event_log.py`: 探索の区画判断・動作結果・壁切れ・前壁位置合わせ結果を要約
- `export_plotjuggler_csv.py`: FRAM trace CSVをPlotJugglerで読みやすいCSVへ変換
- `run_plotjuggler.sh`: CSV変換後、固定テンプレート付きでPlotJugglerを起動
- `render_search_dump.py`: F413 UART `@` の `[SEARCH-DUMP]` をASCII迷路へ変換
- `serial_terminal.py`: ST-LINK VCPなどで使うシンプルな対話式UART端末
- `serial_capture_csv.sh`: シェル版CSVキャプチャ
- `serial_minicom.sh`: minicomベース受信
- `serial_monitor.sh`: シンプル受信
- `visualizer/`: 可視化ツール一式（`run_visualizer.sh`, `web_visualizer.py`）

## デフォルト保存先

- `serial_capture_csv.py` / `serial_capture_csv.sh` の既定保存先は `tools/logging/logs` です。
- `web_visualizer.py` の既定ログフォルダも `tools/logging/logs` です。
- `MICROMOUSE_LOG_DIR` 環境変数を設定すると、そのパスを優先します。

## `serial_capture_csv.py` のコマンド送信

- スクリプト更新後は、受信中のdumpが完了してからCtrl+Cで終了し、
  `python3 tools/logging/serial_capture_csv.py` を再実行してください。
  起動中プロセスの処理はファイル更新だけでは切り替わりません。
  更新版は起動時に `CSV output : one file per run` と表示し、実行中のソース更新も警告します。
  自動再起動や起動時コマンドの再送信はしません。
- キャプチャ中に同じポートへUARTコマンドを送信できます（別シリアルモニタ不要）。
- 起動時に自動送信する場合: `python3 tools/logging/serial_capture_csv.py --send q,y,V`
- 起動後に手入力する場合: 実行中ターミナルで `q,y,V` と入力して Enter
- コマンドは半角ASCIIで入力してください（全角文字は送信せず警告表示します）。

## ST-LINK V3 MINIE VCPでのUART通信

F413の現行 `Debug-stm32f413` は `USART1` を `921600 8N1` で使います。ST-LINK V3 MINIEの `TX/RX/GND` を機体側UARTへ接続している場合、次でシリアル端末を開けます。

`NIGHTFALL_F413_UART_BAUD_RATE` をCMake cacheで変更した場合は、その値に合わせてください。

```bash
python3 tools/logging/serial_terminal.py
```

ポート候補を確認する場合:

```bash
python3 tools/logging/serial_terminal.py --list
```

ポートを明示する場合:

```bash
python3 tools/logging/serial_terminal.py --port /dev/cu.usbmodem112202
```

終了は `Ctrl-]` または `Ctrl-C` です。`tools/logging/serial_monitor.sh` と `tools/serial_monitor.sh` からも同じ端末を呼び出せます。

## `analyze_trace_csv.py` のディレクトリ指定

- `--expect x` / `--expect y` / `--expect z` / `--expect j` を付けると、ディレクトリ指定時は期待位相を満たす最新CSVを優先して選択します。
- `--expect z` は `search-safe` セッション（`motor_forward` + `motor_coast`）を検証します。
- `--expect j` は `shortest-safe` セッション（`motor_forward` + `motor_coast` + `motor_reverse`）を検証します。
- `z/j` が solver path + closed-loop session として動作した場合は、CSVの `flags` に bit12 (`0x1000`) が含まれます。
- `1`〜`5` の closed-loop 調整用テストも同じ `V` dump とCSV解析の流れで確認できます。
- 要約出力では `abort_count[...]`（bit8〜bit11）を表示し、停止理由フラグの有無を確認できます。
- `segments` の `d_enc=(L,R)` は 16bit符号付き差分で表示されるため、エンコーダwrap時の見かけ上の大値を抑制できます。
- 例:
  - `python3 tools/logging/analyze_trace_csv.py tools/logging/logs --expect y`
  - `python3 tools/logging/analyze_trace_csv.py tools/logging/logs --expect z`
  - `python3 tools/logging/analyze_trace_csv.py tools/logging/logs --expect j`

## `analyze_turn_csv.py` のターン評価

- `omega_z_mdps` を時間積分し、旋回角度の推定値を出します。
- 通常は `motor_reverse` 位相だけを評価します。全レコードを見る場合は `--all-records` を付けます。
- UART `3` / `4` の `#last_test_id` がCSVメタにある場合は目標角を自動推定します。
- 例:
  - `python3 tools/logging/analyze_turn_csv.py tools/logging/logs --target-angle -90`
  - `python3 tools/logging/analyze_turn_csv.py tools/logging/logs --target-angle 90 --tolerance 3`

## `analyze_wall_end_csv.py` の壁切れ・前後オフセット評価

- `wall_trace_observe=2` のログから、F405互換窓微分、検出側、検出距離、検出時センサ値を表示します。
- 壁切れ検出から次の角速度区間開始までの距離を `event_to_turn` として表示します。
- mini r2.1の最短走行では `crossing_remaining` が壁切れ基準点までの残距離、`entry_shift` が適用済みの補正距離です。正は旋回開始を遅らせる方向で、`unconfirmed` は適用値を確認できなかったことを示します。
- t0.33以降、大回り90°で短い反射の立ち上がりと下降を確認した場合は `edge_source=pulse` を付けます。短い反射はピークの90%と基準11 mmを使います。t0.33では通常の大回り90°はピークの65%と基準9 mm、補正は不感帯2 mm、ゲイン0.75、上限±3 mmでした。
- mini r2.1 t0.34では直線後に基準距離と検出残距離の差を全量反映します。上限は±10 mm、前オフセットは最低0.5 mmです。通常の大回り90°は右9 mm・左8 mmを基準とし、ピークが横壁制御基準を超えた分だけ0.016 mm/ADC（最大5 mm）を基準から引きます。180°は6.5 mm、小回り90°は2 mmです。
- 経路の壁切れフラグと0x0800が同時に立つ場合、`reserved_u16_1` の上位バイトを8で割って10を引くと補正量（mm）になります。従来は40で割って3を引きます。どちらも255は未確定、下位バイトは8で割って8を引いた残距離（mm）です。読出し時のファーム版には依存しません。
- v6の `reserved_u16_0` で経路の壁切れフラグ（0x4000）と検出側に対応する短い反射のフラグ（右0x1000、左0x2000）が同時に立つ場合に識別します。ログ上のADCは間引かれるため、判定には機体が記録したフラグを使います。
- 完了した90度ターンの角速度区間を速度・IMU角速度で積分し、90mm x 90mm軌道に必要な入り・出オフセット候補を表示します。
- 180度指定では、ログ欠落のない完走区間だけからレーン間隔、入り/出オフセット差、角加速度候補を表示します。
- 現在値を指定すると、旋回本体と前後オフセットを合計した移動量も表示します。
- 例:
  - `python3 tools/logging/analyze_wall_end_csv.py tools/logging/logs --dist-in 3 --dist-out 5`
  - `python3 tools/logging/analyze_wall_end_csv.py tools/logging/logs/trace_bin_YYYYMMDD_HHMMSS.csv --target-axis-mm 90`
  - `python3 tools/logging/analyze_wall_end_csv.py tools/logging/logs --target-angle 180 --dist-in 12 --dist-out 19 --alpha 4697`

## `analyze_front_match_csv.py` の前壁位置合わせ評価

- `mode1 case0 sub4` の専用テレメトリを抽出します。
- 各状態の継続時間、左右前センサの換算距離、位置・姿勢誤差、速度・角速度の指令値と実測値を表示します。
- `paused-wall-lost` / `paused-too-close` により安全停止の理由も確認できます。
- 例:
  - `python3 tools/logging/analyze_front_match_csv.py tools/logging/logs`
  - `python3 tools/logging/analyze_front_match_csv.py tools/logging/logs/trace_bin_YYYYMMDD_HHMMSS.csv`

## `analyze_search_event_log.py` の探索要約

- `motion_end` には動作時間と終了状態を表示します。
- 探索中に前壁位置合わせを行った動作では、`fm1` / `fm2` に完了種別、所要時間、最終位置・姿勢誤差を表示します。
- 完了種別は `complete`（通常完了）、`relaxed`（時間経過後の緩和完了）、`timeout`、`wall_lost`、`aborted`、`not_run` です。
- 前壁位置合わせ結果は既存の動作レコード内に格納するため、長時間探索のレコード消費量は増えません。
- 例:
  - `python3 tools/logging/analyze_search_event_log.py tools/logging/logs/trace_bin_YYYYMMDD_HHMMSS.csv`

## F413の複数走行ログ保持

通常の走行では、走行開始時に前回ログを初期化せず、FRAMのリングへ追記します。
自動サンプル（最短・調整走行など）と探索イベントログが対象です。
保存済みログは再起動後も残ります。mini r2.1の長い経路走行では下記の単一走行形式を使います。

- ログ領域は640 KiB、104 bytes/recordで**6301レコード**。1 ms周期では**全走行合計約6.3秒**です。
  例えば3.5秒の走行を2回保存すると、最初の走行の先頭約0.7秒は残りません。
  探索イベントは1 ms周期ではないため、保持時間はイベント数によります。
- 空きがある間は前回分を保持し、満杯になると従来のリング方式で**最古のレコードから上書き**します。
  最古の走行が途中から残った場合は `trace_run_partial_start=1` を付け、Webビューアでも表示します。
- `mode9 case5` / UART `>` は保持中の**全走行を一つのbinary frame**で古い順に出力します。
  UART `V` は同じ範囲を走行ごとのヘッダ付きCSVで出力します。書き出しでログは消去されません。
  `v` / `<` の末尾256レコード、`R` の末尾8レコードという診断用抜粋は維持します。
- 更新後の `serial_capture_csv.py` はbinaryを一つの `.raw` と、走行別の
  `trace_bin_YYYYMMDD_HHMMSS_run001.csv` / `_run002.csv` …へ保存します。
  1走行なら従来のファイル名です。`V` でも走行別CSVになります。
  `seq=0` を走行の区切りとし、再起動による時刻リセットにも対応します。
  連番はそのダンプ内の古い順で、再ダンプした同じ走行の重複排除は行いません。
- 起動中のキャプチャとビューアは更新後に再起動してください。取得済みrawも
  `python3 tools/logging/trace_bin_dump.py path/to/trace.raw` で走行別に再変換できます。
  `--csv-out result.csv` は複数走行の場合 `result_run001.csv` などの出力先になります。
  単体受信の既定タイムアウトは90秒です。`>` と `<` は完了通知とフレームのチェックサムを確認した時点で終了します。

旧版キャプチャで保存した結合CSVを再変換した場合は、分割CSVの内容を確認後、
元の結合CSVを `logs/combined_originals/` などへ移して保管してください。
ビューアは従来どおり各 `_runNNN.csv` を選択して使います。
`Refresh log list` で一覧を更新すればよく、今回の分割に表示側の変更は不要です。

`op_mode/case/sub/test_id` は各走行レコードから取得します。
走行時のFW SHA・dirty状態・ゲイン値は既存v6形式には保存されません。
`V` の `fw_git_sha` / `fw_git_dirty` や追加調整情報は `fw_metadata_scope=dump_time` を付け、
書き出し時点の値と明示します。WebでもFW SHAに `(dump)` を表示します。
binaryからのCSVには取得時FWを推測して補いません（`fw_capture_metadata=not_stored`）。
ターン解析は現在の `last_test_id` を過去走行の目標角として使わず、記録済みtest IDまたは
`--target-angle` を使います。

空白ヘッダ（全0x00または全0xFF）のみ新規初期化します。
未知の旧スキーマや破損ヘッダ、読み込みエラーでは既存領域を消さず、ログ開始エラーを表示します。
旧スキーマの場合は対応FWで先に書き出してから、明示的なメンテナンス手順で初期化してください。
通常の記録ではRAMステージング上限4092サンプル・モータ動作中のFRAM書き込み抑止・8件ごとのヘッダ確定は維持します。
電源断前の未保存RAMデータや未確定ヘッダの復旧は対象外です。

### mini r2.1の最短・調整path走行（2027-01-01以降）

- t0.24のmini r2.1は **mode 2 case 4で往復** します。保存迷路から求めた最短経路とその逆順の両方を出走前に検査します。ゴールで停止し、左に180°その場旋回して同じ通路を戻り、スタート区画中心で帰路の向きのまま停止します。往復とも横壁制御のみ有効です。往路の発進オフセットは復路に含めず、最後の半区画で減速します。停止・旋回が安定しない場合や走行ガードが異常を検出した場合は中断します。ゴール後も復路の終了まで機体を回収しないでください。
- 往復は折り返しを含めて1本の動画・1走のログです。制御周期を維持し、TIM5の2回ごとに1件（2.002 ms）、壁センサ等は4件ごと（8.008 ms）で保存します。左右のエンコーダ増分は2回分の合計です。CSVで `#path_round_trip=1` と `#trace_period_us=2002`、バイナリではmode 2 case 4の `test_id=82`（R）を確認してください。時間換算は `seq × 0.002002` 秒です。角速度や速度の積分にはこの時間幅を使い、エンコーダ増分はそのまま合計します。旋回フラグのうち並進目標が0の180°が折り返しです。
- 片道ではIMU校正開始前から停止後の500 msまで、制御値・速度・角度・エンコーダ・モータ出力をTIM5ごとに1件記録します。公称1 ms、現行のタイマ設定で1.001 msです。HAL時刻は独立して丸められるため、時刻差が0または2 msでもサンプルを捨てません。壁センサなどの補助項目は従来どおり4件ごとに更新します。
- 走行中は既存のコンパクト表現の差分を223,232バイトのRAMへ可逆圧縮します。変動が大きいとFRAMの上限より先にRAMが満杯になります。停止後の保存が終わるまで電源を切らず、走行終了のLED表示を待ってください。
- 6,301件以内は従来のv6リング、6,302〜9,428件は1走行専用のv7保存形式です。640 KiBのログ領域内で4件ごとに共通の補助項目をまとめます。v7保存で前のログは置き換わり、次のログ書込みでv7走行も置き換わるため、**長い走行は次の走行・探索の前に回収**してください。再起動・読出しのみでは置き換わりません。旧FWに戻す前にも必ずv7のまま回収してください。旧FWではv7の読出し・追記ができません。
- 途中で容量を超えた場合は連続した先頭部分を残します。長時間記録は保存中も128件単位でヘッダを確定します。途中までの保存は `V` の `#trace_path_incomplete=1` と `#trace_storage=0x00070001`、バイナリ出力前の警告で確認できます。正常完了の長時間記録は `#trace_storage=0x00070000` です。保存開始直後の電源断では先頭部分も失うことがあります。
- CSVとバイナリフレームは展開済みv6のままです。保存時の状態はCSVの `trace_storage` で確認し、書出し時点のFW設定を示す `path_delta` や `path_trace` と区別してください。バイナリフレーム単体には保存形式と途中終了の警告は含まれません。

### 他のF413機体の経路走行

mini r2.1以外の最短・調整path走行では、IMU校正と吸引ファン準備中を **10 ms周期**、
最初の直進指令の直前から走行・停止処理・停止後tailを **1 ms周期**で記録します。
準備中の中断でも1 msへ戻します。制御周期は全区間1 msのままです。
壁センサなどのslow項目は4サンプルごとのため、準備中40 ms／走行中4 msです。
CSVの時刻差を使って解析してください。`path_trace` メタ情報は書出し時FWの設定であり、
過去の保持ログの取得周期を保証しません。

2026-09-27のmode4/case3では準備に約2.37秒を使い、旧1 ms記録ではRAMの約2340件を消費していました。
`seq=4091→4092` の1128 msの時刻飛びは、このRAM満杯による途中のサンプル破棄です。
前回ログの有無にかかわらず発生するため、開始時のFRAM消去では直りません。
10 ms準備記録では約238件となり、同じ時間配分（準備2371 ms＋走行・停止2880 ms）の
ホスト試験は3118件で欠落なしでした。RAM容量自体は増えていないので、準備後に約3.85秒を超える
無書込み区間が続けば再び満杯になります。長いコースは別途記録周期・容量の検討が必要です。

ホスト上の実シリアライザ・ロガー・dumpと疑似UARTによる試験（実機に接続しません）:

```bash
tools/logging/test_f413_trace_retention.sh
sh tools/hil/run_f413_nvm_guard_tests.sh
```

## FRAM trace CSV表示（調整時の標準運用）

調整作業ではWeb版ビューアを使います。Web UI起動後は、左サイドバーのCSVメニューでログを選ぶだけで、FRAM traceログ用の固定グラフが表示されます。

```bash
tools/logging/visualizer/run_visualizer.sh
```

表示対象:

- `*.plotjuggler.csv` は一覧から除外します。
- 物理量は基本的にSI単位へ換算し、ユーザ指定により角度・角速度はdeg・deg/sで表示します。時間軸・X min/max・Durationは秒です。
- 距離m、速度m/s、加速度m/s²、角度deg、角速度deg/s。各グラフの軸・系列名にも単位を付けます。
- モータ指令は符号付き比率（1=100%、元ログの1000に相当）。ADC/エンコーダはカウント、flags/予約欄はrawとして明示し、校正情報なしに電圧や距離へ換算しません。
- `tune_ref_m_s` / `tune_error_dps` などの派生列は、TUNEフラグと軸番号があるログのみ生成して対応する物理量のグラフに配置します。壁観測の予約欄は調整指令とみなしません。
- 元のmdps/mdegと換算値を同じ軸に重ねません。元CSV・binary・firmwareの保存単位/スキーマは維持し、読み込み時に換算します。
- アップロードしたCSVは `tools/logging/logs/uploaded/` に保存されます。
- 旧8列CSVはプリセットや列名指定で表示できます。時刻は秒へ換算し、単位情報のない任意のparam列はrawのまま表示します。

新しいログを取得した後は、Web UI左側の `Refresh log list` を押してからCSVを選びます。`Auto-refresh log list` を有効にすると、数秒ごとに一覧が更新されます。PlotJugglerのCSV読み込みポップアップは使わないため、調整作業中は毎回同じ操作で確認できます。

表示モジュールを更新した際はビューアを再起動してください。古いimport済みモジュールが
プロセス内に残る場合があります。表示単位の単体/図生成試験は次で実行できます。

```bash
python3 -m unittest discover -s tools/logging -p 'test_trace_units.py' -v
```

2026-09-21修正: 23:04:42のmode6/case0/sub1ログ（3866行）で、実角速度
`-1684200 mdps`を未換算のまま`deg/s`軸に描画していた。正しくは
`-1684.2 deg/s`。角度にも同じ1000倍混在があった。
修正後の時間幅は3.986 s、実角度最小-90.359 deg。

## PlotJugglerでのFRAM trace CSV表示（詳細確認用）

PlotJugglerで見る場合は `run_plotjuggler.sh` を使います。Nightfall標準テンプレート `tools/logging/plotjuggler/nightfall_f413_tune.xml` を指定して起動します。

macOSで未インストールの場合:

```bash
brew install --cask plotjuggler
```

最新ログを開く:

```bash
tools/logging/run_plotjuggler.sh
```

CSVを指定して開く:

```bash
tools/logging/run_plotjuggler.sh tools/logging/logs/stm32_log_20260510_153411.csv
```

ファイル選択ダイアログでCSVを選んで開く:

```bash
tools/logging/run_plotjuggler.sh --pick
```

内部では、元CSVを相対秒 `time` 列付き・SI単位（角度deg・角速度deg/s）の `*.plotjuggler.csv` に変換してから、次の形で起動します。標準テンプレートも同じ単位の列を使い、角度と角速度は別のグラフに表示します。

```bash
plotjuggler --nosplash --datafile path/to/log.plotjuggler.csv --layout tools/logging/plotjuggler/nightfall_f413_tune.xml
```

別テンプレートを試す場合:

```bash
tools/logging/run_plotjuggler.sh --layout path/to/custom.xml tools/logging/logs/stm32_log_20260510_153411.csv
```

手動で読み込む場合:

1. PlotJugglerを起動する。
2. `python3 tools/logging/export_plotjuggler_csv.py tools/logging/logs` で変換後の `*.plotjuggler.csv` を作る。
3. `File` → `Load data...` で変換後の `*.plotjuggler.csv` を選ぶ。
4. CSV読み込みダイアログで区切り文字は `,`、時刻列は `time` を選ぶ。
5. `File` → `Load layout...` で `tools/logging/plotjuggler/nightfall_f413_tune.xml` を読む。
6. 左側の一覧から追加で見たい系列があれば右側へドラッグする。
7. 自分用に調整したら `File` → `Save layout...` でXMLレイアウトとして保存する。
8. 次回以降は先に同じ形式の `*.plotjuggler.csv` を読み込み、`File` → `Load layout...` で保存したXMLを読む。

まず見ると便利な系列:

- `target_distance_m` と `distance_m`: 距離の目標と実測
- `target_velocity_m_s` と `real_velocity_m_s`: 速度追従
- `velocity_error_m_s`: 速度誤差
- `motor_duty_l` と `motor_duty_r`: 左右モータ出力比率
- `angle_deg` と `target_angle_deg`: 角度追従
- `target_omega_dps` と `real_omega_dps`: 角速度追従
- `flag_motor_forward` / `flag_motor_coast` / `flag_motor_reverse`: 走行位相

調整用ログの場合、軸に応じて `tune_ref_m` / `tune_ref_m_s` / `tune_ref_deg` /
`tune_ref_dps` と対応する `tune_error_*` を追加します。`reserved_i32_0` は生値を保持。
前壁合わせのyaw errorはFR-FL距離差なのでmで表示し、角度とは区別します。

旧単位の列名を使う独自レイアウトには、変換時に `--legacy-units` を指定できます。
標準テンプレートは、このオプションなしで新たに変換したCSVと組み合わせてください。
`--no-derived` は派生列を省略しますが、既定の単位換算（s/m/m/s/m/s²/deg/deg/s）は適用します。

## `render_search_dump.py` の探索map表示

- F413 UART `@` の `[SEARCH-DUMP] y=..:` 行を含むログを、壁付きのASCII迷路へ変換します。
- 下位4bitを `W/S/E/N = 1/2/4/8` として解釈します。
- 通常チェックでは、F405互換の開始セル強制東壁だけは片側表現として許容します。
- 例:
  - `python3 tools/logging/serial_capture_csv.py --show-noncsv --send @ tools/logging/logs /dev/cu.usbmodem112202 921600 > /tmp/search_dump.log`
  - `python3 tools/logging/render_search_dump.py /tmp/search_dump.log`
  - `python3 tools/logging/render_search_dump.py --summary-only /tmp/search_dump.log`
  - `python3 tools/logging/render_search_dump.py --summary-only --strict-consistency /tmp/search_dump.log`

## 互換パス

既存運用向けに以下はラッパーとして維持しています。

- `tools/serial_capture_csv.py`
- `tools/serial_capture_csv.sh`
- `tools/serial_minicom.sh`
- `tools/serial_monitor.sh`
- `tools/log_visualizer/*`

新規運用では `tools/logging/` 配下を利用してください。

### mini r2.1 の角度試験（mode 8）

走行前にPixel 8 USB60を待機させ、3灯と周囲の空間が見える平らな場所に機体を置く。通常のPUSH選択、FR確定を使う。試験終了後はログの保存が済んで後部LEDが交互点滅するまで待つ。再選択にはリセットが必要。接続を変える場合は機体の電源を切る。

- case 5（test_id 68）は発進時と同じIMUオフセット取得の後、モータを有効にせず30秒間静止計測。動かさずに保つ。TIM5の10周期ごとに保存。
- case 6（test_id 89）は**モータを駆動する**。周囲に壁やケーブルのない場所で行う。オフセット取得後、静止1秒 → 右5回転 → 静止1秒 → 左5回転 → 静止1秒。最大450°/s、加減速各300 ms、定速3.7秒。並進指令はゼロで、ファンは使用しない。PUSHで中断。TIM5の5周期ごとに保存。
- 両方とも制御周期ごとに角度を積算し、保存時にエンコーダ差分を合計。発光は初期校正から終了まで継続。flags下位ビットの2は静止計測、8は姿勢保持、16は右旋回、4は左旋回。初期校正と停止後の行は集計対象外。従来のv6形式で、各試験のseqは0から始まる。通常の各1回は合計で6,301件のリングに収まる。別の走行や再試行で上書きする前に回収する。
- UARTの大文字 `V` を完了マーカーまで保存。下記の各ディレクトリは同じ試験の `frames.csv`、`stream.json`、`hfr_capture.mp4` を含む。NumPyとPyAVのある環境で実行する。

```sh
.venv-vision/bin/python tools/logging/analyze_yaw_test.py dump.log 5 /path/to/static-clip
.venv-vision/bin/python tools/logging/analyze_yaw_test.py dump.log 6 /path/to/spin-clip
```

各caseの最後の記録を使用。動画は前LEDと後方2灯の中点から画像上の方位を求め、±180°の折り返しを展開する。左回りが正。停止区間の中央値から左右別に計算し、`video_minus_gyro_per_turn_deg` は（動画の回転角 − 機体の積算角）÷5。初期設置角は差分で相殺する。見かけの周期 `apparent_tick_us` は3灯の初回・最終観測間隔を記録周期数で割った概算値。カメラの投影、LED欠測、発光端の位相に左右される。ゲインやタイマ設定には自動反映しない。

姿勢保持中にも制御で再度動くことがある。各保持終了の250〜50 ms前（制御周期換算）に3灯が6点以上あり、角度の最大値と最小値の差が動画0.35°以内、機体0.25°以内の場合にその中央値を使う。`gyro_hold_changes_deg` は保持開始約100〜340 ms後の中央値からこの終盤までの機体角の変化（開始時、右旋回後、左旋回後の順）。`net_video_deg` と `net_gyro_deg` は全旋回前後の差、`combined_video_over_gyro` は左右の回転角の絶対値を合算した動画／機体比で、現設定での積算周期の影響を含む。

同じcaseを複数回実施した場合は、動画の順序と照合し、`--from-end 2` で同caseの末尾から2件目を選ぶ（中断・欠損も順序に含む）。既定値は1。case 6 の保持終盤にも動いている場合は、比較する全試行に `--early` を付けて、各保持開始100〜340 ms後の静止角で統一する。静止判定条件は共通。`final_hold_to_end_deg` は最後の保持初期の中央値から保持最終行までの機体角の変化。保持最終行での静止は前提にしない。

固定撮影のUSB60で発光の明暗が明瞭な場合は、センサ時刻と検出スコアから201 Hz付近の位相変化を追跡し、5周期ごとに発光するTIM5の推定周期を `strobe_tick_us` に出力する。位相が不安定なときはnull。1 ms固定積算時のcase 6 の `ratio_with_measured_dt` は動画／積算角比に 1000 µs／推定周期を掛けた値で、積算を実時間に換算した場合の残りの倍率。**1 ms固定積算のままこの倍率を掛けると周期差が残る。** 固定撮影での診断用で、走行中の位置変化や露光設定によって推定が偏る場合がある。

#### mini r2.1 の時計比較（fbb0cff 以降）

mode 8 case 5・6で自動記録する。起動時の `[YAW-CLOCK]` は通信確認用で、各試験では発進前のゼロ点取得中に改めて11点、その後100制御周期ごとに測定する。追加の待機操作はない。fbb0cffでは角度積算は1 ms固定、da91dbaからは下記の周期補正を使用。case 6は2回ごとに回収する。3回目で最初の試験の先頭が上書きされる。

```sh
.venv-vision/bin/python tools/logging/analyze_yaw_test.py dump.log 6 /path/to/first --early --from-end 2 --clock-csv first-clock.csv
.venv-vision/bin/python tools/logging/analyze_yaw_test.py dump.log 6 /path/to/second --early --clock-csv second-clock.csv
```

動画で姿勢が確定できない場合は `--clock-only` で発光周期との比較だけを行える。動画パスを省略すると機体の時刻情報だけを解析する。必ずログと同じ順番の動画を指定する。旧ログでの通常解析は `clock: null`。CSVは新規ファイルに出力する。

- 既存v6のslow欄を使用。固定積算版ではreserved_u16_0 が 0xC701（校正中）、0xC702（制御中）、0xC7FF（無効）の行だけが対象。reserved_i32_0〜3は順にIMU時刻とDWTの32 bitカウンタ（符号なしとして復元）、IMU温度生値、時刻SPI読出し所要サイクル。reserved_u16_1下位8 bitは符号付きFREQ_FINE。更新間は同じ値が保持される。CSVのseqはその観測が最初に載った行。
- [ST AN5398 §6.4](https://www.st.com/resource/en/application_note/an5398-ism330dhcx-alwayson-6axis-imu-inertial-measurement-unit-with-embedded-machine-learning-core-and-digital-output-for-industrial-applications-stmicroelectronics.pdf#page=60) に従いIMUの1カウントを 25 / (1 + 0.0015 × FREQ_FINE) µs とする。DWTはTIM5の1周期あたり100,100サイクル。カウンタの折返しと同一観測の重複を除き、校正中と制御中の傾きからそれぞれ `cal.tim5_us` と `run.tim5_us` を推定する。温度は 25 + 生値 / 256 °C。電圧は既存adc_vbatからVDDA 3.3 V、分圧比3.2として概算した中央値。
- `cal_minus_strobe_us` は発進前推定値と動画全体の推定値との差。`run_minus_strobe_us` は制御中の差。時刻読出しに失敗した区間があると `partial`、点数不足・不連続時は周期を出さない。欠測や大きな残差がある試験は校正に使わず、温度ごとに比較する。IMU内部時計の絶対精度は未検証。

#### mini r2.1 の角度積算補正（da91dba、t0.32）

探索・最短・角度試験で同じ処理を使う。発進前に11点中8点以上から初期周期を推定する。制御中はIMUを正常に読めた100周期ごとに直近6点（約0.5秒）の傾きを更新する。積算角の増分は角速度 × 推定周期（秒）× 1.00453。角速度フィードバック、目標軌道、PID、エンコーダ距離は従来通り。温度は記録のみ。

- 推定範囲は985〜1015 µs、最大残差180 µs、前回の推定値との差は2 µsまで。時刻の欠測や異常で更新できない間は直前の正常値を保持する。発進後も最初の推定が得られるまでは倍率なしの1 ms固定。
- mode 8 case 5・6のv6記録でreserved_u16_0は0xC800（校正前）、0xC801（校正中）、0xC802（制御中）、0xC8FF（無効）。reserved_i32_3の下位16 bitがSPIサイクル数、上位16 bitが符号なし周期コード。ゼロは固定積算、それ以外は970000を足すと倍率を掛ける前の周期（ns）。他の時計欄は従来通り。
- 同じ解析コマンドで `clock.integrator` が `imu_clock` のとき、CSVの `period_us` は各有効観測時点で採用していた推定周期（未確定なら空欄）。`run_period_min_us` と `run_period_max_us` は制御中の採用値の範囲、`run_fixed_samples` は制御中に固定積算だった有効観測点数。欠測は `error_spans` で別途確認する。積算済みの角度を動画と直接比較し、再補正になる `ratio_with_measured_dt` は出力しない。
