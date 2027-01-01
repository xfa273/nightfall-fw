# F413 共通ファームと機種・個体設定

[登録機体と個体別設定](#現在の登録) · [パラメータの編集先](#編集先と影響範囲) · [壁センサ](#壁センサの編集先) · [個体の校正値](#個体別の確認記録) · [走行設定の差分](#機種間で異なる走行設定)

2026-09-06 実装。方針は [開発ポリシー](NIGHTFALL_FW_DEV_POLICY.md) §7 を参照。

## 選んだ方式

`nightfall_stm32f413.elf/.bin` は **全F413機で同じもの**を使用する。
内蔵Flash sector 15のidentityを起動時に検証し、
`(family, board_id, unit_serial)` から設定を一度だけ選択する。
走行中の再選択・設定変更はしない。F405の既存mini/classic別ビルドは変更しない。

| 層 | キー／保存場所 | 内容 |
| --- | --- | --- |
| MCU | `nightfall_stm32f413` | Clock、HAL、固定バッファ上限、割り込み周期 |
| 機種 | `family + board_id`、`board/f413/f413_registry.c` | ピン構成の互換ID、搭載機能、標準ハード設定、既定profile |
| 個体 | 上記 + `unit_serial`、同registry | 配線変更等のハード上書き、個体専用profileへの差し替え |
| 走行profile | `params/<profile>/profile.c`等、共通binary内 | 寸法・駆動系PID/FF・走行距離、探索2組、最短mode2..7各9case |
| 壁センサ | 各個体の `wall.inc` と距離変換表、共通binary内 | ADC閾値、探索倍率、壁制御ゲイン、前壁補正、距離換算 |
| 校正 | 各機のFRAM、既存NVM API | 壁オフセット・基準値・距離warp。共通フォーマットで個体ごとに保存 |

`board_id` は `0x00MMNNVV`（major/minor/variant）。miniとclassicは別namespaceで、
同じboard_idでも衝突しない。`unit_serial` は機種内連番であり、F413全体の台数ではない。

## 現在の登録

2026-12-31時点の[機種と個体の登録表](../board/f413/f413_registry.c)には、mini 3機種・4個体がある。
以下の設定値はリポジトリの既定値。各機で確認した校正値は[個体別の確認記録](#個体別の確認記録)に示す。

| 機種 | board_id | 既定profile ID | 設定名 | ファン |
| --- | --- | --- | --- | --- |
| mini_r2_0 | `0x00020000` | `0x00020001` | `mini-r2-front-centre-t0.5` | なし |
| mini_r2_1 | `0x00020100` | `0x00020101` | `mini-r2.1-mode2-t0.23` | なし |
| mini_r3_0 | `0x00030000` | `0x00030001` | `mini-r3-mode1-4-t0.36` | あり |

| 個体 | MCU UID照合 | hardware_override | profile_override |
| --- | --- | --- | --- |
| mini_r2_0_unit001 | 旧IDのゼロUIDを許容 | なし | なし |
| mini_r2_1_unit001 | 必須 | なし | なし |
| mini_r3_0_unit001 | 必須 | 左前進IN2をHighに変更 | なし。旧機は故障・駆動禁止、MCUとFRAMはr2.1に移植済み |
| mini_r3_0_unit002 | 必須 | 左前進IN2をHighに変更 | なし |

[起動時の選択処理](../board/f413/f413_machine.c)は、機種の標準ハード設定と既定profileをそれぞれ
個体指定があれば差し替える。全機種の標準は左前進IN2がLow。r3の2個体は別々のハード設定を持ち、現在の値は同じ。
**全個体が機種の走行profileと個体専用の壁センサ設定を組み合わせて使う。** r2.0とr2.1は別の機種なので、どちらも個体番号は1。

## 編集先と影響範囲

| 調整項目 | mini r2.0・r2.1 | mini r3.0 | 共有範囲 |
| --- | --- | --- | --- |
| 駆動極性、エンコーダ、トレッド、IMU向き、電圧分圧比 | [MINI_R2_HW](../board/f413/f413_registry.c#L4) | [MINI_R3_HW](../board/f413/f413_registry.c#L8) | 機種標準。個体指定は同ファイルの `f413_units[]` |
| 寸法、駆動系ゲイン、ゴール | [r2 params.h](../params/f413_preorder/params.h) | [r3 params.h](../params/mini_r3_0/params.h) | r2の2機種で共有。r3は2個体で共有 |
| 探索2組の速度、加速度、走行距離 | [r2 探索](../params/f413_preorder/search_run_params_split.c) | [r3 探索](../params/mini_r3_0/search_run_params_split.c) | 同上 |
| 最短mode 2〜7、各9ケース、ターン、吸引 | [r2 最短](../params/f413_preorder/shortest_run_params_split.c)、[r2.1 mode 2](../params/f413_preorder/mini_r2_1_mode2.inc) | [r3 最短](../params/mini_r3_0/shortest_run_params_split.c) | 同上 |
| 走行profile ID、設定名、個体設定の組み込み | [r2 profile.c](../params/f413_preorder/profile.c#L35) | [r3 profile.c](../params/mini_r3_0/profile.c) | 機種ごと |
| 壁オフセット、通路中央の側壁基準 | [各機のFRAM](../nvm/nvm_params.h#L13) | 同左 | 搭載したFRAMごと。基板移植時には旧値も引き継ぐ |

### mini r2.1の走行調整（2027-01-01、unit001）

[mini_r2_1_mode2.inc](../params/f413_preorder/mini_r2_1_mode2.inc) がr2.1のmode 2の設定表。
[profile.c](../params/f413_preorder/profile.c) で選択し、タイヤ径は14.02 mm。mode 3〜7はr2.0と共通。
t0.15では経路の並びを判定する分岐、壁切れ時に180°入口を3 mm短縮する分岐、走行中の速度上書きを廃止した。
調整値は左右、単独・連続、通常走行・テスト走行で共通。新しい調整でも、特定の経路やケースを判別する処理を走行部に加えず、まず設定表で調整する。

| 設定 | 入口 | 出口 |
| --- | ---: | ---: |
| 大回り90° | 13 mm | 17.5 mm |
| 大回り180° | 1.5 mm | 1 mm |
| 小回り90° | 6.2 mm | 11.1 mm |

大回り90°から180°は17.5＋1.5＝19 mm、180°同士は1＋1.5＝2.5 mm。
180°から半区画直進して小回りに入る場合は1＋45＋6.2＝52.2 mm。小回り90°同士は11.1＋6.2＝17.3 mm。
壁補正が有効な場合は通常どおり検出に応じて走行距離が変わる。
操作case 3と4が共用する設定行4の直進速度上限は1100 mm/s。
[操作case 4](../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_mode2.c) は側壁操舵のみ、case 3は壁切れと前壁の距離補正も有効。
ジャイロ角度累積、1 msログ、発光、停止処理は維持する。

2027-01-01の7→8本目で連続180°の外側へのずれは10.3/19.4/7.7 → 0.5/5.0/−0.9 mm、
中央の右180°の最大角速度偏差は364→25°/s。8本目はt0.14での計測。t0.15（9〜11本目）の序盤3連続180°は平均で外側2.36 mm、後半2頂点のY間隔は平均539.23 mm（目標540 mm）。
t0.16ではmode 2の大回り180°の角加速度を4150から4200 °/s²に変更。速度500 mm/s、入口・出口は維持し、旋回指令時間は459.1 msから456.4 msになる。
t0.17ではmode 2の小回り90°の入口を左右共通で7.2 mmから6.2 mmに変更。出口11.1 mm、速度300 mm/s、角加速度10200 °/s²は維持する。
前壁補正が有効な場合、小回りの前壁判定距離は90−6.2＝83.8 mm。unit001の距離変換表では前壁ADC合計938と939の間が境界となる。
t0.18ではmode 2の大回り90°の出口を左右共通で16.5 mmから17.5 mmに変更。入口13 mm、速度500 mm/s、角加速度6900 °/s²は維持する。
t0.19では長い直線での車輪積算距離と動画上の移動量のばらつきを比較するため、設定行4の直進速度上限だけを1100から700 mm/sに下げた。
直進加速度は4000 mm/s²、タイヤ径は14.02 mm、旋回パラメータと補正の設定はt0.18と同じ。
t0.20では設定行4の直進上限を1100 mm/sに戻した。mini r2.1の最短走行で `F413_MOTION_TURN_RESET_VELOCITY_I` を有効にした。
直進・斜め直進の直後のターンでは、進入距離を走り終えて旋回速度を設定するときに並進速度の積分項だけをゼロにする。
連続ターンのつなぎや探索走行には適用しない。
t0.21では設定行4（操作case 3/4）で、直進の加減速度を700 mm/sまで4000 mm/s²、それより上は3000 mm/s²にした。上限1100 mm/sとターン設定は維持。
切り替え速度の初期値は、700 mm/sでの走行で減速追従が良好だったことを基に選んだ。1100→500 mm/sの計画減速距離は120 mmから150 mm（高速側120 mm、低速側30 mm）になる。
F413の直進計画ではケースの `accel_switch_mm_s` が0ならモード共通の `accel_switch_velocity` を使う。r2.1のmode 2は設定行4以外で従来どおり2000 mm/sとなり、case 6〜9の事前計算条件も維持する。
t0.22ではmode 2の設定行4（操作case 3/4）の横壁比例ゲイン `kp_wall` を0.025から0.020に下げた。
走行設定表とunit001の `wall.inc` の `.modes[0].kp_wall[3]` を同じ値にした。2段階加減速、旋回開始時の積分リセット、補正の有効範囲はt0.21と同じ。

t0.23ではmini_r2_1_unit001の `wall.inc` で `F413_WALL_CTRL_LEAD_MS` を60 msに設定した。
通常の直進横壁制御で、両壁が各判定基準＋マージンを超えている間だけ、左右ADC差の変化率に応じて旋回指令を補正する。
偏差を20 msで平滑化した微分値にさらに40 msの一次フィルタを通す。追加分の係数は `min(kp_wall, 0.020) × 60 ms`、上限は±2.5 °/s。
静止した偏差への比例ゲイン、斜め制御、壁切れの検出条件、加減速とターンのパラメータは維持する。
片壁、飽和、制御の中断、3 msを超える更新間隔では微分履歴を破棄する。片側で60 ADCを超える急変、または左右和が平滑値から80 ADCを超えて外れた場合も履歴を作り直す。
設定範囲は0〜100 msで、0は従来の比例制御。mini r2.0とmini r3の既存個体は0に設定した。

### 壁センサの編集先

個体ごとに **`wall.inc` が壁センサ調整の入口**。右壁の判定を調整するなら、対象個体の
`.v_WALL_BASE_R` を変更する。左壁は `.v_WALL_BASE_L`、前壁は `.v_WALL_BASE_FR` と `.v_WALL_BASE_FL`。
値を小さくすると弱い反射でも壁ありと判定する。距離変換表は同じディレクトリに置く。

| 個体 | 判定・制御・前壁合わせ | ADCから距離への変換表 |
| --- | --- | --- |
| mini_r2_0_unit001 | [wall.inc](../params/f413_preorder/mini_r2_0_unit001/wall.inc) | [前壁](../params/f413_preorder/mini_r2_0_unit001/front_distance_lut.c)・[側壁](../params/f413_preorder/mini_r2_0_unit001/side_distance_lut.c) |
| mini_r2_1_unit001 | [wall.inc](../params/f413_preorder/mini_r2_1_unit001/wall.inc) | [前壁・側壁](../params/f413_preorder/mini_r2_1_unit001/distance_lut.c) |
| mini_r3_0_unit001（旧機） | [wall.inc](../params/mini_r3_0/mini_r3_0_unit001/wall.inc) | [前壁](../params/mini_r3_0/mini_r3_0_unit001/front_distance_lut.c)・[側壁](../params/mini_r3_0/mini_r3_0_unit001/side_distance_lut.c) |
| mini_r3_0_unit002 | [wall.inc](../params/mini_r3_0/mini_r3_0_unit002/wall.inc) | [前壁](../params/mini_r3_0/mini_r3_0_unit002/front_distance_lut.c)・[側壁](../params/mini_r3_0/mini_r3_0_unit002/side_distance_lut.c) |

1. [登録表](../board/f413/f413_registry.c#L27)の `.wall` から個体設定を選択する。設定が未指定、識別子が別個体、主要な閾値が範囲外の場合は起動時に `config-invalid` で停止する。
2. [起動処理](../board/f413/f413_machine.c)で走行profileのコピーに壁センサ値を適用する。機種の `params.h` と走行配列にある同名の壁設定は、機種設定だけで動くホスト試験の既定値。実機では個体設定が優先される。
3. 探索は `.search[0]` がcase 1、`[1]` がcase 5。最短は `.modes[モード番号 - 2]` の `.end` が右High、右Low、左High、左Lowの順。各モードの `kp_wall` と `kp_diagonal` は各9ケースの配列順。壁切れ後の走行距離や壁合わせの実行有無は走行profileに残す。
4. FRAMの壁オフセットと側壁基準は従来どおり各基板から読み込む。今回の移行にID更新や校正の再保存は不要。

新規個体は同じ機種のディレクトリを複製し、シンボル名、family、board_id、unit_serial、測定値を設定する。
`profile.c` で `wall.inc` を読み込み、[宣言](../board/f413/f413_machine.h)と登録表の参照を追加する。
[ホスト試験](#検証)で個体選択と距離換算を確認し、共通ファームを再ビルドする。

### 壁の有無・壁切れ・位置補正

以下は現在の値。ADC値は点灯時と消灯時の差から個体オフセットを引いた値。

| 用途 | 設定と現在値 | 判定・適用箇所 |
| --- | --- | --- |
| 壁の有無 | FR / FL / R / L はr2.1 unit001で210 / 280 / 420 / 310、他は160 / 160 / 300 / 300 | [センサ出力](../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_wall_sensor.c#L66)は前方どちらかが閾値超過で前壁あり。左右は各側で判定 |
| 探索中の地図更新 | `sensor_kx` は探索2組とも1.0 | [探索処理](../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_search_step.c#L317)で各ADC値を `WALL_BASE_* × sensor_kx` と比較。等しい場合は壁なし |
| 壁切れ | `WALL_END_THR_{R,L}_{HIGH,LOW}` は左右とも280 / 200 | [初期値・ゼロ指定時の既定値](../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_wall_runtime.c#L780)。最短走行では下表のモード別設定が優先 |
| 探索直進の終端 | `WALL_END_SEARCH_DEFER_MM` はr2.1 unit001のみ67.5 mm、その他0（無効） | [1区画直進の最後の22.5 mmで検出した壁切れ](../params/f413_preorder/calibration/README.md#mini_r2_1_unit001-t09)は先に壁を読み、次も直進のときだけ追従 |
| 側壁制御 | `base_l`、`base_r`。保存値が0の側は `WALL_CTRL_BASE_L/R` の1941 / 1989 | [個体校正の読込](../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_wall_sensor.c#L121)。通路中央での左右の目標ADC値 |
| 前壁で区画中心に補正 | `F_ALIGN_TARGET_MM` は45.0 mm | FR＋FLの距離と目標との差で前後を、FRとFLの距離差で向きを補正。`base_f` は目標に使わない |

`WALL_BASE_*` は[距離の信号有効判定](../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_wall_distance.c#L138)にも効く。
探索の `.search[].end` にある互換値200 / 100は、現行F413の探索処理では壁切れ設定に渡していない。
[最短走行](../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_path_run.c#L2494)ではモード開始時に設定し、終了時に既定値に戻す。

| 機種 | 壁切れ HIGH / LOW（左右共通） | `fan_power`（mode 2 → 7、0〜1000） |
| --- | --- | --- |
| r2.0・r2.1 | mode 2〜5は100 / 1、6は140 / 130、7は120 / 115 | 0、0、0、0、0、0 |
| r3.0 | mode 2〜7は100 / 1 | 0、500、700、1000、1000、1000 |

短時間差分検出の `WALL_END_SHORT_PRESENT_ADC` と `WALL_END_SHORT_DROP_ADC` は300と150。
前壁合わせの進入判定倍率 `WALL_ALIGN_FRONT_FACTOR` は1.5、側壁の `WALL_ALIGN_SIDE_FACTOR` は1.3。
斜め制御閾値 `WALL_DIAGONAL_THR` と側壁信号急減時の加算値 `WALL_CTRL_DIFF_MARGIN` は0と30。
ADC飽和保護やサンプリング周期は共通のまま。

### 距離変換表の45 mm測定点

| 機種 | 前壁 FR / FL / 合計 | 右壁 R / 左壁 L | 測定資料 |
| --- | --- | --- | --- |
| r2.0 | 1421 / 1816 / 3237 | 旧側壁テーブル。中心基準の比較対象外 | [前壁の校正](../params/f413_preorder/calibration/README.md) |
| r2.1 | 2491 / 2685 / 5176 | 1043 / 807 | [測定CSV](../params/f413_preorder/calibration/mini_r2_1_20261231.csv) |
| r3.0 | 2508 / 2494 / 5002 | 640 / 733 | [両個体の初期値](../params/mini_r3_0/calibration/README.md) |

右壁と左壁は片側ずつの測定値。通路中央の側壁制御基準は別に校正する。
r2.1の左右閾値を調整するときは、同じ距離での感度差に注意する。
70 mmの測定値は右382、左282。旧閾値300では右だけ壁あり、t0.7の右420・左310では両方とも壁なし。
小回りは[個体別の入口基準とターン目標](../params/f413_preorder/calibration/README.md#mini_r2_1_unit001-t07)を参照。
中心基準の前壁profileでは、基準位置を識別できない旧FRAMの距離補正データ（v1 warp）は適用しない。

### 個体別の確認記録

過去に確認した時点の値を記す。FRAM校正のやり直しや移植で変化する。日付は作業記録に従う。

| 個体 | 確認日・状態 | オフセット FR / FL / R / L | 側壁制御基準 L / R | base_f |
| --- | --- | --- | --- | --- |
| r2.0 unit001 | 2026-10-04 [書込後の確認](ai/WORKLOG.md) | 10 / 15 / 12 / 23 | 666 / 787 | 52 |
| r2.1 unit001 | 2026-12-31 [t0.6書込後のRAM読戻し](ai/WORKLOG.md) | 43 / 40 / 32 / 22 | 893 / 1087 | 95 |
| r3.0 unit001 | 2026-09-12 [遮光後の記録](MINI_R3_UNIT002_BRINGUP.md#unit001-wall-calibration-transfer-2026-09-21-jst)。12月に移植 | 82 / 66 / 27 / 43 | 保存0 / 0 → 既定1941 / 1989 | 0 |
| r3.0 unit002 | 2026-09-21 [暫定コピー時](MINI_R3_UNIT002_BRINGUP.md#unit001-wall-calibration-transfer-2026-09-21-jst) | 82 / 66 / 27 / 43 | 保存0 / 0 → 既定1941 / 1989 | 0 |

### 機種間で異なる走行設定

[全174項目](../board/f413/f413_param_fields.def)のうち109項目は走行profile、65項目は個体別の壁設定。r2.1 unit001は壁閾値4項目、小回り入口基準、探索の壁切れを次の直進に回す位置を専用設定にした。
r2.0とr3.0では36項目に差がある。探索・最短の配列やハード設定は項目数に含まない。
探索の2組は全機種で90°ターン速度が300 / 250 mm/s、壁制御ゲイン `kp_wall` が0.02 / 0.03。

| 項目 | r2.0・r2.1 | r3.0 |
| --- | --- | --- |
| IMU前進軸、旋回中心からの前後位置、電池分圧比 | +Y、0 mm、3.2 | −Y、−2.5 mm、127/27 |
| タイヤ径 `D_TIRE` | r2.0は14.13 mm、r2.1は14.02 mm | 14.30 mm |
| `F413_MOTION_FEATURES`、自動撮影 | r2.0は `0x0000`、r2.1は `0x30000`、ともに有効 | `0x7FFF`、無効 |
| ゴール（両方ともスタートは(0,0)） | (1,0) | (11,9)、(12,9)、(12,10)、(11,10) |
| 非吸引時の速度P / I、並進静止FF | 0.8 / 0.012、45 | 0.24 / 0.001、35 |
| 非吸引時の距離P / I、角速度P | 6 / 0.05、1.35 | 2 / 0、0.45 |
| mode 4 大回り180°の角速度FF先行時間、軌道FF速度 / 加速度係数 | 4 ms、0 / 0 | 2.5 ms、0.045 / 0.0025 |

吸引時の設定も両方のprofileに定義されている。r2はファン非搭載のため、以下のr2列は定義値のみ。

| 吸引関連の差分 | r2.0・r2.1 | r3.0 |
| --- | --- | --- |
| 速度P / I、並進FF（静止 / 速度 / 加速度） | 2.5 / 0.03、0 / 0 / 0 | 0.45 / 0.001、65 / 0.11 / 0.01 |
| 距離P、角度P / I | 0.1、80 / 8 | 2、15 / 0 |
| 角速度P / I / D、回転FF（速度 / 加速度） | 0.9 / 0.035 / 1、0 / 0 | 0.8 / 0.006 / 0、0.04 / 0.0008 |
| ファン安定待ち時間 | 100 ms | 300 ms |

全登録機のエンコーダは200 CPR、符号は左+1 / 右−1、トレッドは34.5 mm、右前進IN2はHigh。

## 登録と調整の履歴

### mini r2.1の登録とMCU移植

2026-12-26、ST-LINK配線修正版の2枚目を `mini_r2_1_unit001` として登録。
登録時はr2.0と同じハード設定・走行値を使い、機種IDとprofile IDを分けて照合する。
2026-12-31にr2.1専用の[機体中心基準の前壁・側壁LUT](../params/f413_preorder/calibration/README.md)を追加。
前壁15点、左右各12点。45mmのFR/FLは2491/2685、R/Lは1043/807。
側壁の距離表示は既存の信号閾値で右80mmと左70〜80mmの測定点が無効になる。
UID `00280047-31335117-34313932` は旧 `mini_r3_0_unit001` からのMCU移植による。
同じUIDの過去ログを読むときは機種と日付も確認する。旧r3の登録記録は履歴として残す。
移植時のFRAMにはr3の壁オフセット・迷路・ログが残っていた。今回の距離測定時の
オフセット値は未確認。距離測定時のオフセットを維持し、通路中央の側壁基準は別途確認する。
MD交換後、右前進指令（12%、850ms）でユーザが右車輪の回転を目視確認した。
モータ・ホイールマウント固定後、浮上状態で左右とも前進で正、後退で負の応答を確認した。
右0カウントは再現せず。12%・500ms駆動＋300ms惰性で前進は左+2754、右+2745。
後退は左のカウント絶対値が右より2回とも26〜29%多い。定速時の差、原因、接地走行は未確認。

### 配線とmini r3.0の調整

登録済み各機とも現時点は右前進IN2 High、encoder符号 L=+1/R=-1、TIM2 PSC=0/ARR=1000。
r3の左配線反転は**機種標準ではなく各個体の上書き**。
unit002は2026-09-20登録時は標準Lowとし、2026-09-21に実装後の目視とencoderで
左だけ逆回転を確認したため、ユーザ指示でunit001同様のHighへ変更した。
encoder符号は変更せず、以後は正常な方向確認手段として扱う。
unit002のMCU UIDは `001D0038-32345108-36383936`。IMU・壁センサ・エンコーダ・
走行モータ・吸引モータは実装済みで、吸引動作もユーザ確認済み。
unit002の非吸引ゲイン・基本走行は2026-09-21ユーザ確認済み。前壁補正・
距離精度の独立検証、全mode/速度域・吸引・3Sの資格確認を意味しない。
2026-09-21、同じ壁センサをunit001から移植したユーザの指示により、遮光後の
sensor校正68B（offset FR82/FL66/R27/L43）をunit002へ暫定コピー済み。
校正コピー時の距離LUTは共通t0.5で、後述のt0.9で前壁のみ拡張。
unit001の無効な診断用distance blobはコピーしない。
横壁中央基準は保存0のためL1941/R1989の暫定値で、実機確認・調整が必要。
適用範囲と検証は `docs/MINI_R3_UNIT002_BRINGUP.md` を参照。
2026-09-21の浮上粗調整t0.6からt0.7で直進のIMU併用へ戻し、ユーザの床上調整後に
t0.8として速度P0.24・角速度P0.45を保存。他のゲインと角速度profile中のencoder
例外は維持。同日の追加測定を受領しt0.9で前壁40..110mmへ拡張、ゲインは不変。
t0.9時点ではこのLUT更新の実機書込・前壁補正の床上追試、吸引・3Sは未検証。
unit001のU2故障による駆動禁止は解除しない。保存点は
`stable/mini/unit002/s20260921-mini-r3-2s-fan-off/`。
詳細 `docs/MINI_R3_UNIT002_TRANSLATION_TUNING.md`。
旧 `NIGHTFALL_F413_MOTOR_LEFT_FORWARD_IN2_HIGH` ビルド指定は廃止し、指定時はコンパイルエラー。

### 距離変換と走行動作の経緯

r2の既存数値は維持した。r3はr2の走行値を独立コピーしたprofileである。
2026-09-06にユーザーが同一外形・足回り構成を確認したため、寸法・encoder CPRを継承する。
unit002の非吸引負荷時ゲインはユーザ調整済み。有効タイヤ径の独立実測や
側壁制御基準値、未試験条件の確認は別途。ターン前壁補正の換算と追加測定条件は
`docs/MINI_R3_FRONT_TURN_REFERENCE.md`を参照。
前壁FR/FL/合計LUTは遮光後の09-12測定40..75mmと09-21追加測定80..110mmを
合成した15点を使用し、80mmは最新FR599/FL568へ置換（90mmは422/422）。
前壁合わせ目標45mmを維持する。t0.11では42.5mmによる打切りを廃止し、
目標－許容誤差43.5mmより近い側があれば後退を優先（飽和・近距離範囲外も対象）。
補正全体1秒・後退12mmの上限は維持し、未収束なら駆動停止する。
遮光前の85..110mmの点は混ぜない。profileの
`front_distance_body_centre` は前壁だけの基準を表し、起動・UART `:`・CSV metaにも表示する。
09-12の側壁測定L/R各12点（中心基準23..80mm）は `side_distance_lut.c` に維持し、
`side_distance_body_centre` はtrueを維持する。45mm時のR/Lは640/733。
側壁距離は診断表示用で、横壁制御・壁切れ判定は引き続きADC deltaを使用する。
生値閾値・ゲイン・FRAMの側壁基準値は変更しない。距離有効判定のdelta>300も保持するため、
測定範囲内でもL/Rとも65..80mmの点はlow-signalとなる。
新規の距離テーブルは機体中心基準で採取する。mini_r2_0も2026-10-04のユーザ再測定で
前壁を中心基準40..110mmの15点へ移行した（t0.5、目標45mm／近接閾値42.5mm）。
45mm時のFR/FLは1421/1816。既存delta>160判定により100..110mmのFRは無効となる。
側壁LUT・基準・走行policy0は維持。測定元と適用範囲は
`params/f413_preorder/calibration/README.md` を参照。
基準や元LUTの識別子を持たない既存v1 FRAM warpは中心基準profileでは読込適用しない
（`distance=MISS` / `params=0` が正常）。FRAMの内容は消さず、壁オフセットも保持する。
測定元と再生成手順は `params/mini_r3_0/calibration/README.md`、実機確認は
`MINI_R3_COMMISSIONING.md` を参照。これだけで床上の前壁合わせ制御を検証済みとはしない。
2026-09-23時点ではr3の通常走行fan制御・FAN_ONゲイン選択も接続済み。
モード別の現在値と調整範囲は `MINI_R3_SUCTION_MODE_LADDER.md` を参照。

r3のIMUはKiCad上でr2比180度回転しているため、前進加速度は-Y（r2は+Y）、
yaw gyroは両機+Z。旋回中心より後方2.5mmの補正をr3だけに適用する。
電池電圧の分圧比もr2の3.2からr3の127/27へ機種別に選択する。
これはセル数判定や3Sでのモータ／fan安全上限の実装ではない。
浮上固定での検証結果と次の校正手順は `MINI_R3_COMMISSIONING.md` を参照。

## 起動と保護

1. `HAL_Init()`直後にidentityを読み、checksum/schema/revision整合性を検証する。
2. 機種・個体が登録済みか、対応するpin layoutか、profileのfamily/boardが一致するかを検証する。
3. ID内UIDが非zeroなら実MCU UIDとの一致を必須とする。r3等の新規個体はzero UIDを拒否する。
   mini_r2_0_unit001のみ既存のzero UIDを互換許可する。
4. `default_param_profile=0` はその個体のregistry指定を使う。非zeroは選択profile IDとの一致を要求する。
   別機種profileへの任意切替スイッチではない。`capability_flags=0` は機種定義を継承し、非zeroなら一致を要求する。
5. 選択完了後にboard GPIO・ADC・SPI・TIM等を初期化する。実効値は外部から書換不能なgetterで使用する。

IDなし、破損、未知機種、未知個体、UID不一致、未対応pin layout、profile不一致はすべて停止する。
その場合はF413共通の診断UART（USART1 PA9/PA10）だけで `[SAFE] machine=...` とUIDを表示し、
board GPIO・motor/fan timer・制御IRQ・OP UIは初期化しない。復旧はSWDで行う。
さらにopen-loop motor、closed-loop start、fan testにもidentity/capability gateを置く。
診断UARTのピン対は将来F413基板でも予約すること。

## 設定の変更方法

- r2の数値: `params/f413_preorder/`（既存調整ツール互換のため旧directory名を維持）。
- r3の数値: `params/mini_r3_0/`。ここを変えてもr2の値は変わらない。
- 配線極性、encoder符号/CPR、トレッド、PWM prescaler、IMU前後軸・中心からの前後距離、電池分圧比: registryの機種定義または個体上書き。
- 同じ機種の個体ごとに走行値を変える場合: 独立profileを作成し、対象unitの`profile_override`で指定する。
  profile IDは非zeroの未使用値を割り当て、family/board_idを元機種に合わせる。
  壁設定と距離変換表はその個体の `.wall` が引き続き選択される。個体が増えてもbinaryは増やさない。
- 数値変更時は影響する機種の設定名を更新し、共通ファームを再ビルド・書き込む。
  r2.0とr3.0は各 `PARAMS_TUNE_VERSION`、r2.1は `profile.c` の `.name` に設定名がある。
  r2共通値を変える場合はr2.0とr2.1の両方を更新する。個体別の調整は機体IDとFW SHAを併記して記録する。
  本実装は「IDはNVM、設定値はversion管理した共通binary内」の方式。UARTでの任意値更新や
  走行parameter blobのFRAM保存は追加していない。通常の調整にidentity再書き込みは不要。

`f413_param_fields.def` がruntime scalarの型一覧、`f413_runtime_aliases.h` が既存コード向けの読取facade。
新しいscalarを加える際は両方と全profileの定義・host試験を更新する。個体別の壁センサ値は `WALL_FIELD` に分類し、各 `wall.inc` にも定義する。
2026-09-23、共通アプリの `params.h` を `board/f413/runtime/params.h` に変更した。
共通コードには特定機体の数値ヘッダをincludeせず、`profile.c` だけが隣の機体ヘッダを読む。
全172 scalar（motion policy、寸法、PID/FF、フィルタ、壁閾値、GOAL_X/Y・GOAL1..9・START_X/Y、撮影設定等）、
探索2組、最短mode2..7各9case、個体LUTが選択対象となる。
共有 `sensor_distance.c` のF413用SENSOR_DIST_GAIN=1固定も撤去した。
DIR_*の重複した旧固定値は削除し、互換名も選択済み機種/個体hardwareを参照する。
個体の配線上書き、FRAM校正、既存ゲインとfan立上げ手順は維持する。
F405専用の旧制御でだけ使う項目もprofileとして保持するが、この修正でF413に旧機能を追加はしない。

GOAL/STARTは探索の到達判定・歩数マップ・帰路、共有solver、保存迷路からの最短経路で
同じ機体値を使う。全座標の負値/範囲外と全ゴール未設定を起動時に拒否する。
(0,0)は従来どおり未使用ゴールslotで、GOAL1の既定値がGOAL_X/Yに追従する。
診断専用の内蔵迷路previewは明示された中央2x2ゴールを維持する。

**MAZE_SIZEは共通binaryの配列/保存形式・compact plannerの16x16契約**。
profileにも値を取り込み、16以外は設定エラーで起動停止する。
単体host solverが32x32を扱えることは共通F413 binaryの対応を意味しない。
診断刺激の時間とMCU共通の上限は機体profileの項目ではない。
区画寸法（mini half-cell=45mm、classic=90mm）と走行距離はruntime profile値を使う。

ビルド時の `check_f413_param_coverage.py` は全機体ヘッダとschema/aliasの差分を検出する。
`--compile-commands` を付けると実際の52 application TUを前処理し、機体macroが固定値へ
戻っていないかも検査する。新規機体追加時も同じチェックを通す。

## classic F413を追加するとき

classicをmini扱いするfallbackは存在しない。まだclassic実機のピン／寸法／調整値を登録していないため、
現在のbinaryはclassic IDを安全停止させる。将来は以下で同じ仕組みに追加できる。

1. `family=classic` と固有の機種board_idを登録する。
2. 現在のCubeMX pin/peripheral contractと同一なら `F413_LAYOUT_MINI_R2` を使用可能。
   異なる場合は新layoutとplatform初期化分岐を実装する。MCUが同じという理由だけで既存layoutを指定しない。
3. classic固有のprofileを作り、half-cell=90mm、メカ寸法、極性、センサ校正、各走行値を設定する。
4. unitを登録し、下記のID登録と段階的HILを実施する。

型・resolver・profileの仕組みはclassicでも共通。host試験ではminiと同じboard_idのclassic、
異なる寸法／ゲインの選択、mini profile混入の拒否を確認する。

### 事前計算済み経路テーブルの注意

現在のKERI mode2 case6..9用テーブルはr2専用である。
r2.0とr2.1は格子形状・旋回速度・case 6〜9の直進設定を共有する。
ターンの所要時間は計画開始時に機体の入口・出口距離と事前計算した旋回時間から算出する。
大回り180°は角度と速度が同じで角速度上限に達しないため、旋回時間に √(基準角加速度 / 選択した角加速度) を掛ける。
3段階の速度で共通の比率を使う。入口・出口と大回り180°の角加速度以外を変更する場合はテーブルの互換性を再確認する。
`route_precomputed_compatible` はr2のみtrue、r3はfalse。
別profileでUART `K`、保存迷路からのKERI経路生成を要求すると拒否し、r2用テーブルを流用しない。
2026-09-27のr2互換復旧により、r2 mode2 case6は8月の固定検証pathへ戻した。
r3は保存迷路方式を維持する。case7..9は保存迷路と対応profileのテーブルが必要。
走行動作の機体別opt-inと再導入判断は `MINI_R2_MOTION_ISOLATION.md` を参照。
新機種へのKERI対応はprofile別のgeometry/timeテーブル生成・選択と実測確認が必要。
r2値を変更した場合も `tools/route_precompute/generate.py` / `--check` を必ず実行する。

## 初回ID登録（現在接続機を必ず確認）

通常のapp更新ではidentityを保持する。新機体は先にcommon appを書き込み、未登録SAFEを確認する。
F413 linkerのアプリFlash上限は1MiBとし、既存ツールの保護対象sector12..15へ
コード／profileが配置される前にビルドエラーにする。CubeMX再生成時もこの予約を維持する。

```sh
python3 tools/flashing/f413_identity.py inspect --sn <STLINK_SN>
python3 tools/flashing/f413_identity.py provision-empty \
  --sn <STLINK_SN> --machine <登録対象の機種名> --unit-serial <登録対象の個体番号> \
  --expected-uid <inspectで確認したXXXXXXXX-XXXXXXXX-XXXXXXXX> \
  --backup-dir build/identity/<新しい一意なbackup名> --allow-identity-write
```

このツールはMCU IDとUIDを確認し、sector15全128KiBを退避してから**全域が空の場合だけ**
68byteのidentityを `--skipErase` で書く。eraseコマンドは持たない。
書き込み後は全sectorを再読し、identity以外のbyteが変化していないことも検証する。
既存identity・非blank sector・UID不一致は書き込まない。backupディレクトリは再利用不可。
生成identity.binとmanifestは再登録用に別媒体にも保管する。既存IDの改名／置換はこのツールで行わず、
退避・対象・復旧方法を確認して保護領域の明示的更新手順を別途実施する。

リセット後に `ID machine=... unit_name=...` と `[MACHINE] profile=...`、
極性・encoder符号・half-cell・fan表示を確認する。CSVにはprofile ID、tune version、実効極性を併記する。
設定metaはdump時の設定なので、旧ファームのFRAMログは更新前にdumpして保管する。
調整記録・安定版manifestは `FW_TARGET + family + board_id + unit_serial + FW SHA + tune version` を一組で残す。

## 検証

```sh
sh tools/hil/run_f413_machine_tests.sh
python3 tools/hil/run_f413_runtime_goal_tests.py
python3 tools/hil/check_f413_param_coverage.py --compile-commands build/Debug/compile_commands.json
sh tools/hil/run_f413_motor_pwm_tests.sh
python3 -m unittest discover -s tools/flashing -p test_f413_identity.py
python3 tools/route_precompute/generate.py --check
cmake --build --preset Debug-stm32f413
cmake --build --preset Debug-stm32f405
git diff --check
```

2026-09-06、接続中のr3で以下を確認済み（`GIT=49497cc DIRTY=1`）。

- 空IDでは `[SAFE] machine=identity-invalid`、モータ／ファンtimer未初期化。
- UID `00280047-31335117-34313932` を `mini_r3_0_unit001` として登録。
  全sectorの退避・空判定・eraseなし書込み・全sector読戻し比較が成功。
- 起動時にprofile `0x00030001`、左右前進IN2 High、half-cell 45mmを自動選択。
- UART `i,w` はIMU WHO_AM_I `0x6B`、壁ADC取得ともPASS。
  `K,+` は非対応のr2事前計算テーブル利用を拒否。いずれも非モータ／NVM読取のみ。
- 通常のapp更新を再実施してもidentityと選択結果を保持。
- 最終SWD確認でモータPWM・STBY・方向出力およびfan dutyはOFF、CFSR/HFSR=0。

退避先は `build/identity/mini_r3_0_unit001_20260906_0203/`、詳細・ログ名・hashは
`docs/ai/WORKLOG.md` に記録。host試験とF413/F405ビルドもPASS。
今回モータは動かしていない。r2の実機確認、r3の走行調整、classic実機の追加は別途必要。
モータや床上走行は `docs/ai/HIL_SAFETY.md` に従う。
