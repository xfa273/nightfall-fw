# mini_r2 wall distance calibration

## mini_r2_1_unit001 t0.9

2026-12-31、t0.8のmode 1 case 4が再び経路なしで終了した。Pixel 8の静止プレビューで
左下のマーカーの直上を (0,0)、北を上とした。走行中の実位置は撮影していない。
保存迷路の既知の壁と完走時の判定はこの配置に合う。今回の判定を先頭から再生すると
停止時のRAM迷路256セルと一致し、(4,6) から (1,0) への歩数は−1になった。

| action | ログ座標・向き | その座標で見える壁 | 記録した壁 | 記録と合う推定座標 |
| --- | --- | --- | --- | --- |
| 25 | (5,2) 南 | 左右 | 左右 | (5,2) |
| 26 | (5,1) 南 | 左右 | 前・左 | (5,0) |
| 27 | (4,1) 西 | 前 | 前・左 | (4,0) |
| 32 | (4,6) 北 | 前・右 | 左右 | (4,5) |

(5,1) から西へは壁で通れない。action 25の右壁切れは78.894 mmで、80 mmに届かずそのまま45 mm追従した。
action 26〜32を南に1区画移すと7回とも一致する。action 31で左壁切れを89.879 mmで検出して
追従を保留した時点ではすでに座標がずれている。停止直前の左418を壁なしにするだけでは最初の不一致が残る。

### 距離の切り分け

- 4走行のaction 21→25の判断間で公称360 mmに対し積算371〜372 mm。今回の目標も
  1666.532→2040.539 mmで374.007 mm増えた。区間終了から次の判断まで各6 msで、計約8 mm進んだ。
  r2の従来方式は[直進開始時の積算値に区間距離を加える](../../../platform/stm32f413/HM_Nightfall_f413_preorder/Core/Src/f413_search_step.c)。
- RAMは14.13 mm、200 CPR、0.221954 mm/count。今回のaction 21判断から右壁切れまで
  10記録点で左右とも1〜2 count/ms。連続波形や実移動距離がないため、間欠的な欠落や
  同区間の壁切れ位置のばらつき（451〜471 mm）の原因は未確定。タイヤ径・CPR・ADCは維持。
- [探索関数のホスト試験](../../../tools/hil/f413_search_distance_tests.c)で、300 mm/sの理想追従、
  壁切れ451 mm、区間間の余分な移動を10 ms相当と仮定すると、カウント欠落なしでも
  80 mm設定で5区画目の観測が496.49 mmまで遅れた。10 msは実測した6 msに加えて
  指令開始までの進みや終端超過も含め、4区画で約12 mmを再現するための等価時間。

[個体設定](../mini_r2_1_unit001/wall.inc)の `WALL_END_SEARCH_DEFER_MM` を
45 mmと90 mmの中点67.5 mmに変更。4走行の27件中、36.621 mm以下の23件は従来どおり、
78.894〜90.434 mmの4件は追従前に壁を読む。上のモデルでは451.19 mmで観測し、
直進なら次に499.49 mmで観測する。実走では (5,1) 直進、(5,0) 右折、(4,6) 左折を確認する。

## mini_r2_1_unit001 t0.8

2026-12-31、t0.7のmode 1直近3走行を比較。開始時を除く107回の判定を
`wall_read_*` から再計算し、全件で記録と一致した。壁の有無を決める4閾値と小回り入口は維持する。

| 走行順 | action 25の右壁切れ位置 | action 26、南向き (5,1) のFR / FL / R / L | 判定 |
| --- | --- | --- | --- |
| case 2 完走 | なし。次の直進で5.770 mm | 91 / 149 / 949 / 836 | 左右壁 |
| case 4 終了記録なし | 87.771 mm | 315 / 453 / 142 / 804 | 前・左壁 |
| case 4 経路なし | 90.434 mm | 315 / 462 / 143 / 792 | 前・左壁 |

直近はaction 25の直進で壁切れ後の45 mmを含め約137 mm進んだ。以降7回の壁の並びが
完走時のaction 27〜33に一致。北向き (4,6) でFR 111 / FL 137 / R 1108 / L 534、
左右壁、前方開放、歩数−1で終了した。実位置は未計測だが、分岐の手前の観測を飛ばして
座標が1区画ずれた可能性が高い。

[個体設定](../mini_r2_1_unit001/wall.inc)の `WALL_END_SEARCH_DEFER_MM` を暫定80 mmにした。
90 mm探索直進の最後の10 mm以降に壁切れを検出した場合、その位置で区画を進めて壁を読む。
次の判断が直進なら通常の90 mmに代えて45 mm追従し、旋回やフェーズ終了なら持ち越さない。
他の18件は全て36 mm以内で従来通り。半区画の減速後バッファと最短走行は対象外。
次の実走で (5,1) と (5,0) を順に記録できるか、(4,6) で前・右壁になるかを確認する。

## mini_r2_1_unit001 t0.7

2026-12-31 [単壁測定](mini_r2_1_20261231.csv)から選定した[個体別の初期値](../mini_r2_1_unit001/wall.inc)。
壁ありは補正済みADCが閾値を超えたとき。探索の倍率は1.0。実際の迷路での旋回位置や複数壁反射は未検証。

| チャンネル | 閾値 | 距離換算 | 壁あり側の測定点 | 壁なし側の測定点 |
| --- | ---: | ---: | --- | --- |
| FR | 210 | 105.5 mm | 105 mmで213 | 110 mmで186 |
| FL | 280 | 106.4 mm | 105 mmで290 | 110 mmで256 |
| R | 420 | 67.2 mm | 65 mmで454 | 70 mmで382 |
| L | 310 | 67.4 mm | 65 mmで338 | 70 mmで282 |

前壁判定はFRかFLのどちらか一方で成立。入口90 mmの335 / 438を通し、側壁だけの最大178 / 227を除外する。
距離を使う補正ではFR・FL・合計の全てが有効なことが必要。側壁は65 mmと70 mmの中間付近で左右の検出距離を揃えた。
前壁だけでも55 mmでは側面に700 / 552が入るため、近い前壁の影響はこの閾値だけでは除去できない。

小回りの前壁補正は、機体中心から壁までの距離が前壁目標以下になると進入を終える。
通常は `WALL_TURN_REFERENCE_MM − dist_offset_in` を目標とする。
最短 mode 2 は t0.37 から左右共通で `front_wall_target_tenth_mm = 815`（81.5 mm）を使用する。
前壁を検出できない場合の進入距離は従来どおり7.5 mm。ほかのモードは設定値0で通常の計算を使う。
入口基準は90 mm（FR 335 + FL 438 = 773）。この機体では停止時の中心合わせ目標45 mmから独立させた。
他個体の設定0は従来の `F_ALIGN_TARGET_MM + DIST_HALF_SEC` を使う。
ターンの幾何と速度は維持。下表の合計値は実装のPCHIP換算で距離条件を満たす最小整数で、互換用の `val_offset_in` は使わない。

| 小回り | 入口距離 mm | 前壁目標 mm | FR + FL |
| --- | ---: | ---: | ---: |
| 探索 case 1 | 8 | 82 | 995 |
| 探索 case 5 | 10 | 80 | 1061 |
| 最短 mode 2 | 7.5 | 81.5 | 1011 |
| 最短 mode 3〜5 | 4 | 86 | 876 |
| 最短 mode 6 | 2 | 88 | 823 |
| 最短 mode 7 | 10 | 80 | 1061 |

## mini_r2_1_unit001 (2026-12-31, t0.6)

[The supplied measurements](mini_r2_1_20261231.csv) retain all four readings
for each of the 39 placements. Distances follow the requested body-centre to
wall convention. Treat the readings as offset-corrected UART deltas and keep
the acquisition offsets unchanged. The actual offsets and raw saturation flags
were not supplied. The date records receipt of the data.

Profile `0x00020101` uses `mini-r2.1-wall-centre-t0.6`. Select FR and FL only
from the front sweep and add them at equal distances. Use R only from the right
sweep and L only from the left sweep. Every selected series strictly decreases.
PCHIP uses all measured knots, including low-signal endpoints.

| Channel | Points | Measured range (mm) | Delta at 45 mm | Farthest measured point passing signal threshold (mm) |
| --- | ---: | ---: | ---: | ---: |
| FR | 15 | 40–110 | 2491 | 110 |
| FL | 15 | 40–110 | 2685 | 110 |
| FR+FL | 15 | 40–110 | 5176 | 110 |
| R | 12 | 23–80 | 1043 | 75 |
| L | 12 | 23–80 | 807 | 65 |

Runtime checks still apply. At the existing strict side threshold of 300,
R at 80 mm and L at 70–80 mm are low-signal. Side control uses ADC deltas
and a separate corridor-centre calibration. The two independent side readings
at 45 mm do not establish those control baselines. The front target remains
45 mm and the near limit remains 42.5 mm. No changes to r2.0 or r3 calibration.

For reproduction from the repository root, select only the channels facing the
measured wall before fitting. The source uses distinct column names to prevent
accidental averaging across orientations.

```sh
set -e
p=params/f413_preorder; d=build/r21_cal_20261231; mkdir -p "$d"
awk -F, 'BEGIN {OFS=","; print "distance_mm,fr_delta,fl_delta,r_delta,l_delta"}
  $1=="front" {print $2,$3,$4,"",""}
  $1=="right" {print $2,"","",$5,""}
  $1=="left"  {print $2,"","","",$6}' "$p/calibration/mini_r2_1_20261231.csv" > "$d/knots.csv"
python3 tools/logging/fit_sensor_distance.py "$d/knots.csv" --emit-c "$d/r2_1_distance_lut.c" > "$d/fit.log"
diff -u "$p/mini_r2_1_unit001/distance_lut.c" "$d/r2_1_distance_lut.c"
sh tools/hil/run_f413_machine_tests.sh
```

Before running, verify the same offsets, a clear no-wall reading, and
independent 45 mm placements. Check the corridor centre separately. Host tests
verify the conversion code and cannot validate physical distance accuracy.

## mini_r2_0_unit001 front sweep, 2026-10-04 (t0.5)

The user explicitly identified `front_centre_20261004.csv` as **mini_r2**
measurements with the body centre as the distance origin, like mini_r3.
Apply them to the current common F413 firmware/profile, not the separate
August restoration checkout `build/r2_august_goal01` / commit `99e44d9`.
The date identifies acceptance of the supplied data; no independent acquisition
timestamp, repeat count, unit identity or offset readback was supplied.

Columns follow the UART contract: distance, FR, FL, R, L. Only FR/FL form
front LUTs; FR+FL is summed at matching distances. Retain all 15 points at
40..110 mm, step 5 mm. The R/L columns are preserved as provenance, not lateral
calibration knots. No extra offset subtraction, averaging or smoothing is applied.
All three sequences decrease strictly; interpolation remains PCHIP.

| Body centre to wall | FR | FL | FR+FL |
| --- | ---: | ---: | ---: |
| 45 mm (alignment target) | 1421 | 1816 | 3237 |
| 80 mm | 277 | 409 | 686 |
| 90 mm (nominal turn entry) | 199 | 306 | 505 |
| 95 mm | 174 | 266 | 440 |
| 110 mm | 112 | 185 | 297 |

Active input ranges are FR112..1922, FL185..2442, sum297..4364. Outside them,
the existing extrapolation/invalid flags remain. The unchanged strict delta>160
per-channel guard rejects the supplied FR readings at100/105/110 mm; the sum
also fails its>320 guard at110 mm. These points still define interpolation but
are not valid front-control observations. Raw saturation and wall-presence
checks remain required. The supplied40..95 mm pairs pass the signal/range gates.

Set `front_distance_body_centre=true`, `F_ALIGN_TARGET_MM=45` and
`F_ALIGN_TOO_CLOSE_MM=42.5`, preserving the2.5 mm close margin. Existing turn
references derive from the same target: nominal90 mm, search82/80 mm. There is
no sensor-position or wall-thickness correction. The old LUT at2..62 mm and
7 mm target had a different, insufficiently documented origin; the numeric
target change does not establish a universal+38 mm physical offset or permit
a same-distance intensity comparison with the old measurements.

The existing centre-reference gate skips v1 FRAM distance warps, which contain
no reference/source-LUT identity, and clears RAM warps. It neither reads nor
rewrites the distance blob. `distance=MISS` / `params=0` is consequently expected
while the compiled LUT is active. Sensor offsets, saved wall bases, maze and
identity remain untouched; a future warp needs compatible, versioned provenance.

The r2 motion policy remains0 (August-compatible algorithms within the current
firmware), with its existing gains, geometry, goals and side LUT/reference.
No r3 algorithm is opted in. mini_r3 profiles/LUTs and F405 sources are unchanged.
The historical `../sensor_distance_calibration.csv` remains an archive.

## Reproduction and validation

```sh
python3 tools/logging/fit_sensor_distance.py \
  params/f413_preorder/calibration/front_centre_20261004.csv \
  --sensors fr,fl --emit-c build/mini_r2_front_20261004_generated.c
diff -u params/f413_preorder/mini_r2_0_unit001/front_distance_lut.c build/mini_r2_front_20261004_generated.c
sh tools/hil/run_f413_machine_tests.sh
sh tools/hil/run_f413_nvm_params_tests.sh
python3 tools/hil/run_f413_motion_compat_tests.py
python3 tools/hil/run_f413_runtime_goal_tests.py
sh tools/route_precompute/run_tests.sh
cmake --build --preset Debug-stm32f413
cmake --build --preset Debug-stm32f405
```

Host checks passed: all knots; monotone, bounded interpolation across every
integer ADC; range/low-signal/saturation/single-invalid-channel rejection;
front-entry accessor and82 mm crossing; profile isolation and side conversion;
old-warp rejection without NVM read/write; runtime goal/profile selection;
both profiles' historical control/search/path/mode comparisons;14,210 route
checks and both MCU builds. Compatibility comparisons use the same **current**
parameters on both sides, verifying algorithm preservation, not old-calibration
equivalence. F413 RAM274400 bytes / Flash388996 bytes in the working build.

The initial source-only validation performed no hardware operations. Numeric
knot agreement does not prove running stability or establish the cause of the
earlier failure. The subsequent requested application flash is recorded below.


## Requested application flash, 2026-10-04 06:34 UTC

User connected the machine and explicitly requested programming. Confirmed
mini_r2_0_unit001 / MCU UID00250029-31335117-34313932 before writing. Rebuilt the
current checkout and flashed `f8f8441 DIRTY=1` / t0.5, including the pre-existing
local r2 mode2 case3/4 acceleration2000 edits (not an August restoration image).
The firmware ELF/BIN and exact dirty-source patch are archived locally under
`build/r2_front_flash_20261004/`, with a SHA256 manifest and raw evidence.

Command sequence: probe/port listing; HOTPLUG1MHz read UID, full identity128KiB
and old app1MiB; read-only UART `|`; application flash once using V3MINIE
SN003B00273234511537333934, `--freq 1000 --mode UR --reset-mode HWrst`;
post-reset full app/identity upload; UART `|`, `w`, `n` at921600 baud on
`/dev/cu.usbmodem2124202`. Only app sectors0..6 were erased. Vendor verify and
all388996 post-reset app bytes match the archived BIN (SHA256
`51bc024f372a3cd6609d47c473e9bf55ce0b30236821d2251fa2887e335e7c63`).

Boot confirms correct unit, t0.5, policy0, `front_distance_reference=body_centre`,
target45.00/too-close42.50, NVM-GUARD LOCKED and OP mode0 idle. Wall acquisition
passes with front/right/left absent and no saturation. Full identity sector and
sensor/distance256B prefixes are byte-identical before/after. Saved offsets
FR10/FL15/R12/L23 and basesL666/R787/F52 remain unchanged; do not restore older
Sept27 values. NVM status remains sensorOK, distanceMISS (expected), mazeOK
known107 and trace198 records. Maze/trace were checked by status/count, not full
byte comparisons. UART is closed.

No motor/fan/run command was authorized or sent; no identity/calibration/maze/
trace-format write or mass erase. Physical alignment and running stability are
still unverified. Vendor write log:
`build/flashing_logs/stlink_20261004T063426Z_r7b81cln.log`.
