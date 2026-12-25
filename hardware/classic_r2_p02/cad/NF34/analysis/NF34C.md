# NF34C の解析を再現する

[試作の寸法とモータの条件](../NF34C.md) と [実測記録の評価](BENCH.md) を参照してください。解析はすべてオフラインで、ドライバの出力や基板の設定を変更しません。

## データの見方

配布用 ZIP を展開した最上位の `Analysis` が結果のルートです。`Source` 内のソースはこのリポジトリの `hardware/classic_r2_p02/cad/NF34` に対応します。コード実行例は展開したディレクトリ内から実行します。現行の出力先はローカルの `cad/export/build/NF34-Closed` です。前版 NF34E の結果は `cad/export/build/NF34` に分離しました。

| ファイルまたはフォルダ | 内容 |
| --- | --- |
| `cases.json` | 流体、構造、回転、気体、移動格子、STEP からの流体領域生成の入力。結果表の case と対応 |
| `transient.csv`、`per_revolution.csv` | 非圧縮 MRF の最終 2 回転の統計と 1 回転ごとの集計 |
| `mesh_quality.csv`、`shaft_power.csv` | メッシュ・流量収支・最終回転差の検査、軸動力の圧力と粘性の内訳 |
| `CFD-time-series.zip` | 圧力、力、モーメントの履歴。絶対圧や全圧ではなく入口の面平均静圧を評価 |
| `Moving` | 非圧縮の実回転。全周は移動格子と静止格子の間に 3 組の cyclicAMI。1 流路は軸対称の静止面に沿って全格子を回転 |
| `Gas` | 空気を理想気体とした温度・圧力の感度。`moving_grid` で移動格子を識別 |
| `Tetra` | 製作 STEP から独立に作った四面体で、丸い翼端や根元を含めて再計算。`Tetra/Moving` は同じ四面体を回転させた計算 |
| `fan_map.csv`、`Electrical` | 流量と圧力の関係、モータのトルク、電池、巻線電流、Duty、起動時間の比較 |
| `Families` | 各形状を同じ CdA や同じ負圧で比較。`Moving` の中にある同名のフォルダは移動格子の結果 |
| `Structure` | 回転体の線形と有限回転の計算、マウントの単位荷重・接触、軸穴とすきまの感度 |
| `Footprint` | 取り付けるフィルムのシール線を主板輪郭から内側にずらした場合の投影面積 |

長さは主に mm、流量は全周 L/min、速度は rpm、トルクは mN·m、流体に対する軸動力は mW です。電気系の表では電力は W、エネルギーは J です。`axial_N` は羽根車が主板側に引かれると負、電気系の `thrust` は下向きの大きさを正とします。`suction_Pa`、`pa` は負圧の大きさです。機体への力を gf に換算する係数は `面積 cm² / 98.0665` です。

## 流体系の仮定

- 半径 23 mm までの底面空間に軸対称な流量境界を置き、上側は大気に開放します。車高 1.2 mm、板の Z = −0.40 〜 0、φ14 吸気口、φ34 ポケット、基板の下面 Z = 10.60、φ8 の貫通と φ7 のモータを表現します。初期探索の単純化形状は例外です。全周では Y 字支持体を格子に沿って近似します。スカートのめくれ、タイヤ、部分的な床の凹凸、走行風は直接解きません。
- 非圧縮は ρ = 1.20 kg/m³、動粘度 1.51 × 10⁻⁵ m²/s。乱流は k–ω SST が基準で、層流、格子、時間刻み、壁面層、領域とすきまを変えて比較します。圧力差は境界面平均の値です。遠心圧力を別に加算しません。
- 1 流路は周期境界。全周の流量を羽根枚数で割り、トルクと軸荷重だけに枚数を掛けます。1 流路の基本格子は六面体で、対数らせんの幅と根元の丸みを近似し、翼の端は角のある形状です。ゴム・アクリルの流体内での逐次変形は解かず、構造計算のたわみと軸方向の沈みを移して再計算します。マウントの傾きは最小すきまに反映し、流れでは周方向に一様とします。
- 回転座標系の MRF は `simpleFoam` で初期化し、`pimpleFoam` で非定常計算します。実回転はこの最終場の絶対速度を引き継ぎ、MRF を取り除いて実際に格子を回します。静止壁の絶対速度をゼロ、羽根車の壁を `movingWallVelocity` とします。周囲の支持部を含む全周と、支持の腕を除いた周期モデルを照合します。
- 四面体では製造用 STEP の外面を流路から切り取り、軸穴をふさいで外周のすきまと変形を反映します。角の丸みや露出面の面積を確認するための独立な感度計算です。対流には一次風上差分を使うので、形状の効果と格子や数値拡散の違いが同時に含まれます。主計算の補正係数には使いません。
- 気体は `rhoPimpleFoam`、大気圧 101325 Pa、入口 294.16 K、定比熱、気体の粘度 1.812 × 10⁻⁵ Pa·s、Pr = 0.71。断熱壁の計算と壁温を固定した計算は別の仮定です。空気の温度上昇はモータ巻線温度や樹脂温度を予測する値ではありません。
- `walls.csv` は最終瞬間の壁面トルクを力の履歴と照合します。`moment_balance.csv` は静止壁に伝わるトルクと出入口の角運動量流束を差し引いた残差です。瞬間の蓄積、開放端の粘性項、離散化誤差を含むので、残差で負荷トルクを補正しません。
- `Momentum/turn_balance.csv` では収録した最終場からさらに 1 回転を計算します。軸まわりの角運動量について、回転壁の入力から静止壁の受取り、正味の流出、領域内の時間変化を差し引きます。壁の力は全時間ステップ、開放面の対流項は 1 周 105 回、蓄積は両端のセル体積積分を使います。流入もあるため、正味流量と流出口の代表速度だけでは対流項を求められません。移動格子では流束に格子に対する相対流量、角運動量に絶対速度と回転後の位置を使います。圧力のモーメントがゼロとなる軸対称の開放面を想定し、開放面の粘性、空間・時間離散化、積分誤差を残差に含めます。
- 互いに条件の違う結果を単純に平均したり、低下率を機械的に掛け合わせたりしません。形状、メッシュ、回転の扱い、密度、温度の各仮定に対する感度として使います。
- 追加の 1 回転から得た半径別の力は、同じ軸方向の面法線とセル圧力を使って再配分し、各サンプルで力の履歴と照合します。構造荷重の名前が `Avg` で始まるものは 105 時点の平均です。残りの CFD 圧力を与えた解析は指定した最終時刻のものです。`flux.csv` は各半径で符号を分けて集計した格子に対する体積流量です。

## 形状と負荷の対応

記号 `C140` が NF34C、`M150` が外周リングのない比較形状 NF34P です。`M160`、`W010`、`W011`、`W071`、`D0T68` が比較対象です。`D0T68` は前回の NF34E の外形に φ0.97 の穴を適用した比較形状です。写真の既存機の形状は不明です。

`NC140R54` は C140 の 54,000 rpm、基準流量の MRF 計算です。`Z`、`R`、`H` では 54,000 rpm で 0、4.27、14.8 L/min、それ以外は回転数に比例させた流量を指定します。移動格子の対応関係は `cases.json` の `moving` の `source` に記載しています。`DC140R54` は `NC140R54` から再開した 1 流路、`MoveC140R54B` は支持体も含めた全周です。流量を直接指定した比較と、一定の漏れ係数で釣り合いを求めた比較を区別してください。

`Families/rim_screen.csv` は外周リングのある候補を個別に再計算した予備比較です。回転数を 54,000 rpm、流量を 4.27 L/min にそろえ、MRF と同じ格子で移動格子計算を続けます。両方で負圧が同等以上かつ負荷トルクが同等以下となる別案があるとき、少なくとも 1 項目が上回れば `dominated_by` にその名前を載せます。微小な差でも判定するため、結果に有意差があるとは限りません。

両計算法の負圧とトルクの比のうち小さい方で並べます。この指標は同じ速度における負圧と軸動力の比に比例します。実効電流上限での負圧順位は別途、複数速度・流量の試算で確認します。`preliminary_peak_MPa` は全案で同じ基準荷重を使い、`reloaded_peak_MPa` は各案の MRF 最終場の荷重と細かいメッシュを使った最大主応力です。いずれも軸の実効締め代をゼロと仮定しています。同じ形状の最終計算とは、反りと荷重の反映順序が異なります。

1. 流量 3 条件の間は直線補間します。漏れの式 `Q [L/min] = 0.06 CdA [mm²] √(2 Δp [Pa] / ρ)` との交点を各回転数で求めます。CdA は流量係数と開口面積の積で、スカートの有効吸着面積とは異なります。
2. 交点の圧力とトルクの回転数依存性を対数補間します。低速の起動時のみ最初の節点の圧力を回転数の 2 乗、トルクを 1.8 乗でつなぎます。最高節点より上には外挿しません。
3. `winding.py` でオン・環流・電流ゼロの各期間を解析的に積分します。`operating.py` で巻線実効電流の上限を守って停止から加速できる範囲を調べます。固定 Duty での定常状態はこの制御を仮定しません。
4. `ranking.py` は同じ CdA、電源、巻線の上限で各案を比較します。さらに主応力を回転数の 2 乗で換算した 8、10、12 MPa の比較も収録しています。材料の安全率、疲労寿命、許容応力を決める数値ではありません。
5. `runup.py` は速度ごとに、銅損に時間の重みを足し、余剰トルクで割った値を最小にします。`time_price_W` は起動時間と積算銅損を比べるための重みです。実際の電力に加えません。比較の慣性には造形品だけを含み、慣性を増せば同じ電流条件で時間と積算銅損が比例して増えます。固定指令を生成するコードはありません。

`Electrical/coupled_screens.csv` では電気的な到達範囲に機械側の仮の条件を重ねています。静止すきま 0.30 mm、実際の穴の締め代ゼロのモデルで、すきま・最大主応力を構造計算した回転数の二乗に対して区分線形補間します。回転を上げる途中で最初に制約にかかる点を採用します。`drive_Pa` は電気条件だけの上限、`pa` はすきま・応力を加えた比較値です。構造の最初の節点に届かない場合は空欄です。`Structure/flow_match.csv` には荷重計算時の指定流量と等価漏れ面積 0.90 mm² の釣り合い時の流量、両者の軸荷重差を収録します。下限すきまや応力の設定は感度を調べるもので、材料やモータの許容値ではありません。

`Electrical/reachable_stats.csv` は電源・モータ・スカートを振った各条件での到達判定です。全組合せは各周波数 864 通りで、確率分布を置いていません。各条件でモータ定数が既知で、実効電流を制限できると仮定します。電圧が足りて定常点があっても、そこまで加速できない場合があります。到達回転数が最初の節点に届かなければ負圧の値は空欄です。試験の成功率や製造ばらつきの保証を示す表ではありません。

## 始動も含めた 1 回のエネルギー

`hold_energy.py` で NF34C と NF34P の起動から負圧維持までを比べます。比較用 NF34P の慣性と流量マップは `Analysis/Comparison/NF34P` に収録しています。前の機体の実測値は使用しません。各案で静止から独立に加速して、同じ負圧で同じ時間だけ維持します。モータのロータと軸の慣性、空気の回転開始、停止、温度上昇に伴う定数の変化は含めません。指定時間は計算の例で、連続運転できる時間ではありません。

- `Moving/Electrical/hold_limits.csv` は両案がその圧力に達するかを示します。電気条件での到達圧力に 0.1 Pa 以内まで近づく目標は、加速時間の評価から除外しています。
- `hold_points.csv` は実効電流の上限で最速となる理想加速と、起動時の銅損を最小にする理想加速を記録します。圧力に漏れ流量を掛けた `air_W` と入力の比は、漏れがないとゼロになります。吸着力の基準には同じ目標負圧での巻線発熱と入力電力を使います。
- `hold_energy.csv` の `saved` が正なら外周リング付きの方がエネルギーを節約できます。各条件で始動時に余計に使うエネルギーを、定常時に節約する電力で割ると損益が一致する維持時間になります。`after` はその時間より長いと NF34C が有利、`before` は短いと有利、`always` は全時間で有利、`never` は有利な範囲なしです。

## 構造系の仮定

- 周期拘束した 1 ピッチの四面体で遠心力と空気の軸方向荷重を扱います。半径ごとの荷重は `Structure/Loads` に置き、積分力を保って転写します。弾性率 1.0 GPa、ν = 0.35、密度 1190 kg/m³ の等方材を基準とします。寸法公差、熱膨張、クリープ、疲労は別問題です。
- `spin.py` では幾何学的非線形性を考慮し、軸保持域を固定します。固定域に変位を課す締め代の感度は線形弾性の範囲外になることがあります。`bore_contact.py` はこれと別に、微小変形で軸が穴を押せる方向だけに接触反力を許します。圧力分布に比例して軸力とトルクを分担すると仮定し、必要な接線力と法線力の比を計算します。実際の摩擦係数、抜け荷重、滑りの発生は未測定です。入力の締め代は実測の軸径と穴径の差を想定し、公称差を実物の締め代としては扱いません。
- `bracket.py` の Y 字板の単位荷重と `contact.py` の圧縮だけを受けるスペーサの計算を分けます。`clearances.csv` と `contact_gap.csv` の最小値はマウントの傾きが最も不利な方位にある場合のすきまです。負の値は干渉の予測です。回転体の反り、軸の沈み、傾きを二重に差し引かないでください。
- `spin_modes.py` は回転による幾何剛性とジャイロ効果を含む軸固定の固有振動数の比較です。アセンブリ全体の共振がないことを示す計算ではありません。

## ポケット底のたわみ

`pocket_plate.py` は内半径 7 mm、外半径 17 mm、厚さ 0.40 mm の円環だけを取り出した感度計算です。CFD 最終時刻の主板の上面圧と下面圧の差を面積で重み付けし、各円環で一様とします。下向き、つまり羽根から遠ざかる向きを正とします。自由端の内周で曲げモーメントと横せん断力をゼロ、外周は変位ゼロとして固定と単純支持の 2 通りで比較します。[Wierzbicki の円板曲げの解説](https://eng.libretexts.org/Bookshelves/Mechanical_Engineering/Structural_Mechanics_%28Wierzbicki%29/06%3A_Bending_Response_of_Plates_and_Optimum_Design/6.02%3A_Deflections_of_Circular_Plates) の薄板方程式を用い、区間ごとにたわみ、勾配、曲率和、せん断力をつなぎます。

弾性率 20、70 GPa、ポアソン比 0.30 は仮定です。主板材や周囲の固定条件を同定する計算ではありません。全体の反り、接着部の浮き、軸受の動きは含みません。感度計算用の `FloorPin` と `FloorFixed` で始まるケースは、20 GPa としたときの変位を一度だけ空気領域に反映します。外周の動きを拘束した計算なので、剛体の主板を基準にしたすきまに、計算した吸気口での変位量を一律に足さないでください。

## 再計算の例

OpenFOAM v2606 と CPython 3.12 で確認しました。CAD と構造用の Open CASCADE を同じ Python プロセスに読み込まないようにします。検証用の assert が動く通常モードで実行します。新規の作業先を使い、元の比較結果は残します。

```sh
python -m pip install -r Source/requirements.txt -r Source/analysis/requirements.txt
python Source/production.py Rebuilt --design NF34C --reference CAD/NF34C-Mounted.step
python -m unittest discover -s Source/analysis
python Source/analysis/verify_series.py Analysis
python Source/analysis/verify_series.py Analysis/Moving
python Source/analysis/verify_series.py Analysis/Tetra
python Source/analysis/verify_series.py Analysis/Tetra/Moving
python Source/analysis/operating.py Analysis/fan_map.csv --area 0.9 --hz 100000 --rms 0.95
python Source/analysis/operating.py Analysis/Moving/fan_map.csv --area 0.9 --hz 100000 --rms 0.95
```

展開した解析一式で電気系の表を作り直すには次のコマンドを使います。STL の検査記録と CFD の設定を照合し、リングの有無、入口位置、羽根高さ、板厚が一致する場合に計算します。指定先の集計表と電流計算ページを更新するので、配布物のハッシュ値を残す場合はコピー上で実行します。オプションなしでは流量マップと計算ページだけを更新します。

```sh
python Source/analysis/study.py . --stages drive support variations ranking robust
python Source/analysis/hold_energy.py . --economy
python Source/analysis/rims.py Analysis --strict
```

OpenFOAM の環境を有効にしたシェルで以下を実行します。`--prepare-only` で流体計算の実行前までを検査できます。再利用する元の解を直接指定しない場合は、必要な MRF ケースから生成します。全周の並列ケースは Open MPI を使います。

```sh
python Source/analysis/replay.py Analysis/cases.json flow NC140R54 Scratch
python Source/analysis/replay.py Analysis/cases.json moving DC140R54 Scratch
python Source/analysis/replay.py Analysis/cases.json moving MoveC140R54B Scratch
python Source/analysis/turn_budget.py TorqueCheck Scratch/NC140R54 Scratch/DC140R54
python Source/analysis/turn_summary.py Audit TorqueCheck
python Source/analysis/pocket_plate.py PlateCheck Scratch/DC140R54
python Source/analysis/replay.py Analysis/cases.json gas C140RotAd54t28 Scratch
python Source/analysis/replay.py Analysis/cases.json tetra CadC54 Scratch
python Source/analysis/replay.py Analysis/cases.json moving_tetra DCadC54 Scratch
python Source/analysis/replay.py Analysis/cases.json structure ANC140R54h270 Scratch
python Source/analysis/replay.py Analysis/cases.json spin NLANC140R54h270n540 Scratch
```

`cases.json` は解を生成した入力です。時系列の再集計は非定常計算そのものを繰り返さずにできます。CFD と構造解析を再実行した場合、メッシュ生成や並列和の差、非定常の渦の位相で瞬間値は変わります。総流量、回転平均、時間変化と格子感度で評価します。
