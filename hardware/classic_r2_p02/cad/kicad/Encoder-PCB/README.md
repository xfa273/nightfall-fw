# Nightfall 2 エンコーダ基板

KiCad 10で[左](NF2-Encoder-L/NF2-Encoder-L.kicad_pro)と[右](NF2-Encoder-R/NF2-Encoder-R.kicad_pro)を個別に開きます。共通のシンボルとフットプリントはこのディレクトリにあります。機体前方を向いたときの左右です。

| 取付位置 | 外側（ディスク側） | 内側（主基板との接続側） | 入稿ファイル |
| --- | --- | --- | --- |
| 左 | F.Cu、IC1、白い L | B.Cu、R1、C1、EC_L | NF2-Encoder-L-Castellated.zip |
| 右 | B.Cu、IC2、白い R | F.Cu、R2、C2、EC_R | NF2-Encoder-R-Castellated.zip |

各板に NJL5820R-TE4 1個、180 Ω 1個、100 nF 1個を載せます。抵抗とコンデンサは0402（1005メートル）です。センサの1番は白丸で示します。左は外側から見て左上、右は外側から見て右下です。センサを外向き、端子列を下にして主基板に垂直にはんだ付けします。KiCadの表面表示では左右とも画面左が前方です。

| 前からの順序 | 主基板のY（mm） | 端子番号の末尾 | 接続 |
| --- | ---: | ---: | --- |
| 1 | 99.6665 | 1 | +3V3、5番とLED直列抵抗 |
| 2 | 100.5555 | 2 | GND、1・2番 |
| 3 | 101.4445 | 4 | A、4番 VOUT1 |
| 4 | 102.3335 | 3 | B、3番 VOUT2 |

主基板上の列は X=82.35 / 117.65 mm、前後ピッチは0.889 mmです。miniのランド順をそのまま流用するとA相とB相が入れ替わります。

### 端面スルーホールとこて先の空き

[miniの半穴版 df315e3](https://github.com/xfa273/nightfall-fw/blob/df315e3044e7a02d884e90c45277d862a865101c/hardware/mini_r2_0/notes/kicad/ENCODER_CASTELLATED_PADS.md)と同じく、下辺上にφ0.30 mmのめっき穴を4個配置しました。表裏の銅箔とレジスト開口は0.60 × 1.20 mm、ペースト開口なし。センサランドとの間を0.18 mm確保するため、ランド中心を上に0.20 mmずらして、外形加工後に0.80 mm残します。下辺全体のめっきは不要です。

- 前端からの穴中心は0.505、1.281、2.170、2.945 mm。側辺から銅箔まで両端0.205 mmを残し、中央2点は主基板のピッチを維持しました。端子間の最小銅箔間隔は0.175 mm、穴端間は0.475 mmです。
- 手はんだは機体中心側から行います。RとCを上端に並べ、接続ランド上端から部品ランドまでの空きを左2.20 mm、右1.99 mm確保しました。各部品の本体までの公称距離は左2.51 mm、右2.30 mmです。実際のこて先と角度で当たらないことを仮組みで確認してください。

## 寸法と実装

2026-12-27にSOLIDWORKSで Classic-Mouse/Nightfall-2/CAD/Nightfall-2_v1.SLDASM を読み取り専用で開き、各ボディの面と頂点を組立座標で確認しました。右の Encoder-Base-PCB-1 と NJL5820R-1 がモデルにあり、左は両ディスク軸に合わせて左右対称にしました。

- mini r2のKiCad外形は3.45 × 7.00 mm、p02は3.45 × 5.00 mm。厚さは0.80 mm。モデルのセンサ下の深さ0.10 mmの凹部は位置の参照に使い、通常の表面実装用に平坦な基板としました。センサ背面は凹部の外の基板面に一致します。
- センサ中心は前端から1.50 mm、下端から2.20 mm。ディスク軸から前方0.169025 mm、上方5.00 mmで、[63スリット版](../Encoder-Disk-63/)の設計半径は5.002856 mm。CAD位置での端面穴と主基板ランドの中心差は最大約0.170 mm。幅方向のランドの重なりは最小約0.430 mmです。
- [データシート](../../../../../docs/datasheets/NJL5820R_J.pdf)の2、8、10ページで端子と移動方向を照合。LEDの窓を前方に向けるため、1番と6番を結ぶ方向が上下、1～3番の並ぶ方向が前後です。SOLIDWORKSの簡略モデルとデータシートでは縦横の寸法表記が入れ替わります。ランドはデータシートの0.80 × 0.60 mm、列間1.80 mm、ピッチ0.92 mmを使用しました。
- 組立の主基板厚は0.80 mm、主基板KiCadは0.60 mmです。組付け後に実際の軸高を確認してください。モデル上のセンサ外面とディスクのすき間は1.50 mm、特性測定条件は0.50 mmです。固定前に面振れ、A/B相の位相・符号、手回しでの252カウント/回転を確認してください。実機の光学特性は未確認です。

## 製造データ

[製造条件](https://jlcpcb.com/capabilities/pcb-capabilities)に合わせ、左右別々の単板、FR-4、2層、0.8 mm、黒レジスト、白シルク、1 oz、HASL、ビア両面テントを想定。端面接点以外の銅箔から外周まで最小0.20 mm、配線幅0.15 mm以上。外径0.45 mm、ドリル径0.25 mmのビアは左5個、右4個です。

**小径半穴はJLCPCBの保証範囲外です。** 専用加工の公称最小外形10 × 10 mm、穴径0.5 mmを下回ります。今回は依頼者の指定で[通常加工（Castellated Holes = No）](https://jlcpcb.com/help/article/what-is-castellated-holes)を選びます。製造可否はメーカー審査次第です。受入時にめっき欠け・銅バリ・隣接端子の短絡と表裏の導通を確認してください。特に左A、右Bはセンサ面から半穴を経由して内側に接続します。

KiCad 10.0.3で左右ともERC、DRC、未配線、回路図照合は各0件。ZIPから外形線の中心、両面の銅箔とマスク、ドリル座標を読み戻し、両面の銅箔がめっき穴を介して5つの独立したネットになり、対応する端子どうしが導通することを確認しました。実物での導通試験は未実施です。

このディレクトリから再出力します。ZIPには表裏の銅箔・マスク・シルク、外形とドリルだけを入れます。

```sh
set -e
for side in L R; do
  n="NF2-Encoder-$side"
  out="../../export/build/$n"
  mkdir -p "$out"
  kicad-cli sch erc --exit-code-violations -o "$out-erc.txt" "$n/$n.kicad_sch"
  kicad-cli pcb drc --all-track-errors --schematic-parity --exit-code-violations -o "$out-drc.txt" "$n/$n.kicad_pcb"
  kicad-cli pcb export gerbers -l F.Cu,B.Cu,F.Mask,B.Mask,F.Silkscreen,B.Silkscreen,Edge.Cuts -o "$out/" "$n/$n.kicad_pcb"
  kicad-cli pcb export drill --excellon-zeros-format decimal --format excellon -o "$out/" "$n/$n.kicad_pcb"
  zip -j "$out-Castellated.zip" "$out"/*.gt[los] "$out"/*.gb[los] "$out"/*.gm1 "$out"/*.drl
done
```
