# Nightfall 2 エンコーダ基板

KiCad 10で[左](NF2-Encoder-L/NF2-Encoder-L.kicad_pro)と[右](NF2-Encoder-R/NF2-Encoder-R.kicad_pro)を個別に開きます。共通のシンボルとフットプリントはこのディレクトリにあります。機体前方を向いたときの左右です。

| 取付位置 | 外側（ディスク側） | 内側（主基板との接続側） | 入稿ファイル |
| --- | --- | --- | --- |
| 左 | F.Cu、IC1、白い L | B.Cu、R1、C1、EC_L | NF2-Encoder-L.zip |
| 右 | B.Cu、IC2、白い R | F.Cu、R2、C2、EC_R | NF2-Encoder-R.zip |

各板に NJL5820R-TE4 1個、180 Ω 1個、100 nF 1個を載せます。抵抗とコンデンサは0402（1005メートル）です。センサの1番は白丸で示します。左は外側から見て左上、右は外側から見て右下です。センサを外向き、端子列を下にして主基板に垂直にはんだ付けします。KiCadの表面表示では左右とも画面左が前方です。

| 前からの順序 | 主基板のY（mm） | 端子番号の末尾 | 接続 |
| --- | ---: | ---: | --- |
| 1 | 99.6665 | 1 | +3V3、5番とLED直列抵抗 |
| 2 | 100.5555 | 2 | GND、1・2番 |
| 3 | 101.4445 | 4 | A、4番 VOUT1 |
| 4 | 102.3335 | 3 | B、3番 VOUT2 |

主基板上の列は X=82.35 / 117.65 mm。前後ピッチは0.889 mm、子基板側ランドは0.36 × 0.70 mmです。miniのランド順をそのまま流用するとA相とB相が入れ替わります。

## 寸法と実装

2026-12-27にSOLIDWORKSで Classic-Mouse/Nightfall-2/CAD/Nightfall-2_v1.SLDASM を読み取り専用で開き、各ボディの面と頂点を組立座標で確認しました。右の Encoder-Base-PCB-1 と NJL5820R-1 がモデルにあり、左は両ディスク軸に合わせて左右対称にしました。

- mini r2のKiCad外形は3.45 × 7.00 mm、p02は3.45 × 5.00 mm。厚さは0.80 mm。モデルのセンサ下の深さ0.10 mmの凹部は位置の参照に使い、通常の表面実装用に平坦な基板としました。センサ背面は凹部の外の基板面に一致します。
- センサ中心は前端から1.50 mm、下端から2.20 mm。ディスク軸から前方0.169025 mm、上方5.00 mmで、[63スリット版](../Encoder-Disk-63/)の設計半径は5.002856 mm。接点列の中央は幅の中央にあるため、CAD位置では主基板ランド中心より0.055975 mm後方に寄ります。主基板の0.5996 mm角ランドの幅内に収まります。
- [データシート](../../../../../docs/datasheets/NJL5820R_J.pdf)の2、8、10ページで端子と移動方向を照合。LEDの窓を前方に向けるため、1番と6番を結ぶ方向が上下、1～3番の並ぶ方向が前後です。SOLIDWORKSの簡略モデルとデータシートでは縦横の寸法表記が入れ替わります。ランドはデータシートの0.80 × 0.60 mm、列間1.80 mm、ピッチ0.92 mmを使用しました。
- 組立の主基板厚は0.80 mm、主基板KiCadは0.60 mmです。組付け後に実際の軸高を確認してください。モデル上のセンサ外面とディスクのすき間は1.50 mm、特性測定条件は0.50 mmです。固定前に面振れ、A/B相の位相・符号、手回しでの252カウント/回転を確認してください。実機の光学特性は未確認です。

## 製造データ

[製造条件](https://jlcpcb.com/capabilities/pcb-capabilities)に合わせ、左右別々の単板、FR-4、2層、0.8 mm、黒レジスト、白シルク、1 oz、HASL、ビア両面テントを想定。銅箔から外周まで最小0.20 mm、配線幅0.15 mm以上、各板のビアは外径0.45 mm、ドリル径0.25 mmの5か所です。

KiCad 10.0.3で左右ともERC、DRC、未配線、回路図照合は各0件。ZIPから外形線の中心、両面の銅箔とマスク、ドリル座標を読み戻し、各面の銅箔が5つの独立したネットになり、各ビアで対応する端子どうしが導通することを確認しました。実物での導通試験は未実施です。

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
  zip -j "$out.zip" "$out"/*.gt[los] "$out"/*.gb[los] "$out"/*.gm1 "$out"/*.drl
done
```
