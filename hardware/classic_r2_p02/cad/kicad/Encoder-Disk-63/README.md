# Nightfall 2 エンコーダディスク

[KiCad 10で開く39枚取りの原本](Encoder-Disk-63.kicad_pcb)と[単体のフットプリント](Nightfall.pretty/Encoder-Disk-63.kicad_mod)です。左右で共用します。ステンレスの残る部分を反射面に、スリットから見えるホイール側を低反射面に使います。

## JLCPCBへの指定

`cad/export/build/Encoder-Disk-63-100x100-39up-JLCPCB.zip` をステンシル単品として入稿します。主基板のはんだ印刷用ステンシルとは別注文です。指定は枠なし、片面 Top、板厚 0.20 mm、カスタム外形 100 × 100 mm、位置マークなし。6枚と5枚を交互に7段並べ、左右19組と予備1枚を取れます。

横ピッチ16.40 mm、縦ピッチ13.70 mmで、偶数段を8.20 mmずらしました。斜めに隣り合う中心の距離は15.9665 mmです。外周溝の間に残る金属の最小幅は0.327 mm、シート端から開口までの最小余白は1.088 mmです。いずれもGerber上の値で、外周近くの加工可否は製造元の確認が必要です。

[JLCPCBの注文手順](https://jlcpcb.com/help/article/instructions-for-stencil-order)と[開口処理の説明](https://jlcpcb.com/help/article/opening-process-standard-of-stencil)に従い、備考欄で等倍加工を指定します。プレビューでは各円板の中央穴が一つに抜け、外周のタブが4本とも残ることを確認してください。

> Optical encoder discs. Cut the Top Paste (GTP) apertures exactly 1:1, through the sheet. Keep all 39 discs in 7 staggered rows (6/5/6/5/6/5/6). Each disc has 63 radial slots, one unsplit 5.50 mm center hole and four 0.32 mm wide outer arcs. Keep all four retaining tabs per disc. No aperture resizing, additional bridges or markings. GM1 is the 100 x 100 mm sheet outline only. Please contact me before any changes.

## 寸法の根拠

2026-12-24にSOLIDWORKSで開いていた `Nightfall-2_v1.SLDASM` の `Encoder-Disk-2` と `NJL5820R-1` を使用しました。両輪のディスクは同一部品です。センサは片側のみモデルにあり、パッケージ中心を読み取り位置と仮定しました。ディスク軸から面内の差は上下5.000 mm、前後0.169025 mm、半径は5.002856 mmです。

mini r2の原本は `Nightfall-mini-2e_v1/CAD/encoder_disk-master/100pr_encoder_disk.kicad_mod`（[satoshihamasuna/encoder_disk](https://github.com/satoshihamasuna/encoder_disk)）です。F.Pasteの50開口はR3.00～4.90 mm。保存済みの `Nightfall-mini-2e_v1.SLDASM` ではセンサ中心の半径が2個で異なり、開口帯中央R3.95に近い組（Disk〈1〉とNJL〈1〉、R3.952107）を採用しました。もう一方はR3.500です。

| 読み取り円上の設計値 | mini r2 基準 | classic r2 p02 |
| --- | ---: | ---: |
| スリット数 | 50 | 63 |
| 平均開口幅（mm） | 0.24932 | 0.24932 |
| 平均金属幅（mm） | 0.24732 | 0.24963 |
| 1周期（mm） | 0.49664 | 0.49895 |
| 4逓倍（count/rev） | 200 | 252 |

- 50 × 5.002856 / 3.952107 = 63.29を63本に丸めました。mini側の3.6°の弧長0.248318 mmに原本の線幅0.001 mmが加わります。この開口幅を保つため、classicのピッチ5.714286°のうち開口角を2.855345°とし、残りを金属にしています。寸法はGerber上の値で、加工精度を示すものではありません。
- `Encoder-Disk.SLDPRT` に合わせて外径φ15.00、中心穴φ5.50、厚さ0.20 mm。開口の半径方向の長さはminiと同じ1.90 mm、両端の頂点はR4.05とR5.95です。内端の最小開口幅は0.20181 mm、隣接する開口間の最小金属幅は0.20206 mmです。
- 外周は幅0.32 mm、中心半径7.66 mmの円弧4本で抜きます。各タブの最小幅は0.40 mmです。タブ切断後は外周をφ15に仕上げます。ホイールのボスはφ5.50、内歯車の歯先はR7.50で、ともに公称の径差がゼロです。仮合わせでバリ、浮き、偏心を確認してください。

## 取付時の確認

[NJL5820Rのデータシート](../../../../../docs/datasheets/NJL5820R_J.pdf)の3、8、10ページを参照してください。

1. 8ページの移動方向は1～3番端子の並びと平行です。10ページの外形図では2.5 mm辺に相当します。組立モデルではLED窓が前方、受光窓が後方にあり、[左右のエンコーダ基板](../Encoder-PCB/)もこの向きです。実装時に90°回さないでください。
2. センサ外面からディスク手前面までのCAD上の距離は1.50 mmです。データシートの特性測定は0.50 mmで、1.50 mmでの読み取りは未確認です。試作では基板の取付位置やスペーサーで間隔を調整できるようにし、面振れによる接触も確認してください。
3. 接着剤は読み取り帯を避け、スリットの背景が赤外線で低反射になることを確認します。手回しでA/B相の位相差と1回転あたり252カウントを確認してから使用してください。FWの換算値は変更していません。

## 再出力

このディレクトリで実行します。KiCad 10.0.3でDRC違反0件。注文ZIPのGerberを読み戻し、39枚すべてについて開口数、等間隔、半径、読み取り円の開口幅、中心穴径、外周径、タブの幅と金属の連結を確認しました。加工品の検査と実機での信号確認は未実施です。

```sh
mkdir -p ../../export/build/encoder-plot
kicad-cli pcb drc --exit-code-violations -o ../../export/build/encoder-plot/drc.txt Encoder-Disk-63.kicad_pcb
kicad-cli pcb export gerbers --layers F.Paste,Edge.Cuts --no-netlist --precision 6 \
  -o ../../export/build/encoder-plot Encoder-Disk-63.kicad_pcb
cd ../../export/build/encoder-plot
zip -j ../Encoder-Disk-63-100x100-39up-JLCPCB.zip Encoder-Disk-63-F_Paste.gtp Encoder-Disk-63-Edge_Cuts.gm1
```
