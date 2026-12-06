# Classic R2 第二案の差分部品表

1台分。比較元は mini R3 の [mini-3a_v0 回路図](https://github.com/xfa273/nightfall-fw/blob/0e226bb0275378d1fed9fb1419634df50e91d78e/hardware/mini_r3_0/cad/kicad/HM_Nightfall-mini-3a/HM_Nightfall-mini-3a_v0.kicad_sch)。表の購入先は2026-12-06に掲載を確認したもの。手持ち数量は未確認。

| 箇所 | 数量 | 指定と実装 | 国内購入先・流用元 |
| --- | ---: | --- | --- |
| Q2 主電源 | 1 | 東芝 TJ60S04M3L、Pch −40 V、DPAK+。1=G、2/タブ=D、3=S。ゲートの15 Vクランプと抵抗はmini R3と共通 | [秋月 116297](https://akizukidenshi.com/catalog/g/g116297/) |
| Q3 吸引 | 1 | IRLML6344TRPBF、SOT-23。3.3 V GPIO駆動、2.5 Vでのオン抵抗は最大37 mΩ | mini R3共通。[秋月 106049](https://akizukidenshi.com/catalog/g/g106049/) |
| D4 吸引還流 | 1 | SM340A、40 V・3 A、SMA。帯側の1番をVBAT_SW、2番をQ3ドレインへ。ブザー側D3はBAS16WT1GW | [秋月 109915](https://akizukidenshi.com/catalog/g/g109915/) |
| U1 3.3 V LDO | 1 | NJM2884U1-33、500 mA、SOT-89-5。入力は回路図の `+5V`（設計値4.12 V） | p01共通。[秋月 110673](https://akizukidenshi.com/catalog/g/g110673/) |
| C26 走行電源バルク | 1 | 47 µF・25 V、有極性、φ6.3 × 5.5 mm。初期実装はルビコン 25SEV47M6.3X5.5。正極はVBAT_SW | [秋月 117577](https://akizukidenshi.com/catalog/g/g117577/) |
| C6、C8 | 2 | 0.1 µF、25 V以上、X7R、1005。左右ドライバ直近。C7、C9はmini R3の10 µF・25 V | 手持ちの耐圧確認。購入例は50 V品の[秋月 113377](https://akizukidenshi.com/catalog/g/g113377/) |
| IR_LED_FL0、FR0、L0、R0 | 4 | SFH4550、5 mm。1=K、2=A。3.3 V給電、直列10 Ω、mini R3と同じPJE260N02でパルス点灯 | Nightfall-Air共通。[ロボテナ SFH4550](https://store.shopping.yahoo.co.jp/robotena/e0089.html) |
| PT_FL0、FR0、L0、R0 | 4 | ST-1KL3A、2端子TO-18。1=エミッタ（ADC）、2=コレクタ（3.3 V）。投受光ともリードピッチ2.54 mm | Nightfall-Air共通。[ロボテナ ST-1KL3A](https://store.shopping.yahoo.co.jp/robotena/e0256.html) |
| R2FL0、R2FR0 / R2L0、R2R0 | 各2 | 1005サイズ。前方470 Ω、側方680 Ω。Airと同じ初期値 | KOA RK73B1ETTP471J / RK73B1ETTP681J。[フルタカパーツ RK73B1ETTP](https://www.furutaka-netsel.co.jp/maker/koa/rk73b1ettp) |
| P1 / TP5、TP6 | 1 / 2 | P1はmini R3共通のPH 2極。1=GND2、2=VBAT_RAW。TP5・TP6は部品不要の測定パッド | P1はmini R3と同じ基板側コネクタ |

## 基板配置と初号機での確認

- **バッテリ電流**はP1のハーネスで、**吸引電流**はJ2のモータリードで測る。吸引は走行前に始動して安定を待ち、走行中は設定Dutyを保持する。主電源の評価条件は「停止中の吸引始動」と「定常吸引＋左右走行の加減速」。PHの公称定格はAWG24で2 A。実際の線径と走行中の合計電流・接点温度を確認する。[JST PH仕様](https://www.jst-mfg.com/product/pdf/jpn/PH.pdf)
- **走行電源**はP1、Q2、U2/U3、吸引枝とGND2帰路を短く広く配線する。C6/C7とC8/C9を各MP6551のVINに、C26とTP5（VBAT_SW）・TP6（GND2）を走行ドライバの近くに置く。3S満充電12.6 Vで急減速時のVIN波形を各IC直近で測り、動作上限14 Vとの余裕とC26の容量を評価する。[MP6551](https://www.monolithicpower.com/en/products/motor-drivers-and-motor-controllers/mp6551.html)
- **吸引枝**はJ2の2番がVBAT_SW、1番がQ3ドレイン。D4、Q3、J2の電流ループを小さくする。走行前の始動と実インペラでの定常Dutyについて、モータ電流とQ3・D4の温度を確認する。MK07-3.3はメーカー表記1.2 V・3.3 Ω。3S用Duty上限は実測前の未確定項目。[Didelのモータ仕様](https://www.didel.com/microkit/pricelist/)
- **壁センサ**はメカマウントで投受光軸と高さを合わせ、前方・側方それぞれで近壁のADC飽和と最遠使用距離の点灯・消灯差を測る。
- **ライブラリ照合**ではmini R3と同じ手はんだ用U5ランドを引き継いでいる。回路図のEP端子49はGND、フットプリントの中央ランドは省略されている。U7の既存ランドにはNC端子19・20の番号もない。PCB設計時はU5の実装方式とU7の推奨ランドを確認する。[mini R3の設計記録](https://github.com/xfa273/nightfall-fw/blob/0e226bb0275378d1fed9fb1419634df50e91d78e/hardware/mini_r3_0/notes/POWER_ARCHITECTURE.md)
