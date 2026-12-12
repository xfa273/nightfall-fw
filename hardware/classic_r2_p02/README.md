# classic_r2_p02（Nightfall 2）

classic r2 の試作案 p02 です。基板設計は KiCad 10 で [classic_r2_p02.kicad_pro](cad/kicad/classic_r2_p02/classic_r2_p02.kicad_pro) を開いて始めます。同名の回路図とPCBがこのプロジェクトの編集原本です。

第二案の[主基板回路図](cad/kicad/classic_r2_p02/classic_r2_p02.kicad_sch)は、mini R3 の STM32F413・MP6551・MPM3610 回路を基に、3S 180 mAh 45C、走行2個・吸引1個の Didel MK07-3.3、Nightfall-Air の壁センサ4組に合わせたものです。電源・壁センサのシンボルとフットプリントは、このリポジトリ内の p01 と mini R2 のライブラリを相対パスで参照します。

変更部品の型番・数量・国内購入先と評価条件は[差分部品表](bom/README.md)にまとめています。

## PCBの初期配置

[PCB](cad/kicad/classic_r2_p02/classic_r2_p02.kicad_pcb)を開くと、左に機械外形、右に回路図の103フットプリントがあります。部品は主電源、降圧、左右の駆動、吸引、MCU、周辺回路、4方向の壁センサごとに並んでいます。各部品を外形内へ移して配置・配線を開始してください。部品番号と部品由来の表面シルク図形は編集用の `User.5` に表示します。

| NASの原図 | PCBへの反映 |
| --- | --- |
| [Main-PCB.DXF](cad/kicad/classic_r2_p02/source/Main-PCB.DXF) | `Edge.Cuts` に幅47 × 全長62 mmの閉じた外周とφ8 mmの開口。φ1.8 mmの4円はH1～H4の非めっきドリル穴。 |
| [Main-PCB_Silk.DXF](cad/kicad/classic_r2_p02/source/Main-PCB_Silk.DXF) | `F.Silkscreen` に直線22本。外周・開口と一致する直線12本、円弧10本、円1個は外形線のみにした。外周に突き当たる4本は端点を0.15 mm内側に収めた。 |

原図の取得元は `DXP2800-C40D / personal_folder / Share / MicroMouse / Classic-Mouse / Nightfall-2 / CAD / DXF`。基板は表面から見て壁センサ側（機体前方）が画面上、未配置部品は右です。DXF原点はPCB上の (100, 100) mm。原図の点 (x, y) はPCB上の (100 + y, 100 + x) mmに対応し、φ8 mm開口の中心は (100, 83.5) mmです。外形・穴・シルクはロック済みです。CADソフトの自動注記はPCBに含めていません。

2層基板の初期配線幅は通常信号0.20 mm、`VBAT_RAW` / `VBAT_SW` は1.0 mm、モータ出力・吸引戻り・`GND2` は0.80 mmです。K1は第一案のPCBと同じφ1.00 mmランド・φ0.65 mmドリルとし、レジスト開口の片側拡大量を0.05 mmにしています。

KiCad 10.0.3で回路図ERCは0件。未配線は228接続です。DRCのシルク端面警告は0件です。部品シルクを編集層へ移したことに伴うライブラリとの差が29件あります。回路図との照合では、手はんだ用U5の中央ランド49とU7のNCランド19・20の省略が3件として表示されます。その他のランドは回路図のネットと照合済みです。
