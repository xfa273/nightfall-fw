# classic_r2_p02（Nightfall 2）

classic r2 の試作案 p02 です。基板設計は KiCad 10 で [classic_r2_p02.kicad_pro](cad/kicad/classic_r2_p02/classic_r2_p02.kicad_pro) を開いて始めます。同名の回路図とPCBがこのプロジェクトの編集原本です。

第二案の[主基板回路図](cad/kicad/classic_r2_p02/classic_r2_p02.kicad_sch)は、mini R3 の STM32F413・MP6551・MPM3610 回路を基に、3S 180 mAh 45C、走行2個・吸引1個の Didel MK07-3.3、Nightfall-Air の壁センサ4組に合わせたものです。電源・壁センサのシンボルとフットプリントは、このリポジトリ内の p01 と mini R2 のライブラリを相対パスで参照します。

変更部品の型番・数量・国内購入先と評価条件は[差分部品表](bom/README.md)にまとめています。PCBは外形・配置・配線着手前です。メカCADのDXFは [source/](cad/kicad/classic_r2_p02/source/) に置き、基板外形を `Edge.Cuts` に取り込みます。
