# F413 manual-operation LED indications

`ENABLE_AUTO_VIDEO_CAPTURE=0` enables status indications in the common F413
firmware for every registered model/unit (including mini_r2 and mini_r3).
The runtime-selected profile controls the indications. With automatic
capture enabled, mini_r2_1 uses strobed LEDs and mini_r2_0 retains optical
START/STOP tokens. Both suppress wall/failure indications.

## mini r2.1 と Pixel 8 での撮影

1. 機体の電源を切ってからデバッガとUARTを外す。通電中に差し直さない。
   迷路上ではバッテリーのみで試せる。静止試験では車体のLED 3個が
   上から見える場所に置き、起動直後の **mode 0** を維持する。
2. PixelのHFR Recorder 0.5.9で **機体ストロボ** を押し、録画中の表示を確認する。
   Macからは[撮影ツール](../tools/vision/android_camera_probe/README.md)の
   `hfr_control.py strobe-start` が同じ操作。通常の手動録画とは露光が異なる。
3. **静止試験のみ**、PUSHを押さず、右前センサー（FR）だけに指を近づけて
   決定音を確認し、いったん離して2秒以内にもう一度決定する。左前（FL）は
   遮らない。すぐに手を引く。決定表示の後に600 ms消灯し、50、100、200、
   500 µsの順に各200回、合計約4秒点滅してmode 0に戻る。これは走行前に
   毎回必要な操作ではない。別モードを選んだ場合は決定せず、電源を切ってやり直す。
4. **手動録画を終了** で保存。Macからは `hfr_control.py manual-stop`、
   続いて `hfr_control.py collect`。1本は最大60秒。静止試験でLEDごとの
   輝度、飽和、3点同時検出率を比べる。走行撮影では録画中に通常の操作で
   走行させるだけで、静止試験も旧光信号の待機も不要。既存の発進猶予は残る。

### Timing and diagnostics

The three LEDs pulse together for a requested 200 µs every five TIM5 ticks
(5005 µs nominal). TIM7 turns them off below the priority of control and wall
sensing. ISR delays can lengthen the pulse. Camera settings are 1920×1080,
240 fps, 4100 µs, ISO 200 with fixed focus. The Pixel does not flash. Some
frames will be dark or have a partial triangle due to row timing. Use sensor
timestamps and check the actual exposure and ISO in the recording sidecar.

On battery, the first pulse is scheduled on the first TIM5 tick of automatic
trace sampling, or the next tick after the search SESSION_START timestamp.
Use that record as a millisecond-scale anchor when available. The first *visible*
pulse may be later. FRAM stores the original trace, without individual pulse times.
There is no precision clock lock between the camera and the controller.

On an already connected, stopped mini_r2_1 running this firmware, UART
`;` runs the same LED test without the hand-clear delay. `,` prints the
last timing buffer from RAM. These commands have different meanings on
other firmware. Capture through `[STROBE] END` before any reset, power loss,
new run or LED test. The first row is pulse zero, subsequent rows hold the
interval from the preceding pulse in microseconds (zero indicates an invalid
interval). Add cumulative intervals to the approximate HAL anchor
`first_ms * 1000 + sub_us`. The DWT timer measures intervals between GPIO
commands. The buffer retains the first 12000 pulses, then the LEDs continue.
The summary reports excess pulses, intervals outside 4500–5500 µs, falling
edges over 50 µs late, and truncation of a final high pulse.

## Other indications

| State with automatic capture OFF | Indication |
| --- | --- |
| OP run-start delay | Front LED toggles every 250 ms during the existing 2-second delay |
| Guarded running | Front/right/left wall detection on LED1/rear-right LED2/rear-left LED3, updated by the existing 20 ms guard sample |
| Wall check, mode9 case3 or case6 | Same wall indication at the monitor's 500 ms sample interval; PUSH exits |
| Missing/saturated wall sample | Wall status LEDs off; the existing run guard still rejects the sample |
| Shortest route derivation failure, empty/invalid/preflight-rejected path, or turn-profile preparation failure | Front LED flashes ten times, 70 ms on / 70 ms off |
| Search route/save failure or search/path run abort | Same ten flashes after control has stopped (and path fan/trace cleanup has finished) |
| OP search/shortest run ended | Rear LEDs alternate every 400 ms until reset; input remains locked |

Selection LEDs, enter confirmation, calibration busy indication and photo mode
retain their existing behavior. Case6 becomes a continuous wall check only with
automatic capture OFF; capture ON retains its single snapshot action. The
failure sequence is skipped if capture is ON, control is still active, or the
fan is still active, so it cannot add a blocking wait to powered control.

The retained run-end lock already existed in F413 before optical capture.
History did not show a removal of all these indications at the optical-capture
introduction: current run loops and wall diagnostics had no wall LED output,
and path failures were text-only. This change reconnects the requested manual
status feedback without reverting control, sensor thresholds or NVM behavior.

Host validation:

- `python3 tools/hil/run_f413_status_led_tests.py`: production wall guard and
  legacy/KERI planner failure hooks; invalid samples retain their abort result.
- `sh tools/hil/run_f413_suction_tests.sh`: actual GPIO patterns, all wall
  combinations, capture ON/OFF, powered-control/fan suppression, pre-run timing,
  optical token waveforms, stopped-only path failure notification and the
  production OP run-end lock/400 ms alternating LEDs.
- `sh tools/hil/run_f413_search_distance_tests.sh`: both F413 run profiles.
- F413 and F405 builds, `git diff --check`.

No live hardware, motor/fan operation, firmware flash or NVM write was performed.
Physical LED visibility and floor/maze behavior remain unverified.
