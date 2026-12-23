# モードの選び方(一覧)

ブランチ `feature/circuit-run` のコード(2026-12-20)をもとに書いた．
メニューの表は `Core/Src/app/mode_ui.c`，各モードの中で選ぶものは `Core/Src/app/*.c`(多くは `search_run.c`)，値の表は `Core/Inc/params.h`．
コードを変えたらここも直す．

## 操作

- 起動すると電池の残りを LED の棒グラフで出した後，モードを選ぶ画面になる．
- **右のタイヤを回して選び，ボタンで決める**．端では輪のようにつながる(1 番から逆に回すと最後の番号)．
- 番号を送るたびに音が鳴る(1 番がド，2 番がレ，…)．
- モードの番号 n は，シフトレジスタの **LED n と n+1** が点く．
- 値(速さなど)を選ぶ画面は **1 番(一番遅い値)から始まり**，n 番なら **LED1〜n** が点く棒グラフ．
  何も回さずに決めると 1 番(FAST・CIRCUIT の ACCEL など，始めの番号が決まっているものは例外)．
- 1 つの画面で選べるのは 15 個まで(シフトレジスタの LED で出せる数)．
- 確実に光るのは LED1〜7(U6 のはんだ不良．2026-11-22 の時点)．8 番以降は見えないことがあるので，1 番から逆に回して選ぶか，音を聞く．
- UART をつないでいれば，番号・名前・選んだ値が出る．
- 一度モードを決めたら，選び直すにはリセット(電源を入れ直す)．
- 走るモードは，選び終わった後に **手かざし**(左前のセンサー)で走り出す．

## 全体の木

```
MENU
├─ 1 RUN
│   ├─ 1 SEARCH ──── MAP → SCOPE → ALGO → SPEED → ACCEL → SLALOM → TURN → 手かざし
│   ├─ 2 FAST ────── SUCTION → SPEED → ACCEL → SMALL TURN → TURN →(LARGE・DIAG なら LARGE90 → LARGE180)
│   │                → ピピピ → WALL → EDGE → SLALOM FRONT → TURN BACK ALIGN → LAT FB →(LAT FB ON なら LAT IN TURN)→ 手かざし
│   ├─ 3 TEST ────── TEST で 1〜8 を選ぶ
│   │   ├─ 1 FAST_SWEEP ── SPEED FROM → SPEED TO → SMALL FROM → SMALL TO → TYPE → 手かざし
│   │   ├─ 2 SEARCH_SPIN ─ SPEED → SLALOM → (クリックで PIVOT / SMALL) → 手かざし
│   │   ├─ 3 FAST_BANDS ── BAND FROM → BAND TO → 手かざし
│   │   ├─ 4 LONG_LOG ──── PART → STEP → 手かざし
│   │   ├─ 5 SLIP ──────── SLIP(1〜15) → FROM x10 → FROM x1 →(14 CAMERA なら CAMERA → SUCTION →(4 DIAG なら DIAG → MODEL))
│   │   ├─ 6 LAT_RULER ─── なし → 手かざし
│   │   ├─ 7 DIAG ──────── DIAG → SIDE → SPEED → 手かざし
│   │   └─ 8 PLAN ──────── なし(経路の計算時間を測る．モーターは動かさない)
│   ├─ 4 AUTO(自立賞) ─ なし → 手かざし1回で最後まで
│   ├─ 5 FAST_TEST ──── SPEED → SMALL TURN → (1本ごとに ボタン → 手かざし)
│   └─ 6 CIRCUIT ────── SUCTION → SPEED → ACCEL → DECEL → LARGE90 → ピピピ → WALL → 手かざし
├─ 2 TEST
│   ├─  1 SENSOR ───────── なし
│   ├─  2 SENSOR_LOG ───── なし
│   ├─  3 VEL_PID ──────── なし
│   ├─  4 STRAIGHT ─────── SPEED → ACCEL
│   ├─  5 PIVOT ────────── OMEGA
│   ├─  6 SLALOM ───────── SPEED(s90) → (クリックで旋回を切り替え) → 手かざし
│   ├─  7 LED_TEST ─────── なし
│   ├─  8 PARTY ────────── なし
│   ├─  9 LONG_LOG ─────── PART → STEP
│   ├─ 10 SLALOM_SWEEP ─── FROM(s90) → TO(s90) → SUCTION
│   ├─ 11 STRAIGHT_SWEEP ─ SPEED FROM → SPEED TO → ACCEL FROM → ACCEL TO
│   ├─ 12 SENSOR_SPIN ──── なし
│   ├─ 13 CAMERA_LED ───── なし
│   ├─ 14 GYRO_SCALE ───── なし
│   └─ 15 FRONT_WALL ───── FW(1 STATIC 2 RUN)
├─ 3 SD
│   ├─ 1 SD_DUMP
│   ├─ 2 SD_DUMP_ALL
│   └─ 3 STREAM_TEST ───── (クリックで間隔 1 / 5ms) → 手かざし
│
│  ── 4〜11 はショートカット(選ぶとすぐ決まる．値は params.h の SHORTCUT_* で決まっていて選ばない) ──
├─  4 STRAIGHT_SWEEP(v)
├─  5 STRAIGHT_SWEEP(acc)
├─  6 SLALOM_SWEEP(low)
├─  7 SLALOM_SWEEP(high)
├─  8 FAST_SWEEP(値は選ぶ)
├─  9 LONG_LOG
├─ 10 SENSOR_SPIN
├─ 11 STRAIGHT_SWEEP(long)
└─ 12 FAN
    ├─ 1 FAN ──────── PROFILE(1 HOLD 2 KICK)
    ├─ 2 PARTY_FAN ── なし
    ├─ 3 FAN_FF_RUN ─ SPEED FROM → SPEED TO → ACCEL → PAIRS → 手かざし
    └─ 4 FAN_ACCEL ── DECEL FROM
```

## 一番上の階層

| 番号 | 中身 | 決まっている値(選ばない) |
|---|---|---|
| 1 | **RUN**(中で選ぶ) | ― |
| 2 | **TEST**(中で選ぶ) | ― |
| 3 | **SD**(中で選ぶ) | ― |
| 4 | STRAIGHT_SWEEP(v) | SPEED 1400〜1500，ACCEL 2000〜2000 |
| 5 | STRAIGHT_SWEEP(acc) | SPEED 1000〜1000，ACCEL 3000〜10000 |
| 6 | SLALOM_SWEEP(low) | FROM 300，TO 700 |
| 7 | SLALOM_SWEEP(high) | FROM 750，TO 750 |
| 8 | FAST_SWEEP | なし(値を選ぶ．RUN → TEST → 1 と同じ) |
| 9 | LONG_LOG | PART 2，STEP 1 |
| 10 | SENSOR_SPIN | 選ぶものはない |
| 11 | STRAIGHT_SWEEP(long) | SPEED 2000〜3000，ACCEL 5000〜5000(長い通路) |
| 12 | **FAN**(中で選ぶ．吸引ファン) | ― |

4〜11 はショートカット(`params.h` の `SHORTCUT_*`)．決まっている値が選べる値の表にないときは，その所だけふつうに選ぶ．
SLALOM_SWEEP のショートカットでも，最後の SUCTION は選ぶ．

## RUN(走る)

| 番号 | モード | 選ぶもの(この順．最後に手かざし) | ログ |
|---|---|---|---|
| 1 | SEARCH | MAP(1 NEW，2 CONTINUE) → SCOPE(1 往復，2 片道，3 全面) → ALGO(1 Dijkstra，2 足立法) → SPEED → ACCEL → SLALOM → TURN(1 スラローム，2 超信地旋回)．壁の補正は選ばず全部入る | `search/search_NNNN` |
| 2 | FAST | SUCTION(1 OFF，2 ON) → SPEED → ACCEL(最初は SPEED に合う値) → SMALL TURN → TURN(1 SMALL，2 LARGE，3 PIVOT，4 DIAG) → (LARGE・DIAG なら LARGE90 → LARGE180) → ピピピ → WALL → EDGE → SLALOM FRONT → TURN BACK ALIGN(どれも 1 OFF，2 ON) → LAT FB(1 ON，2 OFF) → (LAT FB が ON なら LAT IN TURN(1 OFF，2 ON)) | `search/fast_NNNN` |
| 3 | TEST | TEST(1〜8．下の表) → それぞれの選ぶもの | 下の表 |
| 4 | **AUTO**(自立賞) | なし(設定は `params.h` の `AUTONOMOUS_*`) | `search/search_NNNN`，`fast_NNNN`，`back_NNNN` |
| 5 | FAST_TEST(今回の試験の枠) | SPEED → SMALL TURN．ほかは `params.h` の `FAST_TEST_*` | `search/fast_NNNN` |
| 6 | CIRCUIT(支部サーキット) | SUCTION → SPEED → ACCEL → DECEL → LARGE90 → ピピピ → WALL(1 OFF，2 ON)．周回数は選ばず 2 周(`CIRCUIT_LAPS`)．SPEED・ACCEL・DECEL はサーキット用の表(下) | `search/circuit_NNNN` |

- **SEARCH**: スタート区画に北向きに置く．終わったら同じ設定で次の手かざしを待つ．
  - MAP: 1 は空の地図から．2 は flash に残した地図(前の探索)から始める(なければ空の地図)．
  - SCOPE: 1 はゴールへ行ってスタートに戻る．2 はゴールの真ん中で止まって終わる．どちらもゴールまで行けば地図を flash に残す．
    3(全面探索)は，ゴールでは止まらずに最短経路になりうる区画を回り，最短経路が決まったらスタートへ戻る．
  - 壁が全部分かっている区間はまとめて走る．
- **FAST**: 探索で残した地図で，スタートからゴールまで走る(同じ設定で次の手かざしを待つ)．
  - SUCTION を ON にすると，速さ・加速度・旋回の速さを吸引ありの表から選び，走り出す前にファンを回す(KICK 3.2V → 2.4V)．
  - 減速度は ACCEL と上限(吸引なし `FAST_DECEL_MAX_MM_S2`，吸引あり 8000)の小さい方．
  - 壁の補正を 1 つでも ON にすると制御全部乗せの走りになり，選んだものだけを使う．
- **FAST_TEST**: ゴールの真ん中で止まる(帰り道は走らない)．1 本ごとに手でスタートに置き，ボタン → (LED が全部点いている間に真上から撮る) → 手かざし．
  `FAST_TEST_REPEAT` 回 × (`FAST_TEST_LAT_IN_TURN_BOTH` なら LAT IN TURN の OFF・ON の 2 本)．吸引は `FAST_TEST_SUCTION`．
- **CIRCUIT**: スタート区画 (0,0) に北向きに置き，迷路の外周を時計回りに「直進 → 大回り 90°」で周る．地図・経路計算・flash は使わない．2 周してスタートの区画の角を抜けたら，西の辺を北へ進んで (0,8) の中心で止まる(`CIRCUIT_STOP_CELL_Y`)．
- **AUTO(自立賞)**: スタート区画に北向きに置いて手かざし1回で，機体に触らずに「探索 → 最短走行とスタートへの帰り道 を `AUTONOMOUS_FAST_COUNT` 回」走る．
  今の設定は，探索 600/500(往復，Dijkstra，加速度 2000)，最短 1200・加速度 2000・減速度 2000・小回り 600・SMALL を 4 本．
  最後の最短走行の後は，帰り道の代わりにゴールから全面探索をしてスタートへ戻り，地図を flash に残す(`AUTONOMOUS_FINAL_FULL_SEARCH`)．

ゴールは `params.h` の `MAZE_GOALS`((7,7)，(8,7)，(7,8)，(8,8) の4区画)．
`SEARCH_USE_TEST_GOAL` を 1 にすると `SEARCH_TEST_GOALS` を使う(SEARCH・FAST・FAST_TEST など)．

### RUN → TEST(ログ取りの走行)

| 番号 | モード | 選ぶもの | ログ |
|---|---|---|---|
| 1 | FAST_SWEEP | SPEED FROM → SPEED TO → SMALL FROM → SMALL TO → TYPE(1 SMALL，2 LARGE，3 両方) | `search/fast_NNNN`，`search/back_NNNN` |
| 2 | SEARCH_SPIN | SPEED → SLALOM → 曲がり方(クリックで PIVOT / SMALL) | `search/spin_NNNN` |
| 3 | FAST_BANDS | BAND FROM → BAND TO(速度帯は下の表) | `search/fast_NNNN`，`search/back_NNNN` |
| 4 | LONG_LOG | PART → STEP | `search/*` |
| 5 | SLIP | SLIP(下) → FROM x10 → FROM x1(何本目から走るか．回さずに 2 回押すと最初から) | `slip/*`(吸引ありは `slip_fan/*`) |
| 6 | LAT_RULER | なし(横の物差し．スタート区画で 1 回の手かざしで最後まで) | `lat_ruler/*` |
| 7 | DIAG | DIAG(1 45，2 135，3 V90，4 V90P) → SIDE(1 RIGHT，2 LEFT) → SPEED | `search/diag_NNNN` |
| 8 | PLAN | なし(経路の計算時間を UART に出す．モーターは動かさない) | ― |

- **FAST_SWEEP**: 全部の組み合わせを1回の手かざしで続けて走る．1本ごとにゴールからスタートへ自分で戻る．加速度・減速度は SPEED から決まる．
- **SEARCH_SPIN**: Dijkstra の往復の探索で，初めて入った区画ごとに真ん中で止まって左に1周・右に1周回る(壁センサーのモデル用)．
- **LONG_LOG**: 探索を速さを変えて，次に最短走行を小回り・大回りで続けて走る．PART 1〜4 は探索(直進 300 / 400 / 500 / 600)，
  5 は最短走行の小回り，6 は大回り．STEP は PART の中の番号(電池を替えた後に続きから始めるため)．
- **SLIP** の SLIP の番号:

  | 番号 | 中身 | 番号 | 中身 |
  |---|---|---|---|
  | 1 | TURN | 9 | LARGE90 |
  | 2 | STRAIGHT | 10 | LARGE90 REF |
  | 3 | PIVOT | 11 | LARGE CHECK |
  | 4 | LR | 12 | LARGE180 |
  | 5 | LR REST | 13 | LARGE180 REF |
  | 6 | REF NG | 14 | **CAMERA** → CAMERA(1 TURN，2 LARGE90，3 LARGE180，4 DIAG) → SUCTION(1 OFF，2 ON) → (4 DIAG なら DIAG(1 45，2 135，3 V90，4 V90P) → MODEL(1 OFF，2 ON)) |
  | 7 | CHECK REST | 15 | RULER |
  | 8 | STAIR REF | | |

## TEST(試験)

| 番号 | モード | 選ぶもの | ログ |
|---|---|---|---|
| 1 | SENSOR | なし(センサー・ジャイロ・エンコーダの値を出し続ける) | ― |
| 2 | SENSOR_LOG | なし(ボタンで数秒ぶんの壁センサーの値を記録．止まった状態) | `sensor/*` |
| 3 | VEL_PID | なし(ボタンで速度のステップ応答を1回) | `vel_pid/*` |
| 4 | STRAIGHT | SPEED → ACCEL | `straight/*` |
| 5 | PIVOT | OMEGA(180 / 360 / 540) | `pivot/*` |
| 6 | SLALOM | SPEED(s90) → 旋回(クリックで切り替え: s90r / s90l / l90r / l90l / l180r / l180l) | `slalom/<旋回>_NNNN` |
| 7 | LED_TEST | なし | ― |
| 8 | PARTY | なし(宴会芸．床を回されても同じ向き・前後の位置を保つ) | `party/hold_NNNN` |
| 9 | LONG_LOG | PART → STEP | `search/*` |
| 10 | SLALOM_SWEEP | FROM(s90) → TO(s90) → SUCTION(1 OFF，2 ON) | `slalom/*` |
| 11 | STRAIGHT_SWEEP | SPEED FROM → SPEED TO → ACCEL FROM → ACCEL TO | `straight/*` |
| 12 | SENSOR_SPIN | なし(真ん中に手で置いて手かざし．左に1周・右に1周) | `sensor/spin_NNNN` |
| 13 | CAMERA_LED | なし(カメラの校正用に直結の LED_1〜6 だけを点けたままにする．戻るにはリセット) | ― |
| 14 | GYRO_SCALE | なし(前の壁を見ながら左右に何回も回り，ジャイロの倍率を出す) | `gyro_scale/*` |
| 15 | FRONT_WALL | FW(1 STATIC = FW1 止めて測る，2 RUN = FW2 走って測る) | `front_wall/*` |

- **SLALOM_SWEEP**: L字の通路に北向きに置く．各速さで右と左を2往復(4本)．
- **STRAIGHT_SWEEP**: 直線の通路の端に置く．加速度ごとに速さを上げ，各組み合わせで行きと帰り(2本)．2000mm/s 以上は長い通路(14 区画)を走る．

## SD

| 番号 | モード | 中身 |
|---|---|---|
| 1 | SD_DUMP | まだ送っていないログを，ボタンで UART へ送る(PC は `tools/get_log.py`)．送ったものは SD の `sent/` へ移す |
| 2 | SD_DUMP_ALL | 送ったものも含めて全部を UART へ送る |
| 3 | STREAM_TEST | 走りながら SD へ流すログの試験(モーターは動かさない．クリックで間隔 1 / 5ms) |

SD のログは，PC に SD カードを挿して `tools/sd_import.py` で取り込むこともできる．

## FAN(吸引ファン．一番上の階層の 12)

| 番号 | モード | 選ぶもの | ログ |
|---|---|---|---|
| 1 | FAN | PROFILE(1 HOLD = 2.4V 一定，2 KICK = 3.2V を 1 秒 → 2.4V)．モーターは動かさない．ボタンで回す・止める | `fan/fan_hold_NNNN`，`fan/fan_kick_NNNN` |
| 2 | PARTY_FAN | なし(宴会芸を吸引ありで．ファンは `PARTY_FAN_DUTY_PCT`) | `party/*` |
| 3 | FAN_FF_RUN | SPEED FROM → SPEED TO → ACCEL → PAIRS(1，2)．直進を吸引なし・ありで交互に走り，並進の FB の電圧を測る | `fan/ffrun_NNNN` |
| 4 | FAN_ACCEL | DECEL FROM(5000〜10000)．吸引ありで加速 10 m/s² 固定・減速度を上げて，どこからすべるかを見る | `fan/*` |

## 選べる値の表(params.h)

| 選ぶもの | 値(1 番から．遅い順) | params.h |
|---|---|---|
| SEARCH・SEARCH_SPIN の SPEED | 300，400，500，600，800，1000，1200，1500 | `SPEED_SELECT_SEARCH_V_MM_S` |
| SEARCH・SEARCH_SPIN の SLALOM | 300，400，500(600・700 は 2026-12-20 に消した) | `SPEED_SELECT_SEARCH_TURN_V_MM_S` |
| SEARCH・FAST(吸引なし)・STRAIGHT 系・FAN_FF_RUN の ACCEL | 2000，3000，4000，5000，6000，8000，10000 | `SPEED_SELECT_ACCEL_MM_S2` |
| FAST・FAST_SWEEP・FAST_TEST・DIAG の SPEED | 500，600，800，1000，1200，1400，1500，2000，2500，3000 | `SPEED_SELECT_FAST_V_MM_S` |
| FAST・FAST_SWEEP・FAST_TEST の SMALL TURN | 500，600，700，750 | `SPEED_SELECT_FAST_SMALL_V_MM_S` |
| FAST・CIRCUIT の LARGE90 | 600，700，800，900，1000，1100，1200 | `SPEED_SELECT_FAST_LARGE90_V_MM_S` |
| FAST の LARGE180 | 500，600，700，800，900 | `SPEED_SELECT_FAST_LARGE180_V_MM_S` |
| STRAIGHT 系・FAN_FF_RUN の SPEED | 300，400，500，600，800，1000，1200，1400，1500，2000，2500，3000 | `SPEED_SELECT_STRAIGHT_V_MM_S` |
| SLALOM 系の速さ(s90) | 300，400，500，600，700，750 | `SPEED_SELECT_SLALOM_TEST_V_MM_S` |
| PIVOT の OMEGA | 180，360，540 | `SPEED_SELECT_PIVOT_OMEGA_DPS` |
| FAST_BANDS の BAND | 1〜6(下の表) | `FAST_BANDS` |

### 吸引あり(SUCTION ON)のときの表

| 選ぶもの | 値 | params.h |
|---|---|---|
| SPEED | 500，600，800，1000，1200，1500，2000，2500，3000 | `SPEED_SELECT_FAST_SUCTION_V_MM_S` |
| ACCEL | 5000，6000，8000，10000，12000 | `SPEED_SELECT_SUCTION_ACCEL_MM_S2` |
| SMALL TURN | 500，600，700，800，850，900，950 | `SPEED_SELECT_FAST_SUCTION_SMALL_V_MM_S` |
| LARGE90 | 800，1000，1100，1200，1300，1400，1450 | `SPEED_SELECT_FAST_SUCTION_LARGE90_V_MM_S` |
| LARGE180 | 600，700，800，900，1000，1100 | `SPEED_SELECT_FAST_SUCTION_LARGE180_V_MM_S` |

### CIRCUIT の表(2026-12-20．3000 より上は実機で未確認)

| 選ぶもの | 吸引なし | 吸引あり | params.h |
|---|---|---|---|
| SPEED | 500〜3000(FAST と同じ)，3500，4000 | 500〜3000(FAST の吸引ありと同じ)，3500，4000 | `CIRCUIT_V_MM_S`，`CIRCUIT_SUCTION_V_MM_S` |
| ACCEL | 2000，3000，4000，5000，6000，8000，10000 | 8000，10000，12000，14000，15000 | `SPEED_SELECT_ACCEL_MM_S2`，`CIRCUIT_SUCTION_ACCEL_MM_S2` |
| DECEL | 3000，4000，5000 | 5000，6000，7000，8000，9000 | `CIRCUIT_DECEL_MM_S2`，`CIRCUIT_SUCTION_DECEL_MM_S2` |

ACCEL・DECEL は，SPEED に合う FAST の値(下の表．3000 より上は 3000 の値)以下で一番近いものから始まる．
走る前に，最高速度の手前で加速しているときの FF の電圧の見積もりを UART に出す(電池 − 1V を超えると警告)．

### SPEED から決まる加速度・減速度(FAST の ACCEL の最初の値．FAST_SWEEP・FAST_TEST・DIAG はこの値で走る)

| SPEED [mm/s] | 500 | 600 | 800 | 1000 | 1200 | 1400 | 1500 | 2000 | 2500 | 3000 |
|---|---|---|---|---|---|---|---|---|---|---|
| 加速度 [mm/s²] | 3000 | 3000 | 3000 | 4000 | 5000 | 6000 | 8000 | 5000 | 5000 | 5000 |
| 減速度 [mm/s²] | 3000 | 3000 | 3000 | 4000 | 5000 | 5000 | 5000 | 5000 | 5000 | 5000 |

吸引あり:

| SPEED [mm/s] | 500 | 600 | 800 | 1000 | 1200 | 1500 | 2000 | 2500 | 3000 |
|---|---|---|---|---|---|---|---|---|---|
| 加速度 [mm/s²] | 5000 | 5000 | 6000 | 8000 | 10000 | 12000 | 12000 | 12000 | 12000 |
| 減速度 [mm/s²] | 5000 | 5000 | 6000 | 8000 | 8000 | 8000 | 8000 | 8000 | 8000 |

`FAST_ACCEL_FOR_SPEED_MM_S2`，`FAST_DECEL_FOR_SPEED_MM_S2`，`FAST_SUCTION_ACCEL_FOR_SPEED_MM_S2`，`FAST_SUCTION_DECEL_FOR_SPEED_MM_S2`．

### FAST_BANDS の速度帯

| 帯 | 直進 [mm/s] | 加速度 | 減速度 | 小回り [mm/s] | 走り方 |
|---|---|---|---|---|---|
| 1 | 800 | 3000 | 3000 | 400 | SMALL |
| 2 | 1000 | 4000 | 4000 | 500 | SMALL |
| 3 | 1200 | 5000 | 5000 | 600 | SMALL |
| 4 | 1200 | 5000 | 5000 | 600 | LARGE |
| 5 | 1400 | 6000 | 5000 | 600 | LARGE |
| 6 | 1500 | 8000 | 5000 | 600 | LARGE |

## 止まったとき

- **シフトレジスタの LED が本数ぶん点滅**: 連続のモード(FAST_SWEEP，FAST_BANDS，FAST_TEST，STRAIGHT_SWEEP，SLALOM_SWEEP，LONG_LOG，AUTO)が止めた印．
  電池(走る前の静止時で `LONG_LOG_MIN_VBAT_V` = 7.0V 未満．AUTO は電池では止めない)，経路がない，走りの打ち切りなど．点滅した本数が，何本目で止まったか．
- **SLIP で止まったとき**: 止まった本の番号を 2 音(十の位・一の位．0 = ド，1 = レ，…)で 3 秒ごとに鳴らし，直結の LED を点滅させてボタンを待つ．
- **マイコン直結の LED が全部，0.1 秒周期で点滅してボタンを待つ**(FAST・DIAG): 地図や経路がない，選んだ走り方の経路が作れない．
  ボタンを押しても先へは進まない(リセットして選び直す)．
- **マイコン直結の LED が点滅**: FailSafe．LED_5 だけ: 電池の低電圧(7.0V)，LED_1・2: 車輪の速度の誤差，LED_1〜3: 角速度，全部: それ以外．
- **左後ろの LED が点いたまま**: SD へのログの保存に失敗した(走りは続ける)．
