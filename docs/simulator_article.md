# yuho のシミュレータ解説

マイクロマウス yuho の開発で使っている3つのシミュレータ(maze_sim，plant_sim，turn_sim)を解説します．
それぞれの目的，ファームウェアとの関係，中の計算(モデル)，時間の進め方，使い方と，実機とどれだけ合っているかを書きます．
ファームウェアそのものの解説は [software_article.md](software_article.md) にあります．

- 対象の版:
  - maze_sim，turn_sim: yuho のリポジトリのブランチ `master`，コミット `34f1d1c`．
  - plant_sim: git の worktree `M:/User/Desktop/school/club/sim` のブランチ `feature/plant-model-fit`(コミット `b14da88` + コミット前の変更．2026-10-12 時点)．
    設計の記録は同じ worktree の `docs/plant_sim_design.md`(第1部が最新の設定，第2部が記録 1〜22)．
- 「(計算)」は式から求めた値，「(未確認)」は確かめていないことです．
- この記事の例の出力は，2026-10-12 に PC で動かしたものです(maze_sim と plant_sim は，記事を書くために一時的な場所でコンパイルした)．

---

## 目次

1. 3つのシミュレータ
2. maze_sim(迷路の判断)
3. plant_sim(機体の再現)
4. turn_sim(スラロームと滑り)
5. プラントモデルの作り方(ログから式へ)
6. 使い分けとつながり
7. 付録

---

## 1. 3つのシミュレータ

| | maze_sim | plant_sim | turn_sim |
|---|---|---|---|
| 目的 | 迷路の判断(探索・最短経路の選び方)を確かめる | 実機と同じ状態(位置・速さ・向き・センサーの値)を PC で再現する | スラロームの形と滑りを調べ，前後のオフセットを決める |
| 再現する深さ | 区画の単位(論理)．軌道・センサーは持たない | 論理 + 軌道 + 壁センサー | 旋回1回の軌道 |
| ファームウェアのコード | logic 層の迷路の部分(`logic/maze/*.c`，`command.c`，`slalom.c`，`velocity_profile.c`)をそのままコンパイル | app 層と logic 層を全部そのままコンパイルし，interface 層だけ差し替える | 計算を MATLAB に書き写したもの(`params.h` を読む) |
| 時間 | 区画ごとに1歩．時間は見積もり(式) | 仮想の時計で 1ms ずつ(割り込みと同じ周期) | 1ms ずつ(機体の台形と同じ刻み) |
| 言葉 | C(計算) + Python(pygame の GUI) | C(計算) + MATLAB(GUI と解析) | MATLAB(Python 版もある) |
| 場所 | `yuho/tools/maze_sim/` | `sim/tools/plant_sim/`(worktree) | `yuho/tools/matlab/turn_sim.m`，`+yc/` |
| 主な使い方 | CLI(1つの迷路 / まとめて)，GUI | CLI(`run --ops`)，MATLAB の GUI，maze_sim から呼ぶ | MATLAB の GUI |

```
                       ┌───────────── ファームウェア(yuho/Core)──────────────┐
                       │  app/  ─ 探索・最短走行・制御(App_ControlTick)…      │
                       │  logic/ ─ 迷路(SearchPlanner，Dijkstra，RunPath…)  │
                       │           制御(VelocityProfile，Slalom…)            │
                       │  interface/ ─ HAL(エンコーダ，モーター，SD …)        │
                       │  params.h                                            │
                       └──────┬─────────────────┬─────────────────┬──────────┘
          logic/maze などを    │   app + logic を  │      params.h を │
          そのまま             │   そのまま        │      読む        │
                              ▼                  ▼                  ▼
                       ┌────────────┐     ┌────────────┐     ┌────────────┐
                       │  maze_sim  │────►│ plant_sim  │     │  turn_sim  │
                       │ 判断だけ    │呼ぶ │ 物理まで    │     │ 旋回1回     │
                       └────────────┘     └────────────┘     └────────────┘
                              │                  │                  ▲
                              │ 迷路のファイル     │ 機体と同じログ    │ 実機の SLALOM の
                              ▼                  ▼                  │ 試験のログ
                       my_mazes/*.txt      search_NNNN.bin ─► log_viewer，yc.load_log
```

3つに共通する考え方は「**機体と同じ計算を PC でもする**」です(`development_log.md` 3.6 (7))．
式で近似した別の計算にすると「シミュレーションでは合っていたのに実機と違う」が起きます．同じコード(か同じ手順)で計算すれば，違いは物理(滑りなど)だけになります．

ただし，**目的で深さを使い分けます**．

- maze_sim は経路の選び方を評価するための道具なので，軌道(スラロームの形)は作り込みません(ユーザーの方針)．表示の経路は速さによらない固定の形です．
- 物理の値(車輪の速さ・ジャイロ・壁センサー)は plant_sim だけが作ります．maze_sim から機体と同じ形式のログが欲しいときは，maze_sim が plant_sim を呼びます(2.10)．
- turn_sim は旋回1回だけを細かく調べます．

---

## 2. maze_sim(迷路の判断)

### 2.1 目的

yuho の迷路の logic 層を PC で動かして，探索と最短経路の選び方を確かめる道具です．
**ファームウェアと同じソースと `params.h` をそのままコンパイルする**ので，シミュレータで見ている判断は，実機の判断そのものです．

- 機体が使えない間に，迷路の判断を進められます(実際，迷路の logic 層は機体に載せる前に PC で確かめた)．
- 大会の迷路(公式の迷路図から取り込んだ 2020〜2025 年の 92 枚と，mazefiles の 522 個)で，まとめて試せます．
- コストの値など，判断のパラメータを大会の迷路で比べられます(乱数の迷路と大会の迷路で結論が逆になることがあった)．

### 2.2 ファイルとビルド

| ファイル | 行数 | 役割 |
|---|---|---|
| `maze_sim.c` | 603 | CLI |
| `sim_core.c` / `.h` | 215 / 44 | CLI と GUI で共有する部分(迷路の読み込みと生成，壁の観測，指令の実行，最短走行の速度帯) |
| `search_time.c` / `.h` | 267 / 90 | 探索の時間の見積もり |
| `plant_bridge.c` / `.h` | 253 / 36 | `--plant-log`: plant_sim を呼んで機体と同じ形式のログを残す |
| `sim_api.c` | 417 | GUI 用の DLL の窓口(中で `SearchPlanner` を動かす) |
| `sim_lib.py` | 336 | DLL を ctypes で読み込む．ソースが変わっていたら自動で作り直す |
| `gui.py` | 943 | pygame での描画と操作 |
| `run_motion.py` | 170 | 最短走行の指令を表示用の固定の形にして，再生の位置と速さを求める |
| `maze_catalog.py` | 460 | 迷路の分類(大会・年・予選/決勝)，お気に入り，最近開いた迷路 |
| `maze_from_image.py` / `maze_batch.py` / `maze_verify.py` | 576 / 125 / 188 | 公式の迷路図(画像)から迷路のファイルを作る / まとめて変換 / 照らし合わせ |
| `build.sh` / `fetch_mazes.sh` / `sweep.sh` | | ビルド / 大会の迷路を取ってくる / コストの比較 |
| `my_mazes/` | 92 枚 | 自分で追加した迷路(git に入れる) |
| `README.md` | 551 | 使い方の詳しい説明 |

**ビルド**(`build.sh`):

```sh
LOGIC="$ROOT/Core/Src/logic/command.c $ROOT/Core/Src/logic/maze/*.c $ROOT/Core/Src/logic/control/slalom.c $ROOT/Core/Src/logic/control/velocity_profile.c"
CFLAGS="-std=c11 -Wall -Wextra -O2 -I$ROOT/Core/Inc"
gcc $CFLAGS -o build/maze_sim maze_sim.c sim_core.c search_time.c plant_bridge.c $LOGIC -lm                # CLI
gcc $CFLAGS $LIBFLAGS -o "$LIB" sim_api.c sim_core.c search_time.c plant_bridge.c $LOGIC -lm             # GUI 用の DLL
```

- ファームウェアの `Core/Inc` をそのまま include の場所にするので，`params.h` の値(迷路の大きさ・コスト・速さの表・スラロームの形)もファームウェアと同じです．
- logic 層は HAL を使わないので，PC の gcc でそのままコンパイルできます．これが「計算とハードを分ける」(ソフトウェアの記事の 1.3)の一番の利点です．
- GUI の DLL は，`sim_lib.py` がソースとヘッダの中身のハッシュを `build/.lib_hash` に覚えておき，logic 層や `params.h` が変わっていたら起動のときに自動で作り直します．

### 2.3 本当の迷路と，機体の見え方

シミュレータは「本当の迷路」を `WallMap`(ファームウェアと同じ型)で持ち，全部の壁を「分かっている」状態にしておきます(`WALL_VIEW_KNOWN` で読む)．

```c
// 迷路ファイル(micromouseonline/mazefiles の classic 形式)を読む
bool SimCore_LoadMazeFile(const char *path, WallMap *truth, MazePos *goals, uint8_t *goal_count);
// 穴掘り法で迷路を作り、ところどころ壁を抜いてループも作る(seedが同じなら同じ迷路)
void SimCore_MakeRandomMaze(uint32_t seed, WallMap *truth);
// pに向きheadingでいるときに見える前・右・左の壁
WallObservation SimCore_Sense(const WallMap *truth, MazePos p, Direction heading);
// 指令を本当の迷路で実行する(pos/headingを進める)。壁にぶつかったらfalse
bool SimCore_Execute(const WallMap *truth, MazePos *pos, Direction *heading, Action a);
```

- **迷路のファイル**: 北(上)から 33 行の classic 形式．角は `o` か `+`，横の壁は `---`，縦の壁は `|`．区画の真ん中の `G` はゴール(なければ `params.h` の `MAZE_GOALS`)．16 × 16 だけ読みます(32 × 32 は読まない)．
- **乱数の迷路**: 深さ優先の穴掘り法で全区画をつなぎ，内壁のおよそ 8% を抜いてループを作ります．スタート区画の東は壁，ゴールの4区画の間は壁なし(規定どおり)．乱数は環境によらず同じ迷路になるよう自前(xorshift32)です．
- **壁の観測**: 本当の迷路の前・右・左の壁を，そのまま `WallObservation` にして渡します．センサーの読み違いはありません(読み違いを含めたいときは plant_sim)．
- **指令の実行**: `Action` のとおりに向きを変えて区画を進めます．壁にぶつかったら false(logic 層の誤り)．

### 2.4 探索を走らせる(`RunOne`)

```c
    WallMap_Init(&s_map);
    SearchPlanner_Init(&s_planner, &s_map, algo, kSimStart, DIR_NORTH, s_goals, s_goal_count);
    ...(行き・帰りのコスト，全面探索)
    SearchTime_Init(&st, &cfg->search);
    SearchTime_Start(&st);
    for (int step = 0; step < STEP_LIMIT; step++) {
        WallObservation obs = SimCore_Sense(truth, pos, heading);      // 機体: 壁を読む
        SearchPhase before = s_planner.phase;
        Action a = SearchPlanner_Step(&s_planner, obs);                 // ファームウェアと同じ判断
        SearchTime_Step(&st, &s_planner, obs, a, before);              // 時間を足す
        if (a.type == ACTION_STOP) {
            if (s_planner.phase == SEARCH_PHASE_FAILED) return r;      // 行けない
            if (s_planner.phase == SEARCH_PHASE_DONE) break;           // スタートに戻った
            if (one_way) break;                                        // 片道: ゴールで終わり
            // 機体はゴールの真ん中で 180° 回ってから帰り始める(app/search_run の SearchLoop)。向きを合わせる
            heading = Dir_Opposite(heading);
            s_planner.heading = heading;
            continue;
        }
        if (!SimCore_Execute(truth, &pos, &heading, a)) { ...CRASH...; return r; }
        if (!MazePos_Equal(pos, s_planner.pos) || heading != s_planner.heading) { ...LOST...; return r; }
        ...
    }
```

機体の app 層(`search_run.c` の `SearchLoop`)と同じ形です．違うのは「壁を読む」が迷路のファイルから作ること，「走る」が区画の座標を進めるだけであることです．

**確かめていること**: 壁にぶつかった(`CRASH`)，プランナーの位置がシミュレータの位置とずれた(`LOST`)，5,000 歩で終わらない，のどれかなら止まって終了コード 1 にします．logic 層の誤りを見つけるためです．

### 2.5 探索の時間の見積もり(`search_time.c`)

maze_sim は物理を持たないので，探索の時間は式で見積もります．
機体の探索(`SearchLoop`)が指令ごとにする動きを，`params.h` の値と選んだ速さ(`--search 直進,スラローム,加速度`)でたどって時間を足します．ファームウェアのコードは使いません(`search_time.c` は maze_sim だけのもの)．

| 動き | 数え方(機体の関数) |
|---|---|
| スタート | 右 90° → 尻当て → 左 90° → 尻当て(`StartSequence`) |
| 直進 | 境界から境界まで台形．境界はいつもスラロームの速さで通る．真ん中からは止まった状態から(`GoToNextBoundary`) |
| 左右 | スラローム1回 = (前のオフセット + 曲がる道のり + 後ろのオフセット) ÷ スラロームの速さ．超信地旋回を選んだとき・真ん中にいるときは，真ん中で止まる → 回る → 半区画加速 |
| 180° | 真ん中で止まる → 前と横に壁があれば 90° と尻当てを2回，なければその場で 180° → 半区画加速(`TurnBack`) |
| ゴール・スタート | 真ん中で止まる → 壁があれば尻当て(`TurnBackAtGoal`) → 1 秒待つ |
| 既知の区間 | 先の区画の壁が分かっていれば，機体と同じ先読み(`SearchPlanner_KnownRun`)と指令の列(`RunPath_FromKnownRun`)で，まとめて走る時間 |
| 超信地旋回 | 台形の角速度(180°/s，1,800°/s²) + 前後の待ち 100ms ずつ |
| 尻当て | 下がる 1,200ms + 待ち 100ms + 40mm 進む |

```c
// 台形の速度で dist 進む時間(v_in で入って v_out で出る)。加速度が足りなければ、必要な加速度で一様に変える
static float StraightTime(float dist, float v_in, float v_out, float v_max, float accel, float decel) {
    if (dist <= 0.0f) return 0.0f;
    RunProfile p = { 0 };
    p.accel = accel; p.decel = decel; p.vmax = v_max;
    float t;
    if (!RunProfile_StraightTime(&p, dist, v_in, v_out, &t)) t = 2.0f * dist / (v_in + v_out);
    return t;
}

// 止まった状態から止まるまで、台形の角速度で回る時間
static float RotateTime(float angle_deg, float omega_dps, float alpha_dps2) {
    float a = fabsf(angle_deg);
    if (a * alpha_dps2 >= omega_dps * omega_dps) return a / omega_dps + omega_dps / alpha_dps2;
    return 2.0f * sqrtf(a / alpha_dps2); // 最高角速度に届かない(三角形)
}
```

- 数えないもの: 手を離してから走り出すまでの待ち，区画ごとの計算(走りながら行う)，前壁補正・壁切れ補正による位置のずれ．
- **実機との合い方**: 2026-10-10 に，探索のログ 15 本を区画ごとに再生して比べると，見積もりは実測と **−0.3〜+1.7%** で合いました．600〜700mm/s のスラロームは，前壁補正で曲がり始めが平均 10〜14mm 早まるので，見積もりの方が1回あたり約 15ms 長く出ます(README)．

### 2.6 最短走行の評価

探索が終わったら，分かった壁だけで最短走行の経路を作り，走る時間を見積もります．

```
探索で分かった地図(s_map)
  ├─ Dijkstra_Compute(KNOWN の見方) → Dijkstra_BuildRoute → 区画の経路(機体の最短走行と同じ)
  │    ├─ 本当の迷路で走らせて，壁にぶつからずゴールに着くか確かめる
  │    └─ RunPath_FromRoute(小回りだけ / 大回りあり) → RunList_EstimateTime → 走る時間
  ├─ TimeDijkstra_Compute → 走る時間が最短の経路(比べる用．機体は使っていない)
  │    └─ RunList_ToRoute で区画の経路に戻し，本当の迷路で確かめる
  └─ 本当の迷路を全部知っていたら(truth)の最短 → 探索の限界の目安
```

- 速さは `--band N`(`params.h` の `FAST_BANDS` の N 番目．既定 3 = 1,200mm/s，加減速 5,000，小回り 600，SMALL)で選びます．機体と同じ `RunProfile_ForSpeeds` を使うので，旋回の形と前後のオフセットも機体と同じです．
- **時間の数え方を実機に合わせた**: 2026-10-10 に最短走行のログ 25 本と比べて直しました．前は曲線の部分を理想の円弧の長さで数え，オフセットの中でも加速するとしていたので，見積もりが実測より 5〜12% 短く出ていました．直した後は **0〜−1.5%** です(残りは主に，ログのイベントが 5ms の行に並ぶための遅れ)．直したのはファームウェアの logic 層(`run_path.c`)なので，機体の経路の選び方にも同じ数え方が入っています．

### 2.7 出力の例

2025 年の東北地区大会のクラシックの迷路で，探索を 600 / 500mm/s・加速度 2,000 で走らせた例です(コミット `34f1d1c` のソース)．

```sh
tools/maze_sim/build/maze_sim tools/maze_sim/my_mazes/MM2025_touhoku_CM.txt --search 600,500,2000
```

```
search: round, v 600 / slalom 500 mm/s, accel 2000, slalom | fast run: band 3 (v 1200, accel 5000 / 5000, small turn 600 mm/s)
=== maze ===
(本当の迷路の絵)
reached goal (8,8) after 266 moves (92.5 s)
search time: 127.5 s (straight 37.9, slalom 32.9, pivot 6.4, setpos 11.1 x7, wait 2.0, known runs 37.3 x12 / 122 cells)

=== explored map (cost to goal, known walls only) ===
(探索で分かった地図．数字はゴールまでのコスト，. と : は未知の壁，* は分かっている壁だけでは行けない区画)

=== fastest-run route ===
  0: FORWARD x13
  1: RIGHT
  ...
=== fastest-run commands (route above, large turns) ===
  0: STRAIGHT   x25 /2  2.031 s
  1: SMALL90_R          0.214 s
  ...
  7: LARGE180_R         0.665 s
  ...
search: 266 moves to goal, 80 moves back
search time: 127.5 s (goal / shortest route decided at 92.5 s), setpos 7, known runs 12
route cost: 242 (best possible 242)  = optimal
run time: 14.577 s small turns only, 15.242 s with large turns (negative = not feasible)
time-optimal run: 14.211 s (best possible 13.957 s)
```

同じ迷路で全面探索(`--scope full`)にすると，最短経路が 101.6 秒で決まり(296 歩)，探索全体は 129.9 秒，時間で選んだ最短走行は 13.957 秒(迷路を全部知っていた場合と同じ)になりました．
往復の探索では，コストでは最短(242 = 全部知っていた場合と同じ)でも，走る時間では 14.211 秒と，全部知っていた場合の 13.957 秒より少し遅い経路でした．

**まとめて試す**: 迷路のファイルを2つ以上渡すか，`--batch N`(乱数の迷路 1〜N)にすると，1行の集計を出します．

```sh
tools/maze_sim/build/maze_sim tools/maze_sim/my_mazes/MM20*.txt --search 600,500,2000   # (32×32 の MM は除いた 86 個)
```

```
dijkstra goal 1,7,50,0 back 1,7,50,3 | 86 mazes, 1 failed, optimal  25, moves 111.3 + 79.7 = 191.0, search 102.1 s (goal 59.1 s),
cost ratio 1.122, run time 13.813 s (small) 14.672 s (large) 13.619 s (time-opt, best 13.118 s, optimal 25)
```

| 項目 | 意味 |
|---|---|
| `failed` | 失敗した迷路の数(この例の1つは支部サーキット `MM2025_east_SC`．スタートの規定に合わない迷路) |
| `optimal` | 真の最短(全部知っていた場合と同じコスト)を見つけた迷路の数 |
| `moves` | 探索で動いた区画数の平均(行き + 帰り) |
| `search` / `goal` | 探索の時間の見積もりの平均 / ゴールに止まった時刻の平均 |
| `cost ratio` | 見つけた経路のコスト ÷ 真の最短 の平均 |
| `run time` | 最短走行の時間の平均(小回りだけ / 大回りあり / 時間で選んだ経路) |

86 個の迷路を PC で約 1 秒で試せます．`sweep.sh` はコストの組み合わせを変えて，この集計を並べます．

### 2.8 GUI(`gui.py`)

```sh
python tools/maze_sim/gui.py                    # 前回開いた迷路(なければ乱数の迷路)
python tools/maze_sim/gui.py --random 7         # シード7の乱数迷路
python tools/maze_sim/gui.py --algo adachi --speed 16
```

```
 gui.py(pygame: 描画と操作)
   │ ctypes
   ▼
 sim_lib.py ── 自動で再ビルド(ソースのハッシュ)
   │
   ▼
 maze_sim_lib.dll(sim_api.c + sim_core.c + search_time.c + plant_bridge.c + ファームウェアの logic 層)
   sim_reset / sim_step / sim_pose / sim_wall / sim_cell_value / sim_route / sim_run_plan / sim_plant_log …
```

- **受け渡しは整数とバイト列だけ**: DLL の窓口(`sim_api.c`)は，Python との間で構造体の並びに頼らないよう，整数と配列だけを受け渡します．状態は DLL の中の `static` に1組だけ持ちます．
- **画面**: 見つけた壁(赤)，まだ見ていない本当の壁(灰色)，4方向が分かった区画(緑)，機体と向き，通った跡，区画の数字(プランナーが最後に計算したコスト・歩数)．右の欄に設定・段階・探索の時間の見積もり・最短走行の経路と時間．
- **主なキー**: SPACE 再生 / 一時停止，S 1歩，F 最後まで，R 最初から，L 迷路の一覧，A 足立法 ⇔ Dijkstra，O 往復 → 片道 → 全面，K 最短走行の速度帯，G 最短走行を再生，V 表示する経路(時間で最短 / コストで最短 + 大回り / 全部知っていたら)，X plant_sim を走らせる，Z そのログを開く．
- **プランナーの値の表示**: 機体のプランナーは境界での計算を途中で止める(`Dijkstra_ComputeFrom`)ので，作業領域には今いるノードより遠い所の値が入っていません．表示には `SimCore_PlannerValues` で全部を計算し直した値を使います．
- **最短走行の再生**(`run_motion.py`): 直進は台形(入りと出は前後の旋回の速さ)，旋回は一定の速さで動かします．指令ごとの時間は C の logic 層が求めた値に合わせます．
  **経路の形は表示用の固定の形**(小回りは半径 1/2 区画，大回り 90° は半径 1 区画の円弧，大回り 180° は柱を回る半円)で，速さのパラメータによらず，実機のスラロームの軌道とは一致しません．maze_sim では軌道を作り込まない方針のためです．

### 2.9 大会の迷路を取り込む

公式の迷路図(PNG / JPEG など)を読み取って，classic 形式の迷路ファイルにします(`maze_from_image.py`)．Pillow と numpy を使います．

1. 灰色にして，大津の方法で「壁(濃い色)」と「床」に分ける．
2. 一番長く途切れない縦線を外枠の左右，その間を端から端まで続く横線を上下とする(タイトルの下線などを外枠と間違えないため)．
3. 格子線の並び方から 16 × 16 か 32 × 32 かを決める．
4. 外枠を N 等分した位置の近くで，壁の画素が一番多い列・行を格子線とする．
5. 区画の境目ごとに，両端の柱を除いた真ん中の部分が「長さ方向にどれだけ途切れずに濃いか」を調べ，壁と点線の補助線を分ける(図ごとに自動で閾値を決める)．
6. 区画の中に文字がある区画をゴールとする．

- `maze_batch.py` がフォルダの図をまとめて変換し(変換済みは飛ばす)，`maze_verify.py` が「公式図に印刷された最短の歩数」や「同じ迷路の別の図」と照らし合わせます．
- 2020〜2025 年の公式図 92 枚を変換し，91 枚が OK(残りの1枚は支部サーキット)．全日本 2024・2025 のクラシックは mazefiles のデータと完全に一致しました．
- `maze_catalog.py` がファイル名(`MM<年>[_<地区>]_<種目>`)から大会・年・種目に分け，GUI の一覧(L キー)を作ります．

### 2.10 plant_sim を呼ぶ(`plant_bridge.c`)

maze_sim は区画の判断だけをたどるので，車輪の速さ・ジャイロ・壁センサーの値は持っていません．
それらも入った機体と同じ形式のログが欲しいときは，`--plant-log`(GUI では X キー)で plant_sim を同じ迷路・同じ探索の設定で走らせます．

```sh
tools/maze_sim/build/maze_sim my_mazes/MM2023CM.txt --scope full --search 600,500,2000 --plant-log plant_logs/MM2023CM_full
```

```c
    // sel N: 1番目の項目から N 段回して決める。MENU の1番目が RUN、RUN の1番目が SEARCH(app/mode_ui.c)
    snprintf(ops, sizeof(ops), "sel 0; sel 0; sel 0; sel %d; sel %d; sel %d; sel %d; sel %d; sel %d; hand; wait 3000",
             (int)sp->scope - 1, (algo == SEARCH_ALGO_ADACHI) ? 1 : 0, iv, ia, it, sp->slalom ? 0 : 1);
    ...
    snprintf(cmd, sizeof(cmd),
             "\"%s\" run --maze \"%s\" --ops \"%s\" --out \"%s/truth.csv\" --out-every 10 --flash \"%s/flash.bin\" "
             "--sd-dir \"%s\" --limit-ms %ld %s > \"%s\" 2> \"%s\"", ...);
```

1. 探索の速さが機体で選べる値(`params.h` の `SPEED_SELECT_*`)か確かめ，機体の操作の手順(RUN → SEARCH → MAP 1 → SCOPE → ALGO → SPEED → ACCEL → SLALOM → TURN → 手かざし)を作る．
2. plant_sim の `build.sh` でビルドし直す(今の yuho のファームウェアで走らせるため．`--plant-no-build` で省く)．
3. plant_sim を走らせる(打ち切りは見積もりの2倍 + 60 秒，最低 2 分)．
4. できた `.bin` を `tools/get_log.py --bin2csv` で CSV にする．

できるもの: `search/search_NNNN.bin` / `.csv`(機体の SD と同じログ)，`truth.csv`(本当の状態．10ms ごと)，`flash.bin`(探索で残した地図)，`plant_stdout.txt` / `plant_stderr.txt`．
plant_sim はファームウェアそのものなので，ゴールとコストは `params.h` の値です(迷路ファイルの `G` や `--goal` は使われない．違うときは警告を出す)．

---

## 3. plant_sim(機体の再現)

### 3.1 目的と範囲

実機で走らせたときと同じ状態を PC の上で作り，開発の多くを実機なしで進められるようにするシミュレータです(設計の記録 1)．
迷路を用意し，パラメータを決めて走らせると，実機と同じような位置・速さ・向き・センサーの値・壁の見え方が再現されます．
フルの迷路がなくても探索を試せ，実機では怖い速さも先に試せます．

| 深さ | 中身 | 含めるか |
|---|---|---|
| ① 論理 | 区画単位の探索・経路 | 含める(ファームウェアそのもの) |
| ② 軌道 | 位置・速さ・向きの時系列(プラントモデル) | 含める |
| ③ センサー | 壁センサーの値と，それを使う壁の制御・壁の判定 | 含める |

置き場所は git の worktree `M:/User/Desktop/school/club/sim`(ブランチ `feature/plant-sim` → `feature/plant-model-fit`)の `tools/plant_sim/` です．
yuho のフォルダはファームウェア(CubeIDE)の作業に使い，シミュの作業と混ざらないように分けました(設計の記録 7)．

### 3.2 作り方: ファームウェアをそのまま動かし，ハードだけ差し替える

```
 ┌──────────────── plant_sim.exe(PC) ─────────────────────────────────────────┐
 │                                                                             │
 │  ファームウェア(yuho のフォルダから，そのままコンパイル)                        │
 │    app/*.c(test_mode.c を除く．mode_ui.c は関数の名前を変えて)                 │
 │    logic/*.c(全部)                                                          │
 │    interface/battery.c(HAL を使わないので実機のもの)                          │
 │    params.h，global.h など                                                    │
 │        │ HAL_GetTick，HAL_Delay，interface の関数を呼ぶ                         │
 │        ▼                                                                    │
 │  シミュ(差し替え)                                                              │
 │    sim_inc/main.h …… CubeMX の main.h の代わり                                │
 │    sim_clock.c …… 仮想の時計(HAL_GetTick，HAL_Delay，1ms の割り込み)          │
 │    sim_hw.c …… interface 層(エンコーダ，モーター，ジャイロ，壁センサー，LED…)  │
 │    sim_sd.c …… SD カード(PC のフォルダへ)                                    │
 │    sim_operator.c，sim_ui_hook.c …… 機体を操作する人，値の聞き方の横取り       │
 │    plant.c …… 本当の機体(車輪・回転・滑り)                                   │
 │    sensor_model.c，world.c …… 壁センサーのモデル，迷路の形と当たり            │
 │    sim_main.c …… CLI                                                       │
 └─────────────────────────────────────────────────────────────────────────────┘
```

**境界を interface 層と HAL に置いた理由**(設計の記録 2・6): app 層と logic 層が HAL から使っているのは `HAL_GetTick`(65 か所)と `HAL_Delay`(62 か所)と `printf` だけでした(grep で数えた)．
例外は `app/test_mode.c`(TIM のカウンタを直接読む)だけです．
そのため，`main.h` を差し替えて interface の関数を作り直せば，ほかは**ファームウェアのソースを1行も変えずに**コンパイルできます．
これは，ファームウェアを「計算とハードを分ける」形(ソフトウェアの記事の 1.3)にしておいた成果です．

**`main.h` の差し替え**(`sim_inc/main.h`):

```c
// plant_sim 用の main.h。Core/Inc/main.h(CubeMX が作る HAL の宣言)の代わりに読ませる。
// build.sh で -I の先頭にこのディレクトリを置くので、ファームウェアの "main.h" はこちらになる。
#include <stdio.h>
#include "global.h"

// 仮想の時計(sim_clock.c)。呼ぶたびに時計が進み、1ms の境目で割り込みの処理が走る。
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
void Error_Handler(void);

// CMSIS の割り込みの許可・禁止(logger.c の Logger_Event が使う)。
// シミュでは割り込みが HAL_GetTick / HAL_Delay の中でしか入らないので、禁止の間に入ることはない。何もしない。
static inline uint32_t __get_PRIMASK(void) { return 0u; }
static inline void __set_PRIMASK(uint32_t primask) { (void)primask; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}
```

**ビルド**(`build.sh`):

```sh
# どのファームウェアをコンパイルするか: 1. 環境変数 YUHO_FW  2. fw_root.local の1行目  3. このリポジトリ
APP=$(ls "$FW"/Core/Src/app/*.c | grep -v '/test_mode\.c$' | grep -v '/mode_ui\.c$')
LOGIC=$(ls "$FW"/Core/Src/logic/*.c "$FW"/Core/Src/logic/*/*.c)
IFACE="$FW/Core/Src/interface/battery.c"
SIM="sim_main.c sim_clock.c sim_hw.c sim_sd.c sim_operator.c sim_ui_hook.c plant.c world.c sensor_model.c ../maze_sim/sim_core.c"
CFLAGS="-std=gnu11 -Wall -Wextra -O2 -Isim_inc -I. -I$FW/Core/Inc"
# mode_ui.c の値を選ぶ関数と手かざしの待ちを *_fw の名前にする(下見のため。ファームウェアのソースは変えない)
RENAME="-DModeUI_SelectValue=ModeUI_SelectValue_fw -DModeUI_SelectValueFrom=ModeUI_SelectValueFrom_fw"
RENAME="$RENAME -DModeUI_WaitHandStartOrClick=ModeUI_WaitHandStartOrClick_fw -DModeUI_WaitHandStart=ModeUI_WaitHandStart_fw"
gcc $CFLAGS $RENAME -c -o build/mode_ui.o "$FW/Core/Src/app/mode_ui.c"
gcc $CFLAGS -DSIM_FW_DESC="\"$FW_ABS ($FW_REV)\"" -o build/plant_sim $SIM $APP $LOGIC $IFACE build/mode_ui.o -lm
```

- **シミュのコードとファームウェアの場所を分ける**: シミュのコードは worktree に置き，コンパイルするファームウェアは `fw_root.local`(git に入れない．この PC では yuho のフォルダ)で選びます．
  そうすると，CubeIDE で作業中のファームウェア(コミット前の変更も)をそのまま試せます．
- 同じシミュでも，いつビルドしたかで結果が変わりうるので，使ったファームウェアの場所と版(ブランチ@コミット．コミット前の変更があれば `+dirty`)を実行ファイルに埋め込んで表示します．
- 迷路のファイルの読み込みは maze_sim の `sim_core.c` を一緒にコンパイルして使います．

### 3.3 仮想の時計: 割り込みをメインの途中に入れる

実機では TIM6 の割り込みが 1ms ごとにメインの途中へ入ります．PC にはその割り込みがないので，**ファームウェアが時計を読むたびに時計を進め，1ms の境目をまたいだら，その場で割り込みの処理を呼びます**(`sim_clock.c`．設計の案2)．

```c
static uint64_t s_now_us = 0;   // 仮想の時刻[us]
static uint32_t s_tick_ms = 0;  // HAL の tick(実機の uwTick)
static uint32_t s_poll_us = 10; // HAL_GetTick 1回で進める時間(メインの処理の1周の時間の目安。実機の値は未確認)

static void OneTick(void) {
    s_in_tick = true;
    if (s_plant_step != NULL) s_plant_step();   // 1. 機体のモデルを 1ms 進める(SimHw_PlantTick)
    s_tick_ms++;                                // 2. HAL の tick を進める
    if (s_tim6_on) {                            // 3. TIM6 の割り込み(interface/timer.c と同じ順)
        Sensor_ReadAll();
        App_ControlTick();
        Logger_Sample();
    }
    if (s_after_tick != NULL) s_after_tick();   // 4. 本当の状態の記録・操作する人・終わりの判定
    s_in_tick = false;
}

// 時計を t_us まで進める。途中の 1ms の境目ごとに OneTick を呼ぶ。
static void AdvanceTo(uint64_t t_us) {
    while (1) {
        uint64_t next = ((uint64_t)s_tick_ms + 1u) * 1000u;
        if (next > t_us) break;
        s_now_us = next;
        OneTick();
    }
    s_now_us = t_us;
}

uint32_t HAL_GetTick(void) {
    if (!s_in_tick) AdvanceTo(s_now_us + s_poll_us);
    return s_tick_ms;
}

// STM32 の HAL と同じく、1 足した時間を待つ(HAL_Delay(1) は 1〜2ms 待つ)。
// 待っている間はメインに何もないので、1回ずつ次の 1ms の境目まで飛ばす(結果は細かく回すのと同じ)。
void HAL_Delay(uint32_t ms) {
    uint32_t t0 = HAL_GetTick();
    uint32_t wait = ms;
    if (wait < 0xFFFFFFFFu) wait++;
    while (HAL_GetTick() - t0 < wait) {
        if (!s_in_tick) AdvanceTo(((uint64_t)s_tick_ms + 1u) * 1000u);
    }
}
```

- 1ms の中の順番は，**機体を 1ms 進める → tick → センサー → 制御 → 記録**です．モーターへの指令は，割り込みで決めた値を次の 1ms の間ずっと使います(実機は割り込みの計算の時間だけ遅れて変わるが，それは入れていない)．
- メインの待ちのループは `HAL_GetTick` を何度も呼ぶので，そのたびに 10µs ずつ時計が進み，1ms の境目で割り込みが入ります．`HAL_Delay` は次の境目まで一気に飛ばします．
- 終わらせるときは `SimClock_Stop()` が `longjmp` で `SimClock_Run()` の呼び出し元へ戻ります(ファームウェアのモードは「戻らない」作りなので)．
- **時計が進むのは HAL を呼んだときだけ**です．そのため次のことに気をつけます．
  - メインの計算そのもの(境界での経路の計算など)は時間がかかりません．実機では 0〜3ms かかる `SearchPlanner_Step` が，シミュでは 0ms です(ログの `plan_ms` は 0)．
  - HAL を呼ばないループは時計が進まずに止まります．`main.c` の最後の `while (1)` は，シミュでは `HAL_Delay(1)` を入れたもの(`ScenarioRun`)にしています．
- 割り込みの禁止(`__disable_irq`)は何もしません．割り込みは `HAL_GetTick` と `HAL_Delay` の中でしか入らず，`Logger_Event` の禁止の間にこの2つは呼ばれないためです．

### 3.4 本当の機体のモデル(`plant.c`)

「本当の機体」の値は `PlantParams` に持ち，`params.h` とは分けます．**`params.h` は「制御が思っている機体」，`PlantParams` は「本当の機体」**です．
初めは `params.h` と同じ値(FF の式の逆)から始め，その後に実機のログに合わせて回転の応答などを足しました(設計の記録 21・22)．

**式**(設計の記録の第1部 1.9):

```
車輪 i の正味の電圧:  n_i = 電圧_i − FRIC_i sign(v_i) − GAIN_i v_i        (止まっていて |電圧| ≤ 摩擦なら動かない)
加速度に直す:        acc_i = n_i / ACC_i
並進と回転に分ける:   a_c = (acc_L + acc_R)/2，  q = (acc_R − acc_L)/2

回転は2慣性系(車輪側と機体を，タイヤのたわみのばね・減衰でつなぐ．単位は車輪の周りの速さ [mm/s]):
  rot = (v_R − v_L)/2(車輪側)，u_b(機体の回転を車輪の速さに直したもの)，δ' = rot − u_b(タイヤのたわみ)
  F = K δ + C δ'，  K = ω_n² (1 − r_w) s，  C = 2 ζ ω_n (1 − r_w) s
  車輪側:  r_w s  d(rot)/dt = q − F
  機体側:  (1 − r_w) s  du_b/dt = F

機体の回る速さ(ジャイロが測る):  ω_b = 2 k(v) (1 + ε) u_b / トレッド，  k(v) = k0 − k1 |v|[m/s]
スリップ角:  dβ/dt = (K v ω_b (1 + ε_β) − β) / C_β
位置:  dx/dt = v cos(θ − β)，  dy/dt = v sin(θ − β)，  dθ/dt = ω_b
ε，ε_β: 1次遅れの雑音(ばらつき)．--seed で決まる
```

| 値 | 既定 | 意味 | 決め方 |
|---|---|---|---|
| `fric_v`，`gain_v`，`acc_v`(左右) | `params.h` の FF と同じ | 車輪ごとの1次遅れ + 摩擦 | FF の式の逆 |
| `pivot_fric_ccw_v`，`pivot_fric_cw_v` | `params.h` と同じ | 回るときに横にこする摩擦．回る成分の割合 \|rot\|/(\|v\| + \|rot\|) をかけて足す(この減らし方は仮定) | — |
| `tread_mm`，`wheel_diameter_mm` | 64.75，23.81 | 実効のトレッド，タイヤの直径 | `params.h` |
| `slip_k`，`slip_c_s` | 0.0219，0.02 | スリップ角の K，C | `params.h` |
| `vbat_v` | 8.0 | 電池の電圧(一定) | — |
| `rot_acc_scale`(s) | 1.587 | 回転の重さ ÷ 並進の重さ(ファームウェアの `ANGULAR_FF_ACC_SCALE` 1.5 とほぼ同じ) | 全面探索のログに閉ループで合わせた(記録 21) |
| `rot_wheel_frac`(r_w) | 0.092 | 回転の重さのうち車輪側の割合 | 同上 |
| `yaw_k0`，`yaw_k1` | 0.981，0.179 /(m/s) | 定常の滑り(600mm/s で ω_b/ω_w = 0.874) | 同上 |
| `yaw_wn`(ω_n)，`yaw_zeta`(ζ) | 71.1rad/s(約 11Hz)，0.036 | タイヤのたわみによる回転の固有角振動数と減衰比 | 同上 |
| `yaw_noise`(σ)，`yaw_noise_tau_s`(τ) | 0.113，0.055s | 回り方のばらつき(約 11%) | 同上 |
| `slip_noise`(σ_β)，`slip_noise_tau_s` | 0.4，0.055s | 横のずれのばらつき(スリップ角の 40%) | 横のセンサーの最大の分布と当たる回数で選んだ(記録 22) |
| `contact_e`，`contact_mu` | 0，0.3 | 壁に当たったときの跳ね返り係数，こする摩擦係数 | 合わせていない(仮) |
| `substeps` | 10 | 1ms を 10 回に分けて積分する | — |

```c
void Plant_Step(PlantState *s, const PlantParams *p, double dt_s) {
    uint32_t n = (p->substeps == 0) ? 1 : p->substeps;
    double h = dt_s / (double)n;
    ...
    for (uint32_t k = 0; k < n; k++) {
        ...(回る成分の割合で横の摩擦を足す，正味の電圧 → 加速度)
        double a_c = 0.5 * (acc[0] + acc[1]);
        double q = 0.5 * (acc[1] - acc[0]);
        if (two_mass) {
            double ib = (1.0 - rw) * rot_scale;
            double f = wn * wn * ib * s->tire_defl_mm + 2.0 * p->yaw_zeta * wn * ib * (rot - s->u_body);
            a_d = (q - f) / (rw * rot_scale);   // 車輪側
            du_b = f / ib;                      // 機体側
        } else {
            a_d = q / rot_scale;                // 機体は車輪とそろって回る
            du_b = 0.0;
        }
        ...(車輪の速さを進める．摩擦で向きが変わる所では止める)
        ...(ε を進める，u_b とたわみを進める)
        double kv = p->yaw_k0 - p->yaw_k1 * fabs(s->v_mm_s) * 1e-3;
        s->omega_rad_s = kv * (1.0 + s->yaw_eps) * s->u_body / half;
        double beta_ss = p->slip_k * (s->v_mm_s * 1e-3) * s->omega_rad_s * (1.0 + s->slip_eps);
        if (p->slip_c_s > 0.0f) s->beta_rad += (beta_ss - s->beta_rad) / p->slip_c_s * h;
        else s->beta_rad = beta_ss;
        double dir = s->theta_rad - s->beta_rad;
        s->x_mm += s->v_mm_s * cos(dir) * h;
        s->y_mm += s->v_mm_s * sin(dir) * h;
        s->theta_rad += s->omega_rad_s * h;
    }
}
```

- **2慣性系にした理由**: 実機のスラロームでは，車輪は目標どおりに回っているのに機体(ジャイロ)が遅れ，車輪も大きく揺れていました．機体が車輪とそろって回るモデルではどちらも出ないためです．どのログから何を読んでこの式にしたかは 5.11 に書きます．
- 合わせた値を全部「前の形」(s = 1，r_w = 1，k = 1，ω_n = 0，ε = 0)にすると，前のシミュとバイト単位で同じログになることを確かめてあります．`--set` で個別に戻せます．
- ドライバが止まっている(STBY が Low)ときも，電圧 0 として同じ式で動かします．空転かブレーキかは，ドライバの動きを確かめていません(未確認)．
- 電圧は「PWM ÷ 4199 × 電池の電圧」です(`SimHw_PlantTick`)．

### 3.5 センサーのモデル(`sim_hw.c`，`sensor_model.c`)

| センサー | シミュでの作り方 |
|---|---|
| エンコーダ | 車輪が回った距離を，本当のタイヤの直径でパルスに直す(4逓倍込み)．`floor` して 16bit で折り返す．向きはファームウェアの読み方(`ENCODER_*_SIGN`)の逆．右は「人が手で回した分」も足す |
| ジャイロ | 本当の角速度 ω_b を，ファームウェアの読み方(`GYRO_Z_SIGN`，16.4LSB/dps)の逆で整数にする．ゼロ点のずれは `gyro_off` で入れられる．センサーの雑音は入れていない(ばらつきは機体の側の ε) |
| 電池 | 一定の電圧(8.0V)を AD の値に直す |
| 壁センサー | 受光部の位置から光線を1本飛ばし，壁・柱の面までの距離 d と，面の法線とのなす角 φ から AD を計算する(下) |
| 手かざし | FL を手かざしのしきい値 + 200 まで上げる |
| ボタン・LED・UART | ボタンは「操作する人」の押した状態．LED は覚えるだけ．UART へのバイト列は捨てる(`printf` は標準出力へ) |
| flash | `--flash` のファイル(なければメモリ)．実機と同じ見出し(`YMAP`・長さ・合計) |
| SD | `--sd-dir` のフォルダ(3.7) |

**壁センサーのモデル**(記録 13・21):

```
AD = b + k × exp(−d / λ) × (cos φ)^m + 雑音
```

```c
void SensorModel_Read(const PlantState *s, uint16_t out[SENSOR_COUNT]) {
    double c = cos(s->theta_rad), sn = sin(s->theta_rad);
    for (int i = 0; i < SENSOR_COUNT; i++) {
        const SensorParams *p = &g_sensor_params[i];
        double ox = s->x_mm + c * p->x_mm - sn * p->y_mm;    // 受光部の位置(迷路の座標)
        double oy = s->y_mm + sn * p->x_mm + c * p->y_mm;
        double d = 0.0, ci = 1.0;
        double v = p->b;
        if (World_Raycast(ox, oy, s->theta_rad + p->angle_deg * PI / 180.0, p->max_mm, &d, &ci)) {
            v += p->k * exp(-d / p->lambda_mm) * pow(ci, p->m);
        }
        v += p->noise_sd * Gauss();
        ...(0〜4095 で切る)
    }
}
```

| センサー | 受光部 x，y [mm] | 向き | b | k | λ [mm] | m | 雑音 |
|---|---|---|---|---|---|---|---|
| L | 56.16，−15.29 | +60° | 29.2 | 5282.6 | 43.8 | 1.82 | 1.3 |
| FL | 38.59，+30.17 | +7° | 18.8 | 2104.9 | 66.5 | 1.61 | 0.8 |
| FR | 38.59，−30.17 | −7° | 20.2 | 1184.3 | 83.7 | 1.60 | 1.0 |
| R | 56.16，+15.29 | −60° | 14.4 | 5252.9 | 41.6 | 1.95 | 1.1 |

- 位置と向きは CAD(設計値)です．横のセンサーは交差しています(L は右側に付いていて左を向く，R はその逆)．発光部は受光部と上下に重ねて付いているので，光線は受光部から1本だけ飛ばします．
- 係数は，区画の真ん中で 360° ずつ回ったログ(SEARCH_SPIN)で形を決め，前のセンサーの見え方が変わった(2026-10-10 の 16:11〜16:46 の間に FR が約 2.5 倍)後の探索のログで合わせ直したものです．距離の累乗の形から指数の形にした理由も含めて，5.9 に書きます．
- 光線1本なので，光の広がり(柱の横・壁の切れ目での値の変わり方)は入っていません．壁が切れる位置が実機より早く見える(右で約 8mm)のは，このためと考えています(記録 20)．

### 3.6 迷路の形と当たり(`world.c`)

**座標**: 原点はスタート区画の南西の柱の中心．x が東，y が北 [mm]．区画 (cx, cy) の真ん中は (cx × 180 + 90, cy × 180 + 90)．機体の向き θ は東から反時計回り(北が 90°)．

**壁と柱**: 壁は柱と柱の間の厚さ 12mm の板，柱は 12mm 角で全部の格子点にあります．どちらも軸にそろった四角(AABB)として持ち，光線や機体の近くの区画の分だけを集めます(`CollectBoxes`)．

**光線**(`World_Raycast`): 光線の届く範囲(±1 区画の余裕)の四角を集め，四角と光線の交わり(slab 法)で一番近い面を探します．面の法線と光線のなす角の cos も返します．

**機体の外形**: `base_plate.DXF` の形(全長 100mm，幅 70mm．前 +62.34，後ろ −37.66，左右 ±35．前の2つの角は 半径 15mm の円弧 → 45° の直線 → 半径 15mm の円弧．円弧は3つの線分で近似)の凸の多角形です．

**当たり**(`World_ResolveContact`．1ms ごと):

1. 外形と近くの壁・柱の重なりを，分離軸の定理で調べる．重なっていれば，一番短い向きに押し戻す．
2. 押し戻す向きが機体の前向きに近い(cos > 0.7)なら「後ろの面が当たった」(尻当て)．後ろの面が壁にそろう向きへ，めり込みの分(めり込み ÷ 35mm [rad] まで)だけ回す(近似)．
3. それ以外は「衝突」(`CONTACT_OTHER`)．当たった点が壁に食い込む向きの速さを，機体の回転への力積で止める(記録 22)．

```
r = P − 機体の中心，  v_P = v_機体 + ω_b × r，  v_n = v_P · n
J_n = −(1 + e) v_n / (1 + (r × n)²/ρ²)               並進の重さを 1 とした力積
Δω_b = J_n (r × n)/ρ² + J_t (r × t)/ρ²               J_t: 壁に沿ってこする摩擦(|J_t| ≤ μ J_n)
ρ² = s (1 − r_w)(トレッド/2)²                         機体の回転の慣性(回転のモードの機体側と同じ)
```

並進の速さは車輪で決まるので変えません(位置は押し戻すだけ)．力積は機体側の回転 u_b に入れるので，タイヤのばねを通して車輪にも返ります．
押し当てている間も車輪はモーターのモデルのまま空回りし，エンコーダはその分を数えます(実機の尻当てと同じ)．
衝突したら既定では止めます(`--no-crash-stop` で止めない)．

### 3.7 SD と flash(`sim_sd.c`，`sim_hw.c`)

- **SD**: `--sd-dir` のフォルダを SD カードの中身とみなします．付けなければ「SD カードなし」(実機でカードがないときと同じ)．
  ファイルの名前の付け方(`dir/prefix_0001.bin`，`sent/` の番号も使用済み)は `interface/sdcard.c` と同じです．
  走りながら流す書き方は，PC ではすぐ書きますが，`SDCard_StreamPoll` が「書いている」を返す時間を `--sd-write-ms`(既定 16ms．実機の平均の下の端)で決めます．
  その結果，ファームウェアの `logger.c` と `run_log.c` をそのまま動かして，**実機と同じ形式のログ(`.bin`)**ができます．`log_viewer` や MATLAB の `yc.load_log` でそのまま開けます．
- **flash**: `--flash` のファイルに実機と同じ形(見出し + 地図)で書きます．走らせ終えても残るので，探索と最短走行を別の実行で続けられます(実機で電源を入れ直してモードを選び直すのと同じ)．
  地図は迷路と結び付いていないので，別の迷路で最短走行を走らせると，実機で迷路を組み替えたときと同じく合いません．

### 3.8 機体を操作する人と，値の聞き方の下見

**操作する人**(`sim_operator.c`．記録 15): ファームウェアのモード選択(UI)はそのまま動かし，シミュの中の「人」が右の車輪を手で回す・ボタンを押す・手をかざします．
モードごとに入口を差し替える方法(案 a)ではなく，この方法(案 b)にしたのは，どのモードでも同じ仕組みで動き，起動から UI まで実機と同じ道を通るためです．

| 手順 | 中身 |
|---|---|
| `sel N` | 右の車輪を N 段回して(1段 = タイヤ 1/4 周)，ボタンを押す |
| `turn N` | 右の車輪を N 段回す(負なら逆) |
| `click` | ボタンを押して離す(100ms) |
| `hand` | 手をかざして離す(300ms) |
| `wait MS` | MS[ms] 待つ |

例: 探索(RUN → SEARCH，地図 1，往復，Dijkstra，直進 600，加速度 2000，スラローム 500，スラロームで曲がる)は `sel 0; sel 0; sel 0; sel 0; sel 0; sel 3; sel 0; sel 2; sel 0; hand; wait 3000`．

- 各操作の前に，**ファームウェアが UI で待っている**(`Button_IsPressed` を 200ms 以上続けて読んでいる)ことと，前の操作でボタン・手を離してから 300ms 経ったことを確かめます．UI の待ちはどれもボタンを読み続けるので，これで間合いが取れます．
- 1段は 100ms で回して 50ms 休みます．最後の段は 0.3 段多く回し(1段のパルス数は整数でないので，ちょうど N 段では届かないことがある)，回し終えて 100ms 置いてからボタンを押します．回し終えた瞬間に押すと UI が最後の回転を読む前に決まってしまったためです．

**下見**(`sim_ui_hook.c`，`plant_sim run --probe`．記録 17): 操作の手順を全部やった後，ファームウェアが次に UI で何を待っているかを返して止まります．

```
probe<TAB>value<TAB>名前<TAB>単位<TAB>始めの番号<TAB>数<TAB>値1,値2,...     値を選ぶのを待っている
probe<TAB>hand                                                     手かざしを待っている
probe<TAB>other                                                    それ以外(一番上のメニューなど)
```

`build.sh` で `mode_ui.c` だけを `-DModeUI_SelectValue=ModeUI_SelectValue_fw` などの名前でコンパイルし，ほかのファイルからの呼び出しを `sim_ui_hook.c` の同じ名前の関数が受けます．何を聞いているか(名前・単位・値の一覧)を覚えてから本物を呼びます．
ファームウェアのソースは変えません．GUI はこの下見で次の値の選び方を出すので，**ファームウェアでメニューや値を変えても GUI を直さなくて済みます**．

### 3.9 CLI(`sim_main.c`)

| コマンド | 中身 |
|---|---|
| `plant_sim straight [--dist 540] [--vmax 500] [--vend 0] [--acc 2000]` | 起動して直進を1本走らせる(UI を通らない) |
| `plant_sim run --ops "..." [--probe]` | `main.c` と同じ順に起動し，操作の手順でモードを選んで走らせる |
| `plant_sim geometry` | 機体の外形とセンサーの位置・向き，スタートの区画を出す(GUI が読む) |
| `plant_sim rays <迷路>` | 標準入力の「x y θ」ごとに，4つのセンサーの光線の距離と cos を出す(センサーのモデルを合わせる解析用) |

| オプション | 中身 |
|---|---|
| `--maze <file>` | 迷路(maze_sim と同じ classic 形式)．なければ外周の壁だけ |
| `--out <csv>`，`--out-every <ms>` | 本当の状態を CSV に(既定 1ms ごと) |
| `--sd-dir <dir>`，`--sd-write-ms <ms>`，`--log-dec <ticks>` | SD のフォルダ，書き込みの時間，(straight の)記録の間隔 |
| `--flash <file>` | flash をファイルに置く |
| `--seed <n>` | 雑音とばらつきの乱数の種 |
| `--start-dx`，`--start-dy`，`--start-deg` | 置く位置と向きをずらす |
| `--no-crash-stop` | 衝突しても止めない |
| `--limit-ms <ms>` | 時間の上限(run は既定 600 秒) |
| `--poll-us <us>` | `HAL_GetTick` 1回で進める時間(既定 10µs) |
| `--set 名前=値` | 本当の機体の値(`PlantParams`)を変える |

**本当の状態の CSV**(`--out`)の列: `t_ms`，`x_mm`，`y_mm`，`theta_deg`，`beta_deg`，`v_wheel_l/r`，`v_mm_s`，`omega_dps`，`volt_l/r`，`pwm_l/r`，`driving`，`target_mm_s`，`target_omega_dps`，`fw_vl/vr`，`fw_angle_deg`，`fw_dist_mm`(ファームウェアが思っている値)，`ad_l/fl/fr/r`，`contact`(0 なし，1 後ろ，2 衝突)，`ray_l/fl/fr/r`(光線の長さ)．
「本当の値」と「ファームウェアが思っている値」を並べて見られるのが，実機のログにない所です．

**終わり方**: 手順を全部やった後に一度モーターが動き，その後モーターが 2 秒止まって UI で 1 秒待っていたら「走り終わった」(`done (script)`)．手順の後に走らないまま UI で 10 秒待ったら止める．衝突(`CRASH`)，時間切れ(`time limit`)．最後に `end:` の行に理由・時刻・位置を出します．

**例 1: 直進**(迷路なし．外周の壁だけ):

```
$ plant_sim straight --dist 540 --vmax 500 --acc 2000 --out truth.csv --out-every 50 --sd-dir sd
firmware: ...
log: straight/straight_0001.bin
log saved (dropped 0 rows)
end: done (reason 0), t 4310 ms, x 91.60 mm, y 629.97 mm, theta 89.913 deg, crash 0 ms
```

スタート区画の真ん中(90，90)から北へ 540mm 走り，y = 629.97mm で止まりました(539.97mm)．PC では 1 秒かかりません．

**例 2: 大会の迷路で探索**(この記事を書くときに試した．2026-10-12):

```
$ plant_sim run --maze tools/maze_sim/my_mazes/MM2025_touhoku_CM.txt \
    --ops "sel 0; sel 0; sel 0; sel 0; sel 0; sel 3; sel 0; sel 2; sel 0; hand; wait 3000" \
    --out truth.csv --out-every 10 --flash flash.bin --sd-dir sd --limit-ms 400000
...
operator: 9497 ms  hand 0
operator: 12797 ms  wait 3000
end: CRASH (reason 4), t 21534 ms, x 257.51 mm, y 2050.00 mm, theta -440.799 deg, crash 1 ms
```

- 探索を始めて約 10 秒(シミュの中の時刻 21.5 秒)で，区画 (0,11) で右に曲がった直後に (1,11) でもう一度右に曲がる所(連続する小回り)で，前の左の角が壁に当たって止まりました．種 1〜3 のどれでも同じ所で当たり，記録 21 より前の機体のモデル(`--set` で戻したもの)でも同じでした．
- ログ(`sd/search/search_0001.bin`)を見ると，(0,11) で曲がり始めるのが本当の位置で約 26mm 遅れていました．その前の直進で見つけた右の壁切れ2つが，予想から 37〜39mm 外れていて補正に使われていませんでした(±30mm より外は使わない．7.7.1)．
- 実機がこの迷路でどう走るかは分かりません(この迷路の実機のログはない)．原因は調べていません(未確認)．
  連続する小回りで当たることは実機でも起きていて，設計の記録 21・22 でも「当たる場所は実機と同じにならない」とされている所です．

### 3.10 GUI(MATLAB．`gui/plant_sim_gui.m`)

```matlab
cd tools/plant_sim/gui
app = plant_sim_gui();
```

| 部分 | 中身 |
|---|---|
| 迷路 | 開く(classic 形式)，外周だけ，クリックで壁を置く・消す，保存 |
| 走らせる | メニューとモードを選ぶ(ファームウェアの `mode_ui.c` から正規表現で読む)．その先で聞かれる値は下見で聞いて「次の値」に出す．選んで「決める」を押すたびに次を聞く．手かざしの待ちまで来ると「準備ができた」になり，手順の最後に `hand` が付く．「走らせる」で plant_sim を呼ぶ |
| 結果 | 終わった理由(`end:`)，操作の記録，ファームウェアの `printf` |
| 再生 | 本当の位置の機体の外形，センサーの光線，通った跡．下に壁センサーの値と速さ．衝突した所は赤い × |

- `.mlapp`(App Designer)ではなく，コードで画面を組んでいます(`uifigure`)．差分が読めて，Claude が直せるためです(記録 16)．
- 走らせた結果は `build/gui_run/`(`maze.txt`，`truth.csv`(10ms ごと)，`sd/`，`stdout.txt`)．

### 3.11 モデルを実機に合わせる

本当の機体のモデルは，実機のログに合わせて作りました．どのログのどの部分から何を読み取り，どう式にしたかは 5章にまとめます．

| 何を | 使ったログ | 合わせ方 | 5章 |
|---|---|---|---|
| 壁センサー | SEARCH_SPIN(区画の真ん中で回る)，16:46 以降の探索 12 本 | 光線で距離と角度を求め，非線形の最小二乗 | 5.9 |
| 回転の応答とばらつき | 全面探索 search_0030・0031 | 同じ迷路・設定で plant_sim を**閉ループのまま**走らせ，Nelder-Mead | 5.11 |
| 横のずれのばらつき・当たり | 同じログの当たった所と，横のセンサーの分布 | 分布を比べて選ぶ | 5.12 |

合わせに使った Python のスクリプトは作業用の場所にあり，リポジトリには入れていません(ユーザーの方針で解析は MATLAB)．SEARCH_SPIN での壁センサーの合わせだけは，MATLAB に移した `analysis/fit_sensor_spin.m` が worktree にあります．

### 3.12 実機とどれだけ合っているか

実機の全面探索 3 本(search_0030〜0032)と同じ迷路・設定で比べた結果です(記録 20〜22)．

| 比べた値 | 実機 | 最初のモデル(記録 20) | 今のモデル(記録 22．種 4 つ × 3 本) |
|---|---|---|---|
| 区画ごとの判断 | 66 区画 | 最初の 63 区画は同じ | — |
| STEP の時刻の差 | | 最大 0.09〜0.21 秒 | 最大 0.16〜0.24 秒(記録 21) |
| 曲がり終わりの向きのばらつき(sd) | 1.0〜1.4° | 0.1° | 1.2〜1.8° |
| 前壁補正のずれ | −8〜−13mm | −1mm | −12〜−14mm |
| 真ん中で止まったときの FL + FR | 1,580〜1,796 | 約 950 | 1,491〜1,694 |
| 境界の手前の FR | 83〜92 | 約 45 | 88〜89 |
| 向きのずれの最大(走り全体) | 11〜21° | — | 9〜13°(1本で 20.1°) |
| 壁との接触(衝突) | 3 本とも1回 | なし | 12 本中 6 本(7〜381ms) |

- **判断(logic 層)と時間は，最初から実機をよく再現していました**．ファームウェアそのものを動かしているためです．
- 物理のずれ(曲がった後の向きのばらつき，壁への近づき，当たり)は，最初は再現できませんでした(シミュの機体が「ばらつかない」ため)．回転の2慣性系とばらつきを入れて，実機の範囲に入りました．
- ただし，**当たる「場所」は実機と同じになりません**．実機の曲がった後の横のずれは場所ごとに決まっていて，その理由が地図からは分からないため，ばらつきとして入れているからです(記録 22)．
- このまま plant_sim の上でゲインやオフセットを直すと，シミュの癖に合わせ込むおそれがあります．先にモデルを合わせる，という順番を守っています(記録 20)．

### 3.13 plant_sim で見つかったこと・決まっていないこと

**見つかったこと**:

- **`logger.c` の流す方式の競合**(記録 8): SD の書き込みを一瞬で終わるもの(`--sd-write-ms 0`)にすると，ログの時刻が 0 に戻ったり，`-O2` でセグメンテーション違反で落ちたりしました．
  割り込みがブロック A を 180 行で埋めて「いっぱい」にした後，次の記録の前にメインが A を送り終えて「いっぱい」を下ろすと，割り込みは A に 181 行目(ブロックの外)を書いてしまう，というものです．
  実機の書き込みは平均 16〜30ms で記録の間隔(5ms)よりずっと長く，普段は起きないはずなので，**実機で起きるまで直さない**とユーザーが決めました(記録 9)．`--sd-write-ms 3` などで再現できます．
- **`--sd-dir` に絶対パスを渡すとログが残らなかった**(記録 19): ドライブ名(`C:`)の `mkdir` の失敗を「作れなかった」と扱っていた．直した．

**決まっていないこと**(設計の記録の第1部 1.8):

- 「スリップ以外の遅れ」(7.5mm)を機体のモデルにどう入れるか(原因が分かっていない)．
- モデルの式の「正」をどこに置くか(C のコアと MATLAB の `+yc` に同じ式が二重にできる)．
- 連続する小回りで実機が壁・柱に当たる場所の再現．当たったときの跳ね返り係数・摩擦係数は合わせていない．
- 壁センサーは機体の状態(取り付け)で変わる．今の値は 10-10 の 16:46 以降の機体のもの．
- GUI で実機のログと重ねる機能はまだない．

---

## 4. turn_sim(スラロームと滑り)

### 4.1 目的

turn_sim は，**スラローム1回だけ**を細かく調べる道具です．

- 機体と同じ計算で，曲がる形と前後のオフセットを出す．
- スリップ角のモデルで，曲がった後に機体がどれだけずれるかを出す．
- 実機の SLALOM の試験のログを重ねて，スリップの係数 K，C をログに合わせる．
- ずれを打ち消す調整分(`*_PRE_ADJ_MM`，`*_POST_ADJ_MM`)を，`params.h` に貼れる形で出す．

小回りの調整分は，今はファームウェアが同じモデルを持っていて，選んだ速さで自分で計算します(`Slalom_SmallTurnOffsets`．ソフトウェアの記事の 5.5)．
そのため turn_sim の今の主な役目は，**K と C をログに合わせること**と，大回り(調整分を手で決める)の形と柱との距離を確かめることです．

### 4.2 ファイル

MATLAB 版(`tools/matlab/turn_sim.m` と `+yc/`)が主です．同じ計算の Python 版(`tools/turn_sim.py`．tkinter の画面)もあります．
`tools/turn_sim_classic2.py` は古い pygame の版で，フォントの場所が作った人の PC に決め打ちされています(今は使っていない)．

| ファイル | 中身 | ファームウェアのどれと同じ計算か |
|---|---|---|
| `+yc/read_params.m` | `params.h` の `#define` を読んで構造体にする | `params.h` |
| `+yc/turn_params_from_h.m` | 旋回の種類ごとに v，ω，α，調整分を取り出す | — |
| `+yc/turn_kinds.m` | 旋回の種類(小回り 90°，大回り 90°，大回り 180°)の入口・出口・出る向き・柱の並び | — |
| `+yc/profile_start.m`，`profile_step.m` | 台形のプロファイル(減速度を毎回計算し直し，上限は 1.5 倍) | `VelocityProfile_Start`，`VelocityProfile_Step` |
| `+yc/slalom_shape.m` | 角速度の台形を 1ms ずつ積分して，曲がる間の前・横の進みと時間を出す | `Slalom_ComputeShape` |
| `+yc/turn_offsets.m` | 前後のオフセット．大回り 180° は横がちょうど1区画になる ω を二分法(30 回)で求める | `Slalom_Turn90Offsets`，`Slalom_SolveOmegaForSide` |
| `+yc/simulate_turn.m` | スリップ角を入れて，入口 → 前のオフセット → 旋回 → 後ろのオフセット → 延長の直進 を 1ms ずつ進める | `Slalom_SlipError90` |
| `+yc/exit_errors.m` | 出口のずれ(前後，横，進む向き) | `Slalom_SlipError90` の戻り値 |
| `+yc/min_pillar_distance.m`，`pillars_near.m` | 機体の中心の軌道と，柱(12mm 角)の縁との一番近い距離 | — |
| `+yc/TurnLog.m` | SLALOM の試験のログ1本を「左に曲がった形」にそろえて持つ | — |
| `+yc/reconstruct_path.m` | ログの `dist` と `angle`(車輪とジャイロ)から軌道を作る | — |
| `+yc/fit_slip.m` | K，C(と共通の横のずれ b)をログに合わせる | — |
| `+yc/estimate_side_slope.m` | 横の壁センサーの傾き [AD/mm] を探索のログから見積もる | — |

計算は 1ms 刻みで，機体の台形と同じ式(同じ順番)なので，オフセットはファームウェアの値と一致します(2026-10-08 に，PC の gcc で機体の `slalom.c` を動かした値と MATLAB の値が一致することを確かめた記録がある)．

### 4.3 スリップ角のモデル

```
進む向き = 機体の向き θ − β
dβ/dt = (K × v[m/s] × ω[rad/s] − β) / C        (C = 0 なら β = K v ω)
```

- β は外(曲がる中心の反対)へずれる向きを + とします．
- K v ω は横加速度 v ω に比例します．「横加速度が大きいほどタイヤが横に滑る角度が大きく，それに時定数 C で追いつく」というモデルです(2026-10-08 にユーザーが決めた形)．
- 機体の向き θ は，指令どおりに回るとします(ジャイロで向きを制御しているため)．滑るのは「進む向き」だけです．
- 1ms ごとの更新は，1次遅れを厳密に離散化した `β ← β + (1 − e^(−h/C))(目標 − β)` です．ファームウェアの `SlipTick`(`logic/control/slalom.c`)も同じ式です．

```matlab
% +yc/simulate_turn.m(左に曲がるとして計算する．右は x を反転して描く)
function tick(om, phase, h)
    target = K * (v * 1e-3) * deg2rad(om);
    if C <= 0.0
        beta = target;
    else
        beta = beta + (1.0 - exp(-h / C)) * (target - beta);
    end
    th = th + om * h;
    a = deg2rad(th) - beta;
    x = x + v * h * cos(a);
    y = y + v * h * sin(a);
    ...
end
```

直進(`straight`)は，端の誤差が出ないよう，最後の1歩だけ残りの距離の分の時間で進めます．

### 4.4 出口のずれと調整分

`exit_errors` は，後ろのオフセットを走り終えた点での，出口の目標の点からのずれを出します．

| 値 | 意味 |
|---|---|
| `along` | 出る向きの前後のずれ(+ で行き過ぎ) |
| `lat_post` | 後ろのオフセットの後の横のずれ(+ で外) |
| `lat_final` | 延長の直進(既定 180mm)の後の横のずれ．β が収まった後の値 |
| `travel_err` | 進む向きのずれ(機体の向きは指令どおりなので，β の残り) |

ずれを打ち消す調整分は，3回くり返して求めます(GUI の `suggest_adj`)．

```
d_pre  = −lat_final     前のオフセットを伸ばすと，出口の線が外へずれる → 外へずれる分だけ早く曲がり始める
d_post = −along         後ろのオフセットを伸ばすと，出口が先へ進む
```

ファームウェアの `Slalom_SmallTurnOffsets` は，同じくり返しを機体の中でして，さらに「スリップ以外の遅れ」(`SLALOM_EXTRA_LAG_MM` 7.5mm)を後ろに足します．
速さごとの値(300〜900mm/s)は，ソフトウェアの記事の 5.5 の表にあります(PC の gcc で機体の `slalom.c` を動かして求めた)．例えば 500mm/s では，前の調整分 −6.00mm・後ろ +12.40mm です．

- 調整の前の形(前 約 12mm・後ろ 約 11mm)は速さによらずほぼ同じです(ω を速さに比例，角加速度を速さの2乗に比例させるため)．
- 前の調整分は β ∝ v ω ∝ v² で急に大きくなり，800mm/s から前のオフセットが負(境界の真ん中より手前で曲がり始める)になります．
  探索・最短走行で選べる小回りは 700mm/s までです．SLALOM の試験は 900mm/s まで選べ，オフセットが負になると UART に `WARNING: negative offset` を出します(試験では手前の直進が長いので，そのまま早く曲がり始める)．

### 4.5 実機のログを重ねる(`TurnLog`)

使うログは SLALOM の試験(`logs/slalom/s90r_*.bin`，`s90l_*.bin` など)です．尻当ての後に区画の真ん中から走り出し，1回曲がって，出口の通路をまっすぐ進んで止まります．
曲がった後の通路の両側に壁がある所で取るのが前提です(調整の手順は `development_log.md` 6.6)．

- 右に曲がったログは左右を反転して，「左に曲がった形」にそろえます(`angle` に符号 s を掛け，内・外のセンサーを入れ替える)．
- 軌道は車輪の距離 `dist` とジャイロの向き `angle` から作ります(`reconstruct_path`)．**車輪とジャイロだけで作るので，横滑りは見えません**．
- 横の壁センサーで見た「出口の通路の真ん中からのずれ」(`sensor_lateral`)は，外の壁の `(ad_out − REF_out)/傾き` と，内の壁の `−(ad_in − REF_in)/傾き` の平均です．しきい値より小さい(壁が見えない)側は使いません．
- **滑りで横にずれた量 = 壁センサーで見たずれ − 車輪とジャイロの軌道のずれ** とします．車輪とジャイロに見えない分(= 滑り)だけが残る，という考え方です．

```matlab
% +yc/TurnLog.m
function lat = sensor_lateral(obj, idx, slope)
    lat_out = (obj.ad_out(idx) - obj.ref_out) / slope;   % 外の壁に近いほど大きい
    lat_in = -(obj.ad_in(idx) - obj.ref_in) / slope;     % 内の壁に近いほど小さい
    a = lat_out; a(obj.ad_out(idx) <= obj.th_out) = NaN;
    b = lat_in;  b(obj.ad_in(idx) <= obj.th_in) = NaN;
    lat = mean([a(:), b(:)], 2, 'omitnan');  % 両方 NaN なら NaN
end
```

### 4.6 K と C をログに合わせる(`fit_slip`)

```
測った横のずれ ≈ スリップのモデルの横のずれ(K, C) + b × s        s = +1(左に曲がった)/ −1(右)
```

- **b** は「どちらに曲がっても同じ側へずれて見える分」(`WALL_REF` の誤差，置き方など)です．外は左に曲がると右，右に曲がると左なので，同じ側へのずれは s の符号で入ります．右と左の両方のログがあれば，K と b を分けられます．
- **スリップのモデルの横のずれ**(`slip_model`)は，ログの実測の v と ω で β を進め，「スリップがあるときとないときの1歩ごとの進み方の差」の横の成分を足し上げて作ります．
  β は K に比例するので，K の候補の全部を行列で一度に計算します．
- **探し方**: 格子(K は 0〜0.03 の 151 点，C は 0 と 0.002〜0.2 の 100 点)で一番よい所を探し，そこから `fminsearch` で K と |C| を詰めます(Optimization Toolbox は使わない)．b は各 (K, C) で最小二乗の閉じた式で決めます．
- 結果には「スリップなし(b だけ)」の残差も出し，スリップを入れた効果が分かるようにしています．格子の端に張り付いた，K が負，片方の向きのログだけ(b と K を分けられない)のときは注意を出します．

**横のセンサーの傾き**(AD/mm)は，K の大きさを直接左右します(傾きを半分に見積もれば，測った横のずれは2倍になる)．`estimate_side_slope` は探索のログから見積もります．

- 直進(`omega_ref` がほぼ 0，`target` > 200)の区間ごとに，車輪とジャイロで求めた横の動き(`dist` の増え × sin(`angle` − 壁の軸))と，L / R の値を直線で回帰する．
- 壁が見えている(しきい値より大きい)点が 20 以上，横の動きの幅が 3mm 以上，相関が 0.6 以上で向きが正しい(左へ動くと L が増え R が減る)区間だけを使う．
- 傾きの絶対値の中央値を返す．日記の見積もりは約 7.8 AD/mm です．

この傾きには幅があります．plant_sim の壁センサーのモデル(5.9)では，横に 1mm 寄ると約 4.5 AD 変わります．どちらが正しいかは分かっていません(未確認)．

### 4.7 GUI の使い方

```matlab
cd tools/matlab
turn_sim                                                    % 空で起動
turn_sim({'logs/slalom/s90r_0001.bin', 'logs/slalom/s90l_0001.bin'})   % ログを開いた状態で起動
```

| 部分 | 中身 |
|---|---|
| 旋回 | 種類，向き，並進の速さ，最高角速度，角加速度，PRE/POST_ADJ，K，C，機体の幅，出口の直進．「params.h から読む」で今の値を入れる |
| 実機のログ | 開く・外す，横センサーの傾き，「傾きを探索のログから見積もる」，b も合わせるか，`fminsearch` で詰めるか，「K と C をログに合わせる」 |
| 結果 | 横加速度の最大，機体と同じ前後のオフセット，曲がる時間・道のり，β の最大，出口のずれ，柱との距離(幅の半分を引いた余裕と「← 当たる」)，ずれを消す調整分(`params.h` の行．コピーのボタン)，合わせた結果 |
| 図 | 上: 軌道(スリップなしの点線，旋回，出口の目標，ログの車輪 + ジャイロの軌道と，壁センサーで見た位置の点)．下: 曲がった後の横のずれ |

柱との距離は「機体の中心の軌道」と柱の縁の距離から機体の幅の半分を引いた目安で，機体の角の出っ張りは見ていません．

---

## 5. プラントモデルの作り方(ログから式へ)

この章は，yuho の「機体の動き方のモデル」(プラントモデル)を，**どのログのどの部分から何を読み取り，どう原因を切り分け，どう式に組み立てたか**を，順を追って書きます．

yuho には2つのプラントモデルがあります．

| | (A) 制御が思っている機体 | (B) plant_sim の本当の機体 |
|---|---|---|
| どこにあるか | `params.h`(FF の係数，寸法，スラロームのずれのモデル) | plant_sim の `PlantParams`(`plant.c`)と壁センサーのモデル(`sensor_model.c`) |
| 何に使うか | FF で先に電圧を出す，曲がり始めの位置を直す | ファームウェアをそのまま動かす相手(実機の代わり) |
| 作った時期 | 2026-10-03〜10-09 | 2026-10-09〜10-11 |
| 詳しい記録 | `development_log.md` 5章・12章，`docs/plant_model.md` | 設計の記録 `docs/plant_sim_design.md` の記録 6・10・13・20〜22 |

(B) は (A) から始まり，(A) で表せない所をログから足していきました．
この章の数字のうち「(この記事のために計算)」と書いたものは，2026-10-12 に残っているログから計算し直したものです．それ以外は開発日記・設計の記録の数字です．

### 5.1 作った順番

| 日付 | 作ったもの | 使ったログ | 主な道具 |
|---|---|---|---|
| 10-03 | 車輪の FF の式(摩擦・速さ・加速) | 床の上の定常走行と台形(±2000mm/s²) | 2点の直線，加速と減速の平均，I 項 |
| 10-06 | トレッド(実効値)，超信地旋回の摩擦 | PIVOT の試験(`logs/pivot/turn90_*`) | 比，I 項の2点の補間 |
| 10-07 | タイヤの直径(実効値)，加速の項の見直し，右の摩擦，P のゲイン | 直進 1080mm(`logs/straight/trapezoid_*`)，VEL_PID のステップ(`logs/vel_pid/step_*`) | 比，I 項 |
| 10-08 | 旋回のずれ(前後 a・外 l)，スリップの K，スリップ以外の遅れ | 探索・最短走行(search_0008〜0013，fast_0004〜0017)のイベント | 7 個の未知数の最小二乗，turn_sim |
| 10-09 | スリップ以外の遅れを「一定」に | 長い走行の段1(search_0023〜0030) | 逆算 |
| 10-09 | (B) 壁センサーの形と係数 | `logs/sensor/wall_0001〜0003`，`logs/search/spin_0001` | 光線の幾何 + 非線形最小二乗 |
| 10-10 | 回転の加速度の FF を 1.5 倍 | search_0018 → search_0026_dup1 | 曲がりの平均の応答 |
| 10-10 | (B) 実機と並べて比べる | 全面探索 search_0030〜0032 | 同じ迷路・同じ設定でシミュ |
| 10-10 | (B) 回転の2慣性系・ばらつき，壁センサーの合わせ直し | search_0030・0031，search_0020〜0032 | 閉ループのままの Nelder-Mead |
| 10-11 | (B) 横のずれのばらつき・壁との当たり | search_0030〜0032 の当たった所 | 分布を比べて選ぶ |

### 5.2 共通のやり方

**ログの列**: 探索・最短走行のログは 5ms ごとの 34 列です(ソフトウェアの記事の 10.2)．モデル作りでよく使う列とイベントは次のとおりです．

| 列・イベント | 中身 | 何に使ったか |
|---|---|---|
| `target`，`target_acc` | 並進の目標の速さ・加速度 | 巡航・加速・減速の区間を分ける |
| `vl`，`vr`，`vl_ref`，`vr_ref` | 車輪の速さとその目標 | 車輪のモデル |
| `pwm_l`，`pwm_r`，`vbat` | PWM と電池の電圧(かけた電圧 = \|pwm\| ÷ 4199 × vbat) | FF の係数 |
| `ff_l`，`ff_r`，`i_l`，`i_r` | FF の電圧，PI の積分項 [V] | **I 項を目盛りにして FF を直す** |
| `omega_ref`，`gyro_z`，`angle_ref`，`angle` | 回転の目標とジャイロ | 回転の応答，トレッド |
| `dist`，`pos_ref` | 進んだ距離(車輪)と目標の距離 | 前後のずれ |
| `ad_l`，`ad_fl`，`ad_fr`，`ad_r` | 壁センサー | 横のずれ，壁センサーのモデル |
| `EDGE_CORR`(13) | 壁切れ補正．`corr`，`expected`(起きるはずだった目標の距離)，`edge_pos`(起きた目標の距離) | 前後のずれ |
| `FRONT_TRIG`(14) | 前壁補正．`diff`(距離で決めた位置からのずれ)，`sum`(FL+FR)，`by_sensor` | 前後のずれ |
| `STEP_INFO`(41) | 境界で壁を読んだときの `l`，`fl`，`fr`，`r` | 横のずれ，壁センサー |
| `SENSOR_SPIN`(52) | 区画の真ん中で回った(区画，回る前の向き，その区画の壁，段階) | 壁センサーのモデル |
| `MAP_CELLS`(45) | 機体の壁の地図 | 実機と同じ迷路を作る |

**流れ**: どの要素も，次の順で作りました．

1. **気づく**: ログで「目標どおりでない所」を見つける(I 項が 0 にならない，補正がいつも同じ向きに出る，など)．
2. **区間を選ぶ**: モデルが成り立つ所だけを使う(巡航・加速・曲がり始め，など)．成り立たない所(尻当てで壁に押し付けている間，など)を混ぜると，係数がおかしくなります(システム同定の演習では，ログ全部を使うと GAIN が負になった)．
3. **原因を切り分ける**: 条件(速さ・加速度・回る向き・迷路・日)を変えたログで，ずれがどう変わるかを見ます．速さによらなければ換算のずれ，加速度に比例すれば慣性，日で段になって変われば機体が変わった，と読みます．
4. **式にする**: 物理(モーターの式，運動学，1次遅れ)から形を決め，係数をログから決めます．
5. **合わせに使っていないログで確かめる**: 直した後のログで，ずれが 0 の周りに来るかを見ます．

**I 項を目盛りにする**: yuho の FF は**目標だけ**から計算します(2自由度制御)．そのため，FF が合っていれば定常の I 項は 0 になり，合っていなければ「足りない分」が I 項に溜まります．
FF に実測の速さを混ぜると，I 項に「FF が実測を追いかけた分」が混ざって読めなくなります．I 項を FF の誤差の目盛りとして読めるのは，この作りのおかげです．

### 5.3 車輪のモデル: FF の式(10-03〜10-07)

#### 形: モーターの式から

DC モーターの電気の式 `V = R i + Ke ω_m`(コイルの遅れは 1ms よりずっと短いので無視)と，機械の式 `Kt i = J dω_m/dt + b ω_m + τc sign(ω_m)` に，
ギア比 n = 42/13，タイヤの半径 r，機体の重さ m(左右で半分ずつ)を入れて i を消すと，車輪1つあたり次の形になります(`docs/system_identification_study.md` 2章)．

```
V = (R/Kt)[J_m (n/r) + (m/2)(r/n)] · a   +   (n/r)[Ke + R b/Kt] · v   +   (R/Kt) τc · sign(v)
    └──────────── ACC ────────────┘         └──────── GAIN ───────┘        └──── FRIC ────┘
```

yuho の FF の式 `電圧 = FRIC × sign(v*) + GAIN × v* + ACC × a*` は，この式そのものです(v*，a* は目標)．
v について書き直すと `(ACC/GAIN) dv/dt + v = (1/GAIN)(電圧 − FRIC sign(v))` で，「不感帯つきの1次遅れ」と同じ形です(左の時定数 ACC/GAIN = 0.37 秒，右 0.55 秒．計算)．
係数はモーターのデータシートからではなく，ログから直接決めました．

#### FRIC と GAIN: 2つの速さの定常走行

床の上で一定の速さで走らせ，巡航の区間の電圧を 200mm/s と 300mm/s で測り，直線 `電圧 = FRIC + GAIN × 速さ` を引きました(`params.h` のコメント)．

| | 200mm/s | 300mm/s | GAIN = 差 ÷ 100 | FRIC |
|---|---|---|---|---|
| 左 | 0.47V | 0.55V | 0.00075 V/(mm/s) | 0.32V |
| 右 | 0.51V | 0.56V | 0.00050 V/(mm/s) | 0.41V |

左は，表の2点そのままなら GAIN は 0.0008 ですが，決めた値(FRIC 0.32V，GAIN 0.00075)は 200mm/s で 0.47V，300mm/s で 0.545V を通ります(300mm/s の 0.55V は丸めた値と読めます．記録はない)．

残っているログで確かめると(この記事のために計算)，左は `logs/vel_pid/step_20261003_192324.csv` の 200mm/s のステップの後半(250 行)で 0.472V，
`logs/straight/trapezoid_20261003_193347.csv`・`193630.csv` の 300mm/s の巡航(412 行)で 0.547V・0.550V で，表の値と合います．
右の 300mm/s は 0.530〜0.589V(平均すると 0.56V)ですが，右の 0.51V @200mm/s に当たるログは見つかりませんでした(同じ日の 200mm/s のステップは 0.466〜0.577V)．どのログから読んだかは記録にありません．

#### ACC: 加速と減速の平均で摩擦を消す

台形(±2000mm/s²)の加速中と減速中の電圧から，摩擦と速さの分を引いて加速度で割り，**加速と減速で平均**しました．

```
加速中:  ACC⁺ = (V⁺ − FRIC − GAIN v) / a
減速中:  ACC⁻ = (V⁻ − FRIC − GAIN v) / (−a)
```

FRIC の見積もりに誤差 δ があると，加速中の値は −δ/a，減速中の値は +δ/a だけずれます(速さが正の間は，摩擦は加速でも減速でも同じ向きにかかるため)．平均するとこの誤差が消えます．
こうして ACC = 0.00025 V/(mm/s²) にしました．

残っている台形のログで同じ計算をすると(この記事のために計算．FRIC，GAIN は上の値)，`trapezoid_20261003_193347` で左 0.000207・右 0.000198，`193630` で 0.000263・0.000259 になり，0.00025 の近くです．
1本の中で加速中と減速中の値はかなり違い(例: 左 0.000252 と 0.000163)，1本だけでは決まりにくいことも分かります．

#### I 項で確かめる: FF を入れる前と後

同じ日の台形のログ3本を，区間ごとの I 項の平均で並べると，FF を直す前と後がそのまま見えます(この記事のために計算．巡航は目標の 90% 以上で加速度 0 の 412 行，加速・減速は各 37〜38 行)．

| ログ(10-03) | その時の FF(巡航 300mm/s / 加速中 / 減速中) | 加速中の I 項(左/右) | 巡航の I 項 | 減速中の I 項 |
|---|---|---|---|---|
| `trapezoid_20261003_193347` | 0.66/0.84V，0.33/0.43V，0.33/0.43V(加速の項なし) | +0.13 / +0.13V | −0.06 / −0.22V | −0.16 / −0.31V |
| `trapezoid_20261003_193630` | 同上 | +0.13 / +0.11V | −0.06 / −0.17V | −0.19 / −0.34V |
| `trapezoid_20261003_194005` | 0.545/0.560V，0.93/0.99V，−0.07/−0.01V(今の FRIC・GAIN と ACC 0.00025) | +0.02 / 0.00V | 0.00 / 0.00V | −0.04 / −0.01V |

- 上の2本は，加速中の FF と減速中の FF が同じ(加速の項がない)ので，加速中は I 項が正(足りない)，減速中は負(多すぎ)に溜まっています．巡航の I 項が負なのは，その時の FRIC と GAIN が大きすぎた(300mm/s で 0.66/0.84V を出していたが，要るのは 0.55/0.56V)ためです．
- 3本目は FF の加速中と減速中の差がちょうど 1.0V(= 2 × ACC × 2000)になり，I 項はどの区間でも 0 の近くです．

#### I 項で詰める(10-07)

この後も「I 項を見て FF を直す」をくり返しました(日記 5.11〜5.13)．

| 読み取ったこと(ログ) | 切り分け | 直したこと |
|---|---|---|
| 直進3回で，巡航中の右の I 項が +0.30 / +0.18 / +0.15V と正のまま | 速さによらず正 → 摩擦の分が足りない | FRIC_R 0.41 → 0.53V |
| 加速度を 2000 / 3000 / 4000mm/s² にしたログで，加速中の I 項が 0.03 / 0.05 / 0.09V | 加速度に比例して正 → ACC が足りない(4000 で約 10%) | ACC 0.00025 → 0.000275(4000 で 0.1V 増える．計算) |
| 右の車軸のねじを締め直したら，巡航中の右の I 項が −0.37V | 機械の摩擦が減った(モーターの性質ではない) | FRIC_R 0.53 → 0.16V(= 0.53 − 0.37) |
| VEL_PID のステップで，立ち上がりの間に I 項が 0.19V 溜まり，20% 行き過ぎて 0.3 秒かけて戻った | FF ではなく，立ち上がりを I が受け持っていた | `VELOCITY_KP` 0.0094 → 0.015(行き過ぎ 12%) |

この時点で，直進 300mm/s で位置のずれ ±0.3mm，向きのずれ 0.4° 以内になりました．

#### 残っていること

- 減速中は左だけ I 項が負(多すぎ)の傾向がある．加速と減速で ACC を分けるかは決めていない．
- GAIN は 200 / 300mm/s の2点で決めたので，速い所は外挿です．同定の演習(`docs/system_identification_study.md` 演習3)では，600mm/s の巡航で GAIN が大きすぎるように見えました(未確認)．
- 左の電圧は左右の車輪の加速にほぼ同じ係数(0.000131，0.000142)で効きます(機体の重さを左右で分け合うため．同じ演習)．車輪ごとより「並進と回転」に分けたモデルの方が合う(R² 0.58 → 0.75)ことが分かり，plant_sim の回転のモデル(5.11)はこの分け方を使っています．

### 5.4 寸法: トレッドとタイヤの直径(10-06，10-07)

運動学 `v = (v_L + v_R)/2，ω = (v_R − v_L)/トレッド` の寸法は，ノギスで測った値ではなく，**走りに合わせた実効値**です．

#### トレッド: 超信地旋回のジャイロとの比

- **ログ**: PIVOT の試験(その場で 90° 回る．`logs/pivot/turn90_*.csv`)．列は `omega_ref`，`gyro_z`，`vl`，`vr`．
- **区間**: 角速度の目標が一定の所．
- **読み取ったこと**: ジャイロの角速度が，車輪から計算した (vr − vl)/57.90(設計のトレッド)の **0.912 倍**しかなかった．
  この記事のために `turn90_20261006_174103.csv` で，`omega_ref` が最大(180°/s)の 95% 以上の 204 行で比の中央値を取ると 0.913 でした(車輪の速さは約 99mm/s)．
- **切り分け**: 比が一定 → タイヤの接地点が設計の位置と違う・横にこする，などをまとめた「実効のトレッド」が長いと読んだ．
- **式と値**: トレッド = 57.90 / 0.912 = 63.50mm．次のログ2本で比は 0.995 / 1.000 になりました．

#### タイヤの直径: 速さを変えた直進

- **ログ**: 直進 1080mm を 300mm/s と 800mm/s で走らせた(`logs/straight/trapezoid_*`)．止まった位置を測る．
- **読み取ったこと**: どちらの速さでも，ログの距離より約 2%(21〜22mm)行き過ぎた．
- **切り分け**: **行き過ぎが速さによらない**．タイヤが滑るなら，速い・加速が大きいほど増えるはず．そうでないので「滑り」ではなく「パルス → 距離の換算(直径)のずれ」と判断しました．
- **式と値**: 直径 = 23.35 × 1102 / 1080.8 = 23.81mm(ノギスでは 23.35mm．`params.h` のコメント)．
- **つながり**: 直径を 2% 大きくすると，車輪の速さも 2% 大きく出ます．ジャイロとの関係(上のトレッドの比)を保つため，トレッドも同じ割合で 63.50 × 23.81 / 23.35 = 64.75mm にしました．
- **確かめ**: 次のログで，止まった位置は目で見てほぼぴったりになりました．

実効値には，タイヤの接地点のずれ，タイヤの潰れ，横滑りなどがまとめて入ります．plant_sim の回転のモデル(5.11)では，止まっているときの「機体の回り方 ÷ 車輪の回り方」が 0.981 と 1 に近く求まり，超信地旋回(ゆっくり)でトレッドを決めたことと合っています．

### 5.5 超信地旋回の摩擦(10-06〜10-07)

- **ログ**: PIVOT の試験(車輪の速さ 約 100mm/s)．かけた電圧(|pwm| ÷ 4199 × vbat)と，直進用の式 FRIC + GAIN × |v| を比べる．
- **読み取ったこと**: かけた電圧が直進用の式より 0.75〜0.84V 大きかった．角速度の補正(外側のループ)が最大 133°/s まで働き，車輪の速さは目標の 0.79〜0.88 倍だった．
- **切り分け**: 直進にはなく，その場で回るときだけ足りない → タイヤが横にこすれる摩擦．
- **式**: 直進の目標が 0 で回転の目標があるときだけ，各車輪が回る向きに定数の電圧を足す(`control_loop.c`)．
- **値の決め方(I 項の2点の補間)**:
  1. まず左右とも 0.80V．右の I 項はほぼ 0 だったが，左は −0.25V 前後(多すぎ)で，目標の 1.15 倍ほど速く回っていた．
  2. 左を 0.65V にすると I 項の符号が逆になった(少なすぎ)．
  3. 0.80V と 0.65V のときの I 項を直線で結び，I 項が 0 になる 0.70V にした(割線法と同じ)．
  4. 位置の制御を入れて直進の FRIC_R を上げた後，回る向きと逆の I 項(左 0.13V，右 0.11V)が出たので下げ，さらに右回りだけ足りなくなったので，回る向きでも分けて2回のログから同じ補間で決めた．
- **今の値**: 左回り 左 0.57V・右 0.69V，右回り 左 0.64V・右 0.76V．
- **結果**: 角速度の補正の最大 133 → 約 60°/s，車輪の速さの目標に対する比 0.79〜0.88 → 0.93〜1.05．
- **残っていること**: 約 100mm/s のログだけで決めたので，速さに比例するのか一定なのかは分からない．右回りはいつも左回りの後に回しているので，順番の影響が混ざっているかもしれない．
- **plant_sim では**: 同じ値を「本当の機体」にも入れ，並進と回転が混ざっているときは回る成分の割合 |rot|/(|v| + |rot|) を掛けて足しています(この減らし方は仮定)．

### 5.6 回転の加速度: FF を 1.5 倍に(10-10)

- **ログ**: 探索 search_0018(スラローム 600mm/s，角速度 540°/s，角加速度 11520°/s²)．列は `omega_ref`，`gyro_z`，`angle_ref`，`angle`．
- **区間**: スラロームごとに，回る速さを上げる間(角加速)と下げる間(角減速)．
- **読み取ったこと**: 回る速さを上げる間は実際が目標より 40〜65°/s 遅れて向きが約 3° 遅れ，下げる間は 50〜120°/s 速いまま残って，最後に約 2.3° 行き過ぎていた．回る速さを変えるたびに，遅れてついていく．
- **原因の見立て**: FF の加速の項は，並進の加速度と回転の加速度に同じ係数(`VELOCITY_FF_ACC_L/R`)を掛けていた．回転は機体の慣性の分だけ多く要るはず(並進の重さと同じとは限らない)．
- **式**: 回転の加速度の分だけ `ANGULAR_FF_ACC_SCALE` 倍にする．

```c
// app/control_loop.c
RobotVelocity target_robot_acc = {
    .linear_mm_s = s_target_acc,
    // 回転は直進より回しにくい(機体の慣性)ので、回転の加速度の FF だけ ANGULAR_FF_ACC_SCALE 倍にする
    .angular_rad_s = s_target_alpha_dps2 * DEG_TO_RAD * ANGULAR_FF_ACC_SCALE,
};
WheelVelocity target_wheel_acc = Kinematics_RobotToWheel(target_robot_acc);
...
float ff_l = VELOCITY_FF_FRIC_L * SignOf(target_wheel_ff.left_mm_s)
           + VELOCITY_FF_GAIN_L * target_wheel_ff.left_mm_s
           + VELOCITY_FF_ACC_L  * target_wheel_acc.left_mm_s;
```

- **1回目の確かめで分かったこと**(search_0020_dup1〜0025_dup1): 結果より先に **FF の列そのもの**を見ました．回り始めに足される FF の増え分が，変える前(search_0018)の 1.56 / 1.64V と今回(search_0024)の 1.58 / 1.65V でほぼ同じ(1.5 倍なら 2.3〜2.5V になるはず)．
  → 走りの結果を比べる前に，**書き込んだビルドに変更が入っていなかった**と切り分けられました．
- **同じログで見えたこと**: 回り始めに，左右の車輪の差から計算した回る速さは目標どおり(394°/s，目標 392°/s)なのに，ジャイロは 333°/s．回っている途中(一定)の比は約 0.97．
  車輪は目標に合っているのに機体が遅れている → タイヤの横の滑り・たわみ．これが plant_sim の2慣性系(5.11)の出発点になりました．
- **2回目の確かめ**(search_0026_dup1．変更の入ったビルド): FF の増え分 1.88 → 2.77V(1.47 倍．計算)．スラローム 600 で search_0018 と比べて，回る速さを上げる間のジャイロの遅れ 46 → 11°/s，下げる間 −74 → −8°/s，曲がり終わりに残る回る速さ 42 → −12°/s，曲がった後の向きの行き過ぎ 平均 3.1 → 2.0°(最大 5.4 → 3.8°)．
- **別の道からの確かめ**: plant_sim の回転のモデルを全面探索のログに合わせると(5.11)，「回転の重さ ÷ 並進の重さ」s = 1.587 になりました．ファームウェアの 1.5 とは別の方法で求めた値で，ほぼ同じです．

### 5.7 旋回のずれ: スリップとスリップ以外の遅れ(10-08〜10-09)

車輪のモデルが合ってきた後，「スラロームの後に機体がずれる」ことが問題になりました．車輪とジャイロでは測れないずれなので，**壁センサーと補正のイベント**から調べました．

#### (1) 気づく

- **ログ**: search_0008，fast_0004〜0006(10-08．5×7 の試しの迷路)．イベント `EDGE_CORR`(壁切れ補正)と `FRONT_TRIG`(前壁補正)．
- **読み取ったこと**:
  - 最短走行で，スラロームの後の最初の壁切れ補正が毎回 +7.6mm(探索では +5.2mm)．同じ直線のその後の壁切れは 0〜−1.6mm にそろう(区画の長さは合っている)．
  - 小回り5回の後の壁切れでは +18.8 / +20(上限)/ +18.0mm．1回あたり約 4mm，目標より実際の機体が後ろにいる．
  - 探索の `FRONT_TRIG` の diff は +1.3〜+15.3mm で，マイナス(手前)が1つもない．
- **切り分け**: 前壁補正がいつも遅いのは，物理ではなくソフトの遅れでした．diff が小さい回でも FL+FR は調べ始めた時にもう閾値を超えていて，境界での経路計算(27〜28ms，500mm/s で約 14mm)の間に曲がり始めの位置を過ぎていた．
  → 先に経路計算を速くし(打ち切り，バケツのキュー，`-O2`．ソフトウェアの記事の 5.8)，それから物理のずれを調べました．

#### (2) 偏りが混ざる失敗: 閾値 400 → 420 → 400

- search_0009 / 0010 の `FRONT_TRIG` 70 回を，「位置を直してから(壁切れ補正か尻当ての後)何回曲がったか」で分けました．
- 曲がっていない回(14 回)の diff の中央値は −4mm．FL+FR は 1mm 近づくごとに約 4.5 増えるので，正しい位置で見える値は 400 + 4 × 4.5 ≒ 420 と見積もり，閾値を 420 にしました．
- ところが，後で下の (3) のモデルで全部を一緒に合わせると，その −4mm の大部分は**壁切れ補正の偏り**(+4.1mm．壁切れ補正の後は機体が 4mm 前にいる)で説明でき，閾値 400 の偏りは +0.9mm でほぼ合っていました(420 では +3.5mm)．→ 400 に戻しました．
- 教訓: 補正どうしの偏りは混ざります．1つの補正だけを見て合わせると，別の補正の偏りを取り込んでしまいます．

#### (3) 一緒に合わせるモデル(最小二乗)

小回り1回で，機体は出口の向きに前後 a，外へ l ずれる(右と左で別)とします．向きを変えるたびに，それまでのずれも一緒に回ります．
日記の説明を式に書くと次のようになります(記号と向きはこの記事で決めたもの．解析のスクリプトはリポジトリにない)．

```
状態(目標の位置から見た機体のずれ．今の進む向きで測る):  f = 前後(+ で前)，s = 横(+ で左)

右の小回り:  (f, s) → (−s + a_R,   f + l_R)        右に曲がると，外は左
左の小回り:  (f, s) → ( s + a_L,  −f − l_L)        左に曲がると，外は右

観測(ログのイベント):
  壁切れ補正  corr = b_edge − f      EDGE_CORR(edge_pos − expected)
  前壁補正    diff = b_th   − f      FRONT_TRIG(by_sensor = 1 の回)

ずれを直すもの:
  壁切れ補正の後             f ← b_edge
  前壁補正で曲がり始めたとき  f ← b_th
  壁の制御(壁のある直進)     s ← 0
  尻当て                     f ← 0，s ← 0
```

- 例: 尻当ての後 → 右の小回り → すぐ左の小回り → 壁切れ，なら，右の後に (a_R, l_R)，左の後に (l_R + a_L, −a_R − l_L) で，壁切れ補正は `b_edge − l_R − a_L` です．
  **右で外へずれた分が，左に曲がると前後のずれになります**．壁切れ補正がプラスにもマイナスにもなり，曲がる向きの並びで決まっていたのはこのためでした．
- どの観測も未知数 (a_R, a_L, l_R, l_L, b_edge, b_400, b_420) の1次式になるので，並べて最小二乗で解けます．補正が上限(±20mm)に張り付いた回は使いません．
- **結果**(それまでの探索・最短走行のログ全部，154 回．スラロームの多い迷路の search_0011，fast_0011〜0013 を含む):
  a = −8.8(右)/ −8.1(左)mm，l = +4.9 / +3.1mm(±1.1〜1.3)，壁切れの偏り +4.1mm，閾値 400 の偏り +0.9mm，閾値 420 の偏り +3.5mm．残差 4.5mm(RMS)．
- **迷路で分けると値が違う**: 古い迷路 a ≈ −6mm，l ≈ −2〜+1mm，新しい迷路 a ≈ −12mm，l ≈ +8mm．前後のずれと偏りの項が入れ替わりやすく(同じ観測を両方で説明できる)，大きさは決めきれませんでした．

#### (4) 横のずれを直接測る

- **ログ**: 探索の `STEP_INFO`(境界で壁を読んだときの l，r)．両側に壁のある区画だけ．
- **読み方**: まっすぐ来た後の値との差を，横のセンサーの傾き(約 7.8 AD/mm)で mm に直す．
- **結果**: 右スラロームの後は外へ +2〜+6mm，左スラロームの後は +5〜+6mm．(3) のモデルの l ≈ +4 と合いました．

#### (5) スリップだけでは足りない

turn_sim の `yc.simulate_turn`(4.3)で，スリップ角のモデルが出すずれと比べました．

- 外へ 4mm ずれるのは K ≈ 0.015 で，そのときの前後の遅れは約 3mm．
- 逆に前後の −6〜−12mm に K を合わせると，外へのずれが 7.5〜14mm と大きすぎる．

→ **外へのずれはスリップで説明できるが，前後の遅れにはスリップ以外の分(3〜9mm)がある**．候補は「曲がっている間に車輪が前後に滑り，車輪で測った距離が実際より長くなる」などですが，確かめていません(未確認)．

#### (6) 1回だけ曲がる迷路で確かめる

前後のずれと偏りが入れ替わりやすいので，ユーザーが「まっすぐ(壁切れあり)→ 1回だけ曲がる → 2区画以上まっすぐ(壁切れあり)」の迷路を組みました(search_0012，fast_0014)．

- 1回だけ曲がった後の最初の壁切れ(上限で切る前の `edge_pos − expected`): 探索 +13.1mm，最短走行 +25.4，+29.9mm．
- **切り分け 1**: 目標の距離と車輪の距離の差は，スラロームの前後でも 1mm 未満．位置の制御の遅れではない．
- **切り分け 2(見立てを取り消した)**: 同じ直線で左右の壁切れが続けて出た3組で，尻当ての後の2組は 右 − 左 = +4.0mm，曲がった後の1組は −9.5mm．ここから「横にずれると壁切れの位置が動く(横 1mm で 1.35mm)」と見立てましたが，全部のログ(200 回)で合わせると，その向きでは合わず(一番合うのは逆向きの 0.5mm)，見立ては取り消しました．
- **合わせ直し**(壁切れの偏りを左右別にし，上限で切る前の値を使う): 小回り1回で前後 −8〜−12mm，外へ +5〜+7mm(右左ほぼ同じ)，壁切れの偏り 右 +5.3〜+5.5mm・左 −0.5〜−1.8mm，閾値 400 の偏り −1.8〜+0.2mm．
- 外へ 6mm のスリップ(K ≈ 0.02)の前後の遅れは約 4.5mm なので，**残りの 5〜7mm がスリップ以外**です．

#### (7) 直して確かめる

- 入れたもの: 前のオフセット −6mm(外へ約 6mm ずれる分，早く曲がり始める)，後ろ +10mm(約 10mm 遅れる分，長く進む)，前壁補正の閾値 400 − 6 × 4.5 = 373(曲がり始めが 6mm 手前になる分)，壁切れの位置を左右別に(左 78mm，右 83mm)．
- **確かめ**(search_0013，fast_0015〜0017．同じ迷路の前後で比べた):

| | 直す前(fast_0014 + search_0012．23 回) | 直した後(fast_0017 + search_0013．22 回) |
|---|---|---|
| 壁切れ補正(上限で切る前)の RMS | 14.5mm | 5.0mm |
| 平均 | +10.6mm | +0.4mm |
| 上限に張り付いた回 | 4 | 0 |
| 1回だけ曲がった後の壁切れ | 最短 +25/+30mm，探索 +13mm | 最短 +7/+5mm，探索 0mm |

前壁補正は 15 回中 14 回がセンサーで決まり，FL+FR は 373〜379 でした．

#### (8) 速さによらない1つのモデルにする

最初は「選べる速さごとに調整値の組を持つ」案でしたが，ユーザーの指示で「モデルが正しければ同じモデルで使える」形にしました．

- スリップは機体の中で選んだ速さで計算する(`Slalom_SlipError90`．turn_sim の `simulate_turn` と同じ計算)．
- 500mm/s で「外へ 6mm・前後に 10mm 遅れ」を再現するように K を合わせると，C = 0.02 で **K = 0.0219**．前後の 10mm のうち，スリップが出す遅れでは足りない残りの **5.1mm** をスリップ以外の遅れとした(スリップの分は約 4.9mm．計算)．
- C は決まっていないので 0.02 にした(0〜0.05 で変えても，700mm/s までの調整値の違いは 1mm 以内．MATLAB で計算)．
- スリップ以外の遅れの形は分からないので，最初は「横加速度に比例(速さの2乗に比例)」と仮定した．

#### (9) スリップ以外の遅れは「一定」だった

- **ログ**: 長い走行のモードの段1(search_0023〜0030．直進 300mm/s にそろえ，スラロームの速さ 300〜600mm/s を 2 回ずつ，置き直さずに続けて走る)．
- **読み取ったこと**: その時のモデル(速さの2乗)で直した後に残った前後のずれ: 300 −7.0，400 −4.4，500 −1.6，600 +0.7mm．
- **逆算**: 要った遅れ = その時のモデルの遅れ − 残ったずれ(− は遅れ)．

| スラロームの速さ | その時のモデルの遅れ(5.1 × (v/500)²．計算) | 残ったずれ | 要った遅れ |
|---|---|---|---|
| 300mm/s | 1.8mm | −7.0mm | 8.8mm |
| 400mm/s | 3.3mm | −4.4mm | 7.7mm |
| 500mm/s | 5.1mm | −1.6mm | 6.7mm |
| 600mm/s | 7.3mm | +0.7mm | 6.6mm |

- **切り分け**: 要った遅れは速さによらずほぼ一定(7〜9mm)．別の探索でも 300 / 500 / 600mm/s で約 9 / 7.5 / 7mm．速さの2乗の仮定は合わない．
- **式と値**: `SLALOM_EXTRA_LAG_MM` = 7.5mm(一定)．後ろの調整は 300 / 400 / 500 / 600mm/s で +9.3 / +10.7 / +12.4 / +14.5mm になりました(4.4 の表)．

#### (10) 残っていること

| 項目 | 状態 |
|---|---|
| スリップ以外の遅れの原因 | 分かっていない．一定の 7.5mm として入れている |
| K | ログの取り方で 0.01〜0.027 の幅がある |
| C | 今のログでは決まらない．同定の演習5で誤差の地形を描くと，C が 0〜0.15 秒の範囲で誤差がほとんど変わらない平らな谷になっている(K 0.0185〜0.030，C 0〜0.145 秒が最良 + 0.1mm 以内) |
| 横のセンサーの傾き | 約 7.8 AD/mm は粗い見積もり．plant_sim の壁センサーのモデルでは約 4.5 AD/mm(4.6) |
| 一定の横のずれ | 速さによらない横のずれ(右 約 4mm，左 約 8mm)がありそう．モデルに入っていない |

### 5.8 plant_sim の出発点: 制御が思っている機体と同じ(設計の記録 6)

plant_sim の最初の「本当の機体」は，`params.h` の FF の式を逆に解いたものでした(5.3 の1次遅れの形)．

```
車輪 i:  ACC_i × dv_i/dt = 電圧_i − FRIC_i sign(v_i) − GAIN_i v_i      (止まっていて |電圧| ≤ FRIC なら動かない)
```

制御が思っている機体と本当の機体が同じなので，FF だけでほぼ目標どおりに走り，フィードバックはほとんど働きません．
ここから始めた理由は，**シミュと実機の違いを「物理の違い」だけにする**ためです．ファームウェアのコードはそのまま動かしているので，違いが出れば，それは本当の機体のモデルに足りない所です．

モデルを足すときは，足した値を「前の形」に戻すと前のシミュとバイト単位で同じログになることを確かめてから進めました(記録 21・22)．

### 5.9 壁センサーのモデル(記録 10，13，14，21，日記 10-11)

#### (1) 仮のモデル: 止めて測った3つの値から

- **ログ**: `logs/sensor/wall_0001〜0003`(止まった状態のログ)の平均．両横に壁(L 318，R 276)，壁なし(L 43，FL 13，FR 6，R 33)，前だけ壁(FL 240，FR 127)．
- **どこで測ったかの推定**: 記録はありませんでしたが，壁ありと壁なしの真ん中が今のしきい値とほぼ同じ((318 + 43)/2 = 180 = `WALL_TH_L`，(276 + 33)/2 ≈ 150 = `WALL_TH_R`)で，日記の「境界に止めて壁あり / なしを測り，真ん中にする」と合うので，「境界に止めて測った」と読みました(推定)．
- **形**: `AD = b + (A_ref − b)(d_ref/d)^n (cos φ/cos φ_ref)^m`(距離の累乗)．d は受光部から壁の面までの光線の長さ，φ は面の法線とのなす角です．
- **n の決め方**: 横のセンサーの傾き(約 7.8 AD/mm)から．L は機体の向きから 60° 外を向いているので，横に 1mm 寄ると光線は 1/sin60° = 1.155mm 縮み，dAD/dd = −7.8/1.155 = −6.75 AD/mm．
  モデルの微分 −n(A_ref − b)/d_ref に d_ref = 114.6mm を入れて，n = 6.75 × 114.6 / (312 − 43) ≈ 2.9．m = 1(拡散反射の形)は仮．

#### (2) 形が分かるログを取る: 区画の真ん中で回る

止めて測った3点では，距離と角度による変わり方が分かりません．そこでファームウェアのセッションに頼んで，壁センサーの形を取るためのモードを足してもらいました．

- `SENSOR_SPIN`: 区画の真ん中で左に 360°，右に 360° 回る(最高 45°/s)．置く所と壁の組み合わせは人が書き留める．
- `SEARCH_SPIN`: ふつうの探索で，初めて入った区画ごとに真ん中で同じように回る．`SENSOR_SPIN` イベント(区画，回る前の向き，**その区画の壁**，段階)が入るので，壁の組み合わせを人が書かなくてよい．
- 使ったログ: `logs/search/spin_0001.bin`(10-09．61,380 行，5ms ごと，約 307 秒)．17 区画で回り，回り終えた 16 区画を使った．機体が読んだ壁が正しいことはユーザーが log_viewer で確かめた．

#### (3) 光線で「その時の距離と角度」を求める

- 各時刻の機体の位置 = 区画の真ん中，向き = 回る前の向き(イベントの c)+ (`angle` − 回り始めの `angle`)．
- 光線の幾何は plant_sim の `world.c` と同じ(区画 180mm，壁の厚さ 12mm，柱 12mm 角)を Python で書いた．
- 分かっている壁は，回った 16 区画の4辺と外周だけです．**光線が分からない壁に先に当たる時刻は使いません**．
- 向きの対応(回る向き，0 の基準)は1区画で確かめました: (0,1)(両横に壁，北向き)で，L の光線が西の壁に正面から当たる角度(+29°)で L = 1028 になり，計算と合った．

#### (4) 読み取ったこと

1. **仮のモデル(d^−2.9)は近い所でまったく合わない**．誤差の二乗平均は L 1090，FL 3639，FR 2017，R 1017．実機の値は 50〜65mm くらいで頭打ちになる(L で約 830)のに，d^−2.9 は近いほど急に大きくなる．
2. **当たる角度が大きく効く**．同じ 50mm でも，面に正面から当たると L 828，cos φ = 0.6〜0.8 で 443．
3. **置いた位置がずれている**．(0,1) では回る前に L 271，R 330(真ん中なら 312，282)で，右に数 mm 寄っていた．区画ごとの位置のずれを一緒に求めないと合わない．

#### (5) 形を選ぶ

- 形1: `b + k((d + d0)/100)^−n (cos φ)^m`(近い所で頭打ちになるよう d0 を足した累乗)．k が探す範囲の上限(1e5)に，d0 が 230〜300 に張り付き，累乗の形が「指数の形」へ逃げようとした．使わない．
- 形2: **`AD = b + k exp(−d/λ) (cos φ)^m`**．近い所で有限の値に収まり，遠い所で b に近づく．

形2の合わせ方(記録 13・14):

- 区画ごとの置いた位置と向きのずれ (dx, dy, dθ) を Nelder-Mead で求め，係数と交互に5回合わせる(8 行ごと = 40ms ごとのサンプル)．
- MATLAB 版(`tools/plant_sim/analysis/fit_sensor_spin.m`)では，b と k が式の中で1次なので，λ と m だけを `fminsearch` で探し，そのたびに b と k を最小二乗で直接解きます．

```
λ，m を決めると  g = exp(−d/λ)(cos φ)^m  が決まり，  AD ≈ [1  g] [b; k]  は線形 → [b; k] = 最小二乗
誤差(λ, m) = Σ (AD − b − k g)²  を fminsearch で小さくする(Optimization Toolbox を使わずに済む)
```

| センサー | b | k | λ [mm] | m | 誤差(二乗平均) |
|---|---|---|---|---|---|
| L | 49.0 | 1879.7 | 67.6 | 1.82 | 91 |
| FL | 14.2 | 1294.2 | 75.0 | 1.61 | 49 |
| FR | 13.8 | 388.8 | 97.5 | 1.60 | 21 |
| R | 40.5 | 1737.8 | 68.2 | 1.95 | 86 |

- 使う所に絞った誤差: 真っ直ぐ走るときの横(d 100〜130mm，cos 0.8〜0.95)で L 48，R 84．前(d 80〜250mm)で FL 26，FR 14．近い所(d < 80mm)は L 114，R 90．
- 基準の位置での値(計算): 区画の真ん中で L 314，R 285(`WALL_REF` 312，282)．
- **置いた位置のずれはそのまま信じない**: いくつかの区画で −10〜−15mm(西)，+6〜+11mm(北)と同じ向きにそろっていた．置き方のばらつきなら向きはばらばらになるはずなので，モデルの足りない所(光の広がり，回る中心のずれ，反射の向きなど)を位置のずれが吸い込んでいる可能性が高い．

#### (6) 機体が変わったことを切り分ける

実機と並べた比べ(5.10)で，シミュの FR が境界の手前で実機より 38〜48 小さいことが分かりました．壁センサーのモデルが悪いのか，実機が変わったのかを，**同じ形で何度も取れている場面**で比べて切り分けました．

- 前の壁に向いて真ん中で止まったときの FR/FL: 10-10 の 16:11(search_0019)まで約 0.3，16:46(search_0020)から約 0.6〜0.8．FR は約 300 → 約 700〜800，FL も約 900 → 約 1000〜1200(記録 21)．
- 翌日，スタートの尻当ての値で確かめました(日記 10-11)．1回目の押し当ての最後の 0.2 秒は機体の位置が決まっていて，前のセンサーはスタートの区画の向かいの壁を見ているので，日をまたいで比べられます(中央値)．
  - 10-08〜10-09 午前: FL 500〜545，FR 191〜204．10-09 13:06 から FL だけ 424〜454 に下がった．
  - **10-10 16:10 の fast_0023_dup1(FL 429，FR 200)と fast_0024_dup1(FL 513，FR 404)の間で，FL と FR が一緒に段になって変わった**．横の L・R は変わっていない．
  - 10-11 も FR は 389 → 441〜447 → 454 → 469 → 484 と上がり続けている．
- **読み**: 迷路が変わっても FR だけが段になって変わり，その後も続いているので，迷路ではなく機体(前のセンサーの向き・取り付け)が変わったと見ています(推測．未確認)．
  → SPIN のログ(10-09)の係数は「前の機体」のものなので，今の機体で合わせ直しました．

#### (7) 今の機体で合わせ直す(記録 21)

- **ログ**: 16:46 以降の探索のログ 12 本(search_0020〜0032)．
- **点の選び方**: 位置がほぼ分かる時点だけ(360 点)．
  - 直進の後に境界の 12mm 手前で壁を読んだ時点(横は真ん中とし，向きはログの角度のずれから)．
  - 区画の真ん中で止まった時点．
- 迷路はそれぞれのログの地図(`MAP_CELLS`)から作り，光線は plant_sim に足した `plant_sim rays <迷路>`(`world.c` と同じ計算)で求めた．m は SPIN の値のまま，b，k，λ を合わせた．

| センサー | b | k | λ [mm] | 誤差の二乗平均(前 → 新) | 近い所(d < 80mm)の誤差 |
|---|---|---|---|---|---|
| L | 29.2 | 5282.6 | 43.8 | 88 → 68 | 209 → 141 |
| FL | 18.8 | 2104.9 | 66.5 | 160 → 106 | 458 → 292 |
| FR | 20.2 | 1184.3 | 83.7 | 165 → 44 | 464 → 117 |
| R | 14.4 | 5252.9 | 41.6 | 70 → 45 | 172 → 91 |

- 近い所の FL の誤差が残るのは，真ん中で止まる位置が前後にずれるのに「真ん中」と仮定しているためと思われます(未確認)．
- 光線1本なので，光の広がり(柱の横・壁の切れ目での値の変わり方)は入っていません．壁が切れる位置がシミュで早く見える(右で約 8mm．5.10)のは，このためと考えています．
- 横に 1mm 寄ったときの変わり方は，このモデルで約 4.5 AD/mm です．日記の見積もり(約 7.8 AD/mm)と合っていません(4.6)．

### 5.10 実機と並べて足りない所を見つける(記録 20)

モデルを足す前に，plant_sim が実機のずれをどこまで再現できるかを確かめました．

1. **同じ迷路を作る**: 実機の全面探索のログ3本(search_0030_dup1: 800/600，0031: 600/700，0032: 1000/700．どれも加速度 2000)の `MAP_CELLS` から地図を読み，迷路のファイルにした．3本で同じ壁を違うふうに読んだ所は 0．見ていない壁は「壁あり」にした．
2. **同じ設定で走らせる**: maze_sim の `--plant-log`(2.10)で，同じ設定・全面探索・`--no-crash-stop` で plant_sim を走らせた．
3. **区画ごと・曲がりごとに比べる**: 両方のログにある値だけで比べた．

| 比べた値 | 実機 | シミュ(最初のモデル) | 読み |
|---|---|---|---|
| 区画ごとの判断 | 66 区画 | 最初の 63 区画は同じ | 判断(logic 層)はよく合う |
| 曲がり終わりの向きのずれ | 平均 −1.9〜+0.1°，sd 1.0〜1.4° | 平均 −2.3〜−2.6°，sd 0.1° | 平均は近いが，**シミュはばらつかない** |
| 曲がり終わりに残る回る速さ | −1〜+47°/s | −27〜−53°/s | **向きが逆**．実機(FF 1.5 倍)は先へ回り，シミュは遅れる |
| 前壁補正のずれ | −8〜−13mm | −1mm | 前の壁の見え方が違う |
| 境界の手前の値(シミュ − 実機) | | L +11〜+14，FL −2〜+1，**FR −38〜−48**，R +8〜+9 | FR が系統的に違う(5.9 (6)) |
| 実機が3回とも当たった連続の小回り | 向きのずれ ±20° | ±3.6〜4.3° | **シミュでは当たらない** |

ここから，足りない所は「回転の応答」「ばらつき」「前のセンサー」の3つと分かりました．
このまま plant_sim の上でゲインやオフセットを直すと，シミュの癖に合わせ込むおそれがあるので，**先にモデルを合わせる**ことにしました．

### 5.11 回転の2慣性系とばらつき(記録 21)

#### (1) 開ループの同定はできなかった

探索のログ(5ms)では，曲がっている間の PWM と車輪の速さが 5ms ごとに大きく上下します(例: PWM 474 → 823 → 1148 → 581)．
1ms ごとに働く速度のループを間引いて見ているので，「電圧 → 車輪の加速度」を回帰する開ループの同定はできませんでした(試すと残差が 1〜1.7V)．
→ **実機のファームウェアをそのまま動かす plant_sim で，閉ループのまま合わせる**ことにしました．制御を含めた応答どうしを比べるので，制御の働きを差し引く必要がありません．

#### (2) 読み取ったこと: 曲がりの平均の応答

- **区間と並べ方**: スラロームの始まりで時刻をそろえ，曲がる向きをそろえて(右は符号を反転)平均する．
- 700mm/s で:
  - 回り始めはジャイロが目標より 20〜60°/s 遅れ，70ms で向きのずれ −3.8°．FF を 1.5 倍にしても機体の向きは遅れる．
  - 曲がっている間の揺れ(隣の点との差の RMS)はジャイロ 33°/s，外側の車輪 44mm/s．平均の曲線はなめらかなので，**揺れは毎回位相がばらばら**．
- 前のモデル(機体は車輪とそろって回る)は，回り始めに逆に先へ回り(+65°/s，向き +1.2°)，揺れは 13°/s・11mm/s だった．
- 日記(10-10)の読み: 回り始めに車輪は目標どおりに回っている(車輪から計算した回る速さ 394°/s，目標 392°/s)のに，ジャイロは 333°/s(5.6)．

#### (3) 式を組み立てる

読み取ったことを，1つずつ式の部品にしました．

| 読み取ったこと | 式の部品 |
|---|---|
| 左の電圧が左右の車輪の加速に同じくらい効く(5.3 の残り) | 車輪の運動を**並進と回転のモード**に分ける |
| 回転は並進より多くの電圧が要る(5.6) | 回転のモードの重さを並進の **s 倍**にする |
| 車輪は目標どおりなのに機体が遅れる | 車輪と機体を**タイヤのたわみ(ばね・減衰)**でつなぐ |
| 車輪も大きく揺れる | ばねの力は車輪にも返る(**反作用**のある2慣性系) |
| 揺れが続く | 減衰を小さくできる形(ζ) |
| 速いほど機体の回り方が車輪より小さい | 定常の滑り **k(v) = k0 − k1 \|v\|** |
| 揺れの位相・曲がりごとの向きがばらつく | 1次遅れの雑音 **ε**(曲がりごとに違う) |

最初は「機体が車輪に2次遅れでついていく」一方通行の形を試しましたが，実機の車輪の大きな揺れが出ませんでした(機体から車輪への反作用がないため)．そこで両方向につながる2慣性系にしました．

```
車輪ごとの正味の電圧を加速度に直す:  acc_i = (電圧_i − FRIC_i sign(v_i) − GAIN_i v_i) / ACC_i
並進:  a_c = (acc_L + acc_R)/2                       (前と同じ)
回転:  q   = (acc_R − acc_L)/2                       (モーターが回そうとする分．車輪の周りの速さ [mm/s] の単位)

rot = (v_R − v_L)/2        車輪側の回転
u_b                         機体の回転を車輪の速さに直したもの
δ   = ∫(rot − u_b) dt       タイヤのたわみ
F   = K δ + C dδ/dt         K = ω_n² (1 − r_w) s，  C = 2 ζ ω_n (1 − r_w) s

車輪側:  r_w s       d(rot)/dt = q − F
機体側:  (1 − r_w) s du_b/dt  = F

ジャイロ:  ω_b = 2 k(v) (1 + ε) u_b / トレッド，  k(v) = k0 − k1 |v|[m/s]
```

- ばねが硬ければ rot = u_b になり，2つの式を足すと `s d(rot)/dt = q` です(回転の重さが並進の s 倍)．s = 1 なら前のモデルに戻ります．
- r_w は回転の重さのうち車輪側(モーター・ギア・タイヤ)の割合，ω_n と ζ は「車輪を止めたときに機体がタイヤのばねで揺れる」固有角振動数と減衰比です(K と C をこの形で書くと，ω_n と ζ がそのまま意味を持つ)．
- 2 u_b / トレッド は，車輪の周りの速さを機体の角速度に直す式(ω = (v_R − v_L)/トレッド)と同じ換算です．

#### (4) 合わせ方

- **相手**: 実機の全面探索 search_0030(スラローム 600mm/s)と 0031(700mm/s)．同じ迷路(5.10)・同じ設定で plant_sim を走らせる(1回 約 2 秒)．
- **費用**: 曲がりの平均の応答の差(ジャイロ − 目標，向きのずれ，外側・内側の車輪 − 目標．35ms でならしてから比べる)+ 揺れの大きさの差．ばらつきを合わせるときは，曲がりごとの向きのずれ・ジャイロの標準偏差の差も足す．
- **手順**: (1) 粗い格子で当たりをつける → (2) s，r_w，k0，k1，ω_n，ζ を Nelder-Mead で合わせる → (3) それらを固定し，ζ と雑音の σ・τ を乱数の種 2 つの平均で合わせ直す．
- 費用は前のモデル 48.4 → 14.1(ばらつきなし)→ 10.3(ばらつきあり)．スクリプト(Python)は作業用の場所にあり，リポジトリには入れていません．

| 値 | 合わせた値 | 意味 |
|---|---|---|
| s | 1.587 | 回転の重さ ÷ 並進の重さ．ファームウェアの FF 1.5 倍(5.6)とほぼ同じ |
| r_w | 0.092 | 回転の重さのうち車輪側の割合．残りの 9 割は機体で，タイヤのたわみを通して回る |
| k0，k1 | 0.981，0.179 /(m/s) | 止まっているときほぼ 1(超信地旋回でトレッドを決めたことと合う)，600mm/s で 0.874 |
| ω_n | 71.1 rad/s(約 11Hz) | タイヤのたわみによる機体の回転の固有角振動数 |
| ζ | 0.036 | その減衰比(とても小さい) |
| σ，τ | 0.113，0.055 s | ばらつき ε の標準偏差(回り方の約 11%)と時定数 |

#### (5) 確かめ

合わせに使っていない search_0032 も含めて，実機の全面探索3本と，乱数の種 4 つ × 3 本のシミュで比べました．

| 比べた値 | 実機 | 前のモデル | 新しいモデル |
|---|---|---|---|
| 曲がり終わりの向きのばらつき(sd) | 1.0〜1.4° | 0.1° | 1.3〜1.6° |
| 曲がり終わりに残る回る速さ | −1〜+47°/s | −27〜−53°/s | +24〜+37°/s |
| 前壁補正のずれ | −8〜−13mm | −1mm | −12〜−15mm |
| 真ん中で止まったときの FL+FR | 1580〜1796 | 約 940 | 1517〜1625 |
| 境界の手前の FR | 83〜92 | 約 45 | 88〜89 |
| 連続する小回りの向きのずれの最大 | 11〜21° | 3.6〜4.3° | 5.7〜6.2°(最大 7.9°) |
| 壁との接触 | 3 本とも当たった | なし | 12 本中 1 本 |

- 合わせに使った値(search_0030 / 0031)では，曲がりごとの向きのずれの標準偏差 実機 2.6 / 2.5° に対しシミュ 2.2 / 2.6°，揺れ(ジャイロ) 実機 27 / 32°/s に対し 24 / 30°/s で，ばらつき・揺れは実機の範囲に入りました．
- 連続する小回りで実機が当たる所は，まだ再現できませんでした(5.12 へ)．
- 合わない所(未確認): 日記(10-10)では曲がっている途中の「ジャイロ ÷ 車輪から計算した回る速さ」を約 0.97 と読んでいましたが，合わせた k(0.6m/s) は 0.874 です．閉ループで合わせた値が，ほかの値(r_w，ω_n など)と入れ替わっている可能性がありますが，確かめていません．
- 合わせた回転の応答は探索のスラローム(600・700)のものです．超信地旋回・大回り・最短走行の速い直進では確かめていません．

### 5.12 横のずれのばらつきと壁との当たり(記録 22)

#### (1) 実機で当たっていた所を読む

- **ログ**: search_0030〜0032 の，区画 (1,3) で南向きに右の小回りをする所(3本とも当たった)．`STEP_INFO`，`FRONT_TRIG`，`ad_*`，`gyro_z`．
- **読み取ったこと**:
  - 前壁補正が step 61 (1,3)・62 (0,3) だけ遅れていた(実機 −6〜+16mm．+16 は範囲の終わり = センサーで決められなかった)．ほかの前の壁は −10〜−15mm．
  - 遅れた分だけ遅く曲がり始め，左前の角が柱か壁に当たり(FL 424〜578)，回る速さが目標 −630°/s に対し +59°/s まで落ち，向きが +20.7° ずれた．
  - そこでは FL だけが実機でずっと小さい(step 61: 実機 76〜168，シミュ 230．FR は同じくらい)．機体が横にずれていて，FL の光線が前の壁の端の外へ抜けていたと読みました．
  - その前の step 60 では右の壁の R が実機 376〜418，シミュ 252．壁センサーのモデル(5.9)で距離に直すと，実機は約 20mm 右に寄っていた．
  - step 63 (0,2) で実機が外周の壁を「なし」と読んだのは，R 138〜149 がしきい値 150 のすぐ下だったため(壁がないのではない)．
- **切り分け**: 曲がった直後の横の位置を，横の壁がある区画で実機とシミュで比べました(センサーのモデルで距離の差に直す)．
  - 曲がる向きでは決まらない(右の小回りの後 +0.7 ± 15.9mm，左 −5.3 ± 8.1mm)．
  - 場所ごとに −23〜+21mm と決まった向きにずれていた．理由(実機の迷路の壁の位置の誤差，柱・壁の端の見え方など)は地図からは分からない．
  - → 場所ごとの決まったずれとしては入れられないので，**ばらつきとして入れる**ことにしました．
- **シミュで横のずれが出なかった理由**: plant_sim のスリップ角のモデル(K，C)はファームウェアの前後のオフセットの計算と同じなので，ファームウェアの補正がちょうど打ち消し，曲がった後の横のずれがほぼ 0 になっていた．

#### (2) 式

```
横のずれのばらつき:  dβ/dt = (K v ω_b (1 + ε_β) − β) / C     ε_β は ε とは別の1次遅れの雑音(σ_β，τ_β)

横・前の面の当たり(当たった点 P，押し戻す向き n，壁に沿う向き t):
  r = P − 機体の中心，  v_P = v_機体 + ω_b × r，  v_n = v_P · n        (v_n < 0 なら壁に食い込む向き)
  J_n = −(1 + e) v_n / (1 + (r × n)²/ρ²)                             並進の重さを 1 とした力積
  Δω_b = J_n (r × n)/ρ² + J_t (r × t)/ρ²                             J_t: こする摩擦(|J_t| ≤ μ J_n)
  ρ² = s (1 − r_w)(トレッド/2)²                                       機体の回転の慣性(5.11 の機体側と同じ)
```

- 前のモデルは，めり込んだ位置を押し戻すだけで，横や前の角で当たっても回る速さは変わりませんでした．実機は当たると回る速さが急に落ちる((1) の +59°/s)ので，力積で回転を変えるようにしました．
- 力積は機体側の回転 u_b に入れるので，タイヤのばねを通して車輪にも返ります．並進の速さは車輪で決まるので変えません．
- 機体の回転の慣性 ρ² は，5.11 で合わせた s と r_w から決まります(新しい値を合わせなくて済む)．

#### (3) 値の選び方

| 値 | 既定 | 決め方 |
|---|---|---|
| σ_β | 0.4 | 0，0.2，0.3，0.4，0.8 を乱数の種 4 つずつで比べた．小回りの区画の横のセンサーの最大の 90% 点(実機 938〜995)に 0.4 が近い(888〜990)．0.8 では当たりすぎる |
| τ_β | 0.055 s | 回転のばらつきと同じにした(合わせていない) |
| e | 0 | 樹脂と壁で跳ねないとした(合わせていない) |
| μ | 0.3 | 樹脂と木の目安(合わせていない) |

#### (4) 確かめ

| 比べた値 | 実機 | 記録 21 | 記録 22 |
|---|---|---|---|
| 小回りの区画の横のセンサーの最大(中央値 / 90% 点) | 617〜718 / 938〜995 | 632〜653 / 851〜950 | 637〜659 / 888〜990 |
| 向きのずれの最大(走り全体) | 11〜21° | 8〜10° | 9〜13°(1 本で 20.1°) |
| 壁との接触 | 3 本とも 1 回 | 12 本中 1 本(15ms) | 12 本中 6 本(7〜381ms) |
| 曲がり終わりの向きのばらつき(sd) | 1.0〜1.4° | 1.3〜1.6° | 1.2〜1.8° |

- 当たったときの動きは実機に近くなりました．真ん中で止まるときに前の壁に押し付けて回る場面では，目標 158°/s に対し 47°/s しか回らず，壁をこすりながら回りました．
- ただし，**当たる「場所」は実機と同じになりません**．シミュの当たりは，その時の横のずれのばらつきしだいで別の場所で起きます．

### 5.13 まとめ: 作り方の型と残っていること

**作り方の型**: どの要素も，同じ型で作っています．

| 段階 | 例 |
|---|---|
| 目標どおりでない所に気づく | I 項が 0 にならない(5.3)，壁切れ補正がいつも + に出る(5.7)，シミュの FR が小さい(5.10) |
| モデルが成り立つ区間を選ぶ | 巡航・加速・減速(5.3)，回転の目標が一定の所(5.4)，位置が分かる時点だけ(5.9) |
| 条件を変えて原因を切り分ける | 速さ(5.4，5.7 (9))，加速度(5.3)，回る向き(5.5)，迷路(5.7 (3))，日(5.9 (6))，ビルド(5.6) |
| 物理から式の形を決める | モーターの式(5.3)，運動学(5.4)，1次遅れのスリップ角(5.7)，2慣性系(5.11)，力積(5.12) |
| 係数をログから決める | 2点の直線(5.3)，比(5.4)，割線法(5.5)，線形の最小二乗(5.7)，非線形の最小二乗(5.9)，閉ループのまま Nelder-Mead(5.11)，分布を比べて選ぶ(5.12) |
| 合わせに使っていないログで確かめる | 直した後の走り(5.3，5.7 (7))，search_0032(5.11) |

**失敗から分かったこと**:

- 1つの補正だけで合わせると，ほかの補正の偏りを取り込む(閾値 420．5.7 (2))．→ 補正どうしを一緒に合わせる．
- 少ない組から見立てると外れる(横 1mm で壁切れ 1.35mm．5.7 (6))．→ 全部のログで確かめてから入れる．
- 機体は変わる(ねじ1本で FRIC が 0.37V，前のセンサー FR の見え方が 2〜2.5 倍)．→ 同じ形で何度も取れる場面(巡航の I 項，スタートの尻当て)で見張る．
- 結果より先に，入力が変わったかを見る(FF の列で，書き込んだビルドに変更が入っていないと分かった．5.6)．

**残っていること**:

| 項目 | 状態 |
|---|---|
| スリップ以外の遅れ(7.5mm) | 原因が分からない．plant_sim の本当の機体にどう入れるかも決まっていない |
| スリップの C | 今のログでは決まらない(平らな谷)．速さを大きく変える・曲がった直後を細かく測るログが要る |
| 横のセンサーの傾き | 7.8 AD/mm と 4.5 AD/mm で合っていない．K の値に直接効く |
| 回転の応答 | 探索のスラローム(600・700)だけで合わせた．k(v) と日記の比 0.97 が合わない |
| 当たる場所 | 実機の横のずれは場所ごとに決まっているが，理由が分からないのでばらつきとして入れている |
| 当たりの係数 | e，μ は合わせていない |
| 壁センサー | 機体の状態で変わる．今の値は 10-10 の 16:46 以降の機体のもの．FR は 10-11 も変わり続けている |
| 機体の後ろの長さ | plant_sim は DXF の 37.66mm で，尻当ての後に真ん中より約 6.3mm 手前で止まる．`SEARCH_SETPOS_FRONT_MM`(40mm)からは，実機は約 44mm にあたる(7.2．未確認) |
| モデルの「正」の置き場所 | スリップの式がファームウェア(`slalom.c`)，MATLAB(`+yc`)，plant_sim(`plant.c`)に3つある |

次に取るとよいログ(`docs/system_identification_study.md` 8章)は，開ループの電圧のステップ(静特性と時定数)，速さを変えながらの巡航(GAIN)，回転だけのモデル，SLALOM_SWEEP(右と左を同じ数ずつ，300〜900mm/s)で K・C・一定の横のずれ，です．

---

## 6. 使い分けとつながり

### 6.1 何を知りたいときに，どれを使うか

| 知りたいこと | 使うもの | 理由 |
|---|---|---|
| 探索の判断(コスト，帰り道の決め方)を変えたら，最短を見つける数・探索の時間がどう変わるか | maze_sim(大会の迷路をまとめて) | 判断だけなら区画の単位で十分で，たくさんの迷路を速く回せる |
| 最短走行の経路の選び方(大回り，速度帯)を変えたら，走る時間がどう変わるか | maze_sim(`RunPath` の時間のモデル) | ファームウェアと同じ見積もり．実機の時間との差は 0〜−1.5%(2.6．探索の見積もりは −0.3〜+1.7%．2.5) |
| スラロームの形・前後のオフセット・柱との距離 | turn_sim | 旋回1回を 1ms で細かく見る |
| スリップの K，C | turn_sim(SLALOM の試験のログ) | ログを重ねて合わせる |
| 実際の機体の位置・向き・壁センサーの値が，走りの中でどうなるか | plant_sim | 物理まで再現する |
| ファームウェアの変更(制御，UI，ログ)を，実機の前に通して動かす | plant_sim(`run --ops`) | ファームウェアのコードそのものを動かす |
| maze_sim で選んだ迷路・設定で，実機と同じ形式のログが欲しい | maze_sim → plant_sim(`--plant-log`) | maze_sim が plant_sim を呼ぶ(2.10) |

### 6.2 つながり

```
                    params.h(値)  ─────────────────┬──────────────┬──────────────┐
                                                    │              │              │
 logic/(迷路・台形・スラローム) ──そのまま──► maze_sim ──呼ぶ──► plant_sim ◄──そのまま── app/ + logic/
                                                    │              │
                    大会の迷路(my_mazes/*.txt) ─────┘              ├──► SD の形のログ(.bin) ──► log_viewer，yc.load_log
                                                                   │                                ▲
                                                                   └──► 本当の状態の CSV            │
 実機 ──► SD のログ(.bin)──► sd_import.py ──► logs/ ──────────────────────────────────────────────┘
                                                 │
                                                 ├──► turn_sim(SLALOM の試験)──► K，C ──► params.h
                                                 └──► plant_sim のモデル合わせ(5章)──► PlantParams
```

- **共通の値**: どのシミュも `params.h` を読みます(maze_sim と plant_sim はヘッダとしてコンパイル，turn_sim は文字として読む)．`params.h` を変えれば，3つとも同じ値で動きます．
- **共通のコード**: maze_sim は logic 層の迷路の部分を，plant_sim は app 層と logic 層の全部を，そのままコンパイルします．turn_sim だけは計算を MATLAB に書き写しているので，ファームウェアの計算を変えたら turn_sim も直す必要があります．
- **共通の形式**: 迷路のファイル(classic 形式)は maze_sim と plant_sim で同じです．ログ(YLOG2 の `.bin`)は実機と plant_sim で同じなので，`log_viewer` と MATLAB の `yc.load_log` で同じように開けます．

### 6.3 ふだんの流れの例

1. **判断を変える**: `logic/maze/` を変える → maze_sim で大会の迷路をまとめて走らせ，最短を見つけた数・時間を前と比べる → 実機．
2. **スラロームを変える**: SLALOM の試験で右・左のログを取る → turn_sim で K，C を合わせる → `params.h` → 探索のログの `EDGE_CORR`・`FRONT_TRIG` のずれが 0 の周りに来るかで確かめる(5.7)．
3. **走りを試す**: plant_sim で迷路と設定を選んで走らせる → 本当の状態の CSV と，ファームウェアが思っている値(`fw_*` の列)を並べて見る → 実機．
4. **モデルを直す**: 実機の全面探索のログから迷路を作り，同じ設定で plant_sim を走らせて比べる(5.10)→ 合わない所をモデルに足す(5.11，5.12)．

### 6.4 気をつけること

- **どのファームウェアを動かしているか**: plant_sim は環境変数 `YUHO_FW` か `fw_root.local` の1行目のフォルダのファームウェアをコンパイルします．CubeIDE のフォルダの今の状態(コミットしていない変更も含む)が入るので，結果を書き残すときはファームウェアのブランチとコミットも書きます．
- **シミュの癖に合わせ込まない**: plant_sim の本当の機体は実機と同じではありません(5.12 の当たる場所など)．ゲインやオフセットを plant_sim だけで決めず，実機のログで確かめます．
- **見積もりの時間**: maze_sim の時間は「台形 + 区画ごとの止まる時間」の式です．壁切れ補正・前壁補正でずれた分は入りません(2.5)．
- **PC の gcc でのビルドは，実機のビルドの確認にはなりません**(コンパイラと最適化が違う)．

---

## 7. 付録

### 7.1 動かし方のまとめ

| シミュ | ビルド | 実行の例 |
|---|---|---|
| maze_sim | `tools/maze_sim/build.sh`(gcc．CLI と GUI 用の DLL．DLL は `gui.py` が変更を見て作り直す) | `tools/maze_sim/build/maze_sim tools/maze_sim/my_mazes/MM2025_touhoku_CM.txt --search 600,500,2000`，`python tools/maze_sim/gui.py` |
| plant_sim | worktree の `tools/plant_sim/build.sh`(gcc．`YUHO_FW` か `fw_root.local` のファームウェア) | `plant_sim straight --dist 540`，`plant_sim run --maze … --ops "…"`，MATLAB の `plant_sim_gui()` |
| turn_sim | なし(MATLAB) | `cd tools/matlab; turn_sim` |

(maze_sim と plant_sim のくわしいオプションは 2.2・3.9．)

### 7.2 この記事を書くときに試して分かったこと(2026-10-12)

この記事を書くために，maze_sim と plant_sim を一時的な場所でコンパイルして動かしました．その中で気づいたことです．どれもファイルは変えていません．

1. **plant_sim では，スタートの尻当ての後に機体が区画の真ん中より約 6.3mm 手前(南西)に止まる**．
   plant_sim の機体の後ろの長さは `base_plate.DXF` の 37.66mm で，尻当てで後ろの壁(面は 6mm)に当たった所から `SEARCH_SETPOS_FRONT_MM`(40mm)進むと，6 + 37.66 + 40 = 83.66mm(真ん中は 90mm)です．試した走りでも (83.3，83.7) で止まりました．
   一方，`params.h` のコメントでは「探索のログで，真ん中から壁まで 39〜40mm 下がった」とあり，実機では後ろの長さが約 44mm(= 90 − 6 − 40)にあたります(計算．未確認)．
   設計の記録 15・16 にある「西に寄る(x = 83.7)」はこの差で説明できます．シミュと実機を比べるとき(真ん中で止まったときの前の壁の値など)に効く可能性があります．
2. **plant_sim で MM2025_touhoku_CM を探索すると，連続する右の小回りで当たって止まる**(3.9 の例 2)．
   「スリップ以外の遅れ」(7.5mm)を 0 にしたファームウェアでも同じ所で当たったので，それが原因ではありません．原因はそれ以上調べていません(未確認)．
3. **turn_sim のモデルでは，小回りが 800mm/s を超えると前のオフセットが負になる**(4.4)．探索・最短走行で選べるのは 700mm/s までなので，今は影響しません．

### 7.3 参照

| 内容 | 場所 |
|---|---|
| ファームウェアの解説 | `docs/software_article.md` |
| プラントモデルの今の形と経緯 | `docs/plant_model.md` |
| システム同定の入門と演習 | `docs/system_identification_study.md`，`tools/matlab/study/` |
| 開発の経過・調整の手順 | `development_log.md`(5章，6章，12章) |
| maze_sim | `tools/maze_sim/README.md` |
| plant_sim の設計と記録 | worktree の `docs/plant_sim_design.md` |
| MATLAB のツール | `tools/matlab/README.md` |
| モードの一覧 | `docs/mode_tree.md`，`docs/mode_select.md` |
