#include "app/search_run.h"

#include <math.h>
#include <string.h>
#include <stdio.h>
#include "interface/timer.h"
#include "app/mode_ui.h"
#include "app/control_loop.h"
#include "app/failsafe.h"
#include "app/logger.h"
#include "interface/log_store.h"
#include "interface/flash.h"
#include "interface/fault_diag.h"
#include "interface/sound.h"
#include "interface/fan.h"
#include "logic/wall_sense.h"
#include "logic/maze/search_planner.h"
#include "logic/maze/search_lookahead.h"
#include "logic/maze/maze_print.h"
#include "logic/maze/run_path.h"
#include "logic/control/slalom.h"
#include "app/run_log.h"

// 探索走行。流れは BlueEyes の searchB_dijkstra と同じ:
//   後ろの壁に尾を付けて置いた所から、区画の真ん中まで進む(尻当てはしない)
//   → スタート区画の壁を地図に書いて経路を計算 → 半区画加速して最初の境界へ
//   → 境界ごとに: 壁を読んで地図を更新し、経路を計算し直し、次の動きをする
//       直進: 止まらずに次の境界まで
//       左右: 真ん中で止まる → 超信地旋回 → 半区画加速
//       180°: 真ん中で止まる → 超信地旋回 → 半区画加速
//   → ゴール・スタートでは真ん中で止まって 180°
// 壁で位置・向きを直す補正(壁の制御・壁切れ・前壁・尻当て)は使わない(2026-11-04)。壁センサーは壁の有無を読むだけ。
// 違い: 地図の更新と経路の計算は SearchPlanner_Step() でまとめて行う。BlueEyes は計算の間に
// 13mm(CALC_OFFSET_DIST)等速で進む区間を取っているが、ここでは計算の間に進んだ分を次の動きの
// 距離から差し引く(目標の距離の絶対値で区画の境界・真ん中を決めている)ので、働きは同じ。

// 手を離してから走り出すまでの待ち[ms](この間にジャイロのゼロ点を測り直す)。
#define SEARCH_START_DELAY_MS 1000

#define HALF_SECTION_MM (SECTION_MM * 0.5f)

// ---- 区画ごとの記録 ----
// 1区画で1つ。行き帰りで同じ区画を何度も通るので、区画数の2倍あれば足りる。12バイト × 512。
#define SEARCH_EVENT_MAX (MAZE_CELL_COUNT * 2)

typedef struct {
    MazePos pos;         // Step に渡した時点の区画
    uint8_t heading;     // その時点の向き(Direction)
    uint8_t walls;       // 渡した壁(bit0 前, bit1 右, bit2 左)
    uint8_t action;      // 返ってきた指令(ActionType)
    uint8_t plan_ms;     // Step にかかった時間[ms](255で頭打ち)
    uint16_t l, fl, fr, r; // 壁を読んだときのセンサーの値(センサーで読んでいない区画は0)
} SearchEvent;

static SearchEvent s_events[SEARCH_EVENT_MAX];
static uint16_t s_event_count = 0;

static WallMap s_map;
static SearchPlanner s_planner;
// 探索の次の1手の先読み(logic/maze/search_lookahead。2026-12-23、ユーザーの依頼)。次の区画で読む壁の 8 通りについて、
// 区画を走っている間に SearchPlanner_Step を写しの上で済ませておき、壁を読んだら写し戻すだけにする。
// 写しの置き場所(SearchPlanner + WallMap が 9 個、約 29KB)は、空いている CCM に置く(RAM は残りが少ない)。
// CCM は起動時に 0 にしないが、使う前に必ず書くので困らない
static SearchLookaheadSlot s_la_slots[SEARCH_LOOKAHEAD_COMBOS] __attribute__((section(".ccmram")));
static SearchLookaheadSlot s_la_base __attribute__((section(".ccmram")));
static SearchLookahead s_la;
static uint32_t s_la_compute_ms = 0u; // その区画の先読みに使った時間[ms](LOG_EV_LOOKAHEAD に残す)

static bool s_log_file = false;   // ログのファイルを開けたか
static bool s_log_failed = false; // 探索の途中でログの保存に失敗したか
static float s_gyro_offset = 0.0f; // 走る前に測り直したジャイロのゼロ点(ログに残す)
static float s_run_kind = 0.0f;    // 走り方の種類(LOG_EV_RUN_TYPE の kind と type)
static float s_run_type = 0.0f;
// 走る前に選んだ速さ(SearchRun_Run / FastRun_Run の最初に ModeUI_SelectValue で選ぶ)
static float s_search_v = SEARCH_V_MM_S; // 探索の直進の最高速度
static float s_search_turn_v = SEARCH_V_MM_S; // 探索の小回り(スラローム)の速さ。境界ではいつもこの速さで走る
static float s_search_accel = SEARCH_ACCEL_MM_S2; // 探索の直進の加速度・減速度(RUN の SEARCH で選ぶ)
// 壁の補正のうち、どれを使うか(ビットの組み合わせ)。RUN の SEARCH の設定の最後で1つずつ選ぶ
// (2026-11-05。最短走行(FastRun_Run)でも設定の最後に選ぶ。今回の試験(FastTest_Run)は params.h の FAST_TEST_* で決める)。
// 補正の量はログの wall_ofs・corr_along の列とイベントに残る
#define CORR_WALL   0x01u // 横壁追従
#define CORR_EDGE   0x02u // 壁切れ補正
#define CORR_SFRONT 0x04u // 小回りの前壁補正
#define CORR_FALIGN 0x08u // 180° の前壁合わせ
#define CORR_LAT_OFF 0x10u // エンコーダとジャイロで見た横のずれの FB を切る(横は横壁追従だけで決める)
// 32(0x20)は 2026-11-06 に別の意味(小回りの手で足す調整を切る)で使い、search_0059 に残っているので、避けて 64 にした
#define CORR_LAT_TURN 0x40u // 横のずれの FB を曲線(スラローム)の最中も効かせる(2026-11-29。最短走行で選ぶ)
// 壁の補正だけ。CORR_LAT_OFF・CORR_LAT_TURN は壁を使わないので、入れると制御全部乗せの走りになってしまうため外す
#define CORR_ALL (CORR_WALL | CORR_EDGE | CORR_SFRONT | CORR_FALIGN) // 横のずれの FB は入れたまま
static uint8_t s_search_corr = 0u;
// 最短走行で s_search_corr の壁の補正を使うか(どれかを選んだときだけ true。探索の既知の区間をまとめて走る所は使わない)
static bool s_fast_all = false;
// 探索の地図と行き先(RUN の SEARCH で選ぶ。ほかのモードは初期化・往復のまま)
typedef enum { SEARCH_MAP_NEW = 1, SEARCH_MAP_CONTINUE = 2 } SearchMapMode;           // 初期化 / flash の地図に重ねる
typedef enum { SEARCH_SCOPE_ROUND = 1, SEARCH_SCOPE_ONE_WAY = 2, SEARCH_SCOPE_FULL = 3 } SearchScope; // 往復 / 片道 / 全面
static SearchMapMode s_search_map = SEARCH_MAP_NEW;
static SearchScope s_search_scope = SEARCH_SCOPE_ROUND;
static SearchAlgo s_search_algo = SEARCH_ALGO_DIJKSTRA; // 今の探索のアルゴリズム(ログに残す用。RunSearch で入れる)
static float s_fast_v = FAST_V_MM_S;     // 最短走行の直進の最高速度
static float s_fast_small_v = FAST_SMALL_V_MM_S; // 最短走行の小回りの速さ
static float s_fast_accel = FAST_ACCEL_MM_S2;    // 最短走行の直進の加速度
static float s_fast_large90_v = FAST_LARGE90_V_MM_S;   // 最短走行の大回り 90° の速さ(RUN の FAST で LARGE のときに選ぶ)
static float s_fast_large180_v = FAST_LARGE180_V_MM_S; // 最短走行の大回り 180° の速さ
static float s_fast_decel = 0.0f;                // 最短走行の直進の減速度(0 なら加速度と FAST_DECEL_MAX_MM_S2 の小さい方)

// 最短走行の直進の減速度(RunProfile の decel にも同じ値を入れる)
static bool FastSuction(void);
static float FastDecel(void) {
    if (s_fast_decel > 0.0f) return s_fast_decel;
    float max = FastSuction() ? FAST_SUCTION_DECEL_MAX_MM_S2 : FAST_DECEL_MAX_MM_S2;
    return (s_fast_accel < max) ? s_fast_accel : max;
}
static const float kSearchSpeeds[] = SPEED_SELECT_SEARCH_V_MM_S;
static const float kSearchTurnSpeeds[] = SPEED_SELECT_SEARCH_TURN_V_MM_S;
static const float kFastSpeeds[] = SPEED_SELECT_FAST_V_MM_S;
static const float kFastSmallSpeeds[] = SPEED_SELECT_FAST_SMALL_V_MM_S;
static const float kLongFastSmallSpeeds[] = LONG_LOG_FAST_SMALL_V_MM_S; // 長い走行の最短走行の小回りの速さ
static const float kFastLarge90Speeds[] = SPEED_SELECT_FAST_LARGE90_V_MM_S;
static const float kFastLarge180Speeds[] = SPEED_SELECT_FAST_LARGE180_V_MM_S;
static const float kAccels[] = SPEED_SELECT_ACCEL_MM_S2; // 探索・最短走行で選ぶ加速度(RUN の SEARCH・FAST)
static const float kFastAccelForSpeed[] = FAST_ACCEL_FOR_SPEED_MM_S2; // kFastSpeeds と同じ並び
static const float kFastDecelForSpeed[] = FAST_DECEL_FOR_SPEED_MM_S2;
_Static_assert(sizeof(kFastAccelForSpeed) == sizeof(kFastSpeeds), "FAST_ACCEL_FOR_SPEED must match SPEED_SELECT_FAST_V");
_Static_assert(sizeof(kFastDecelForSpeed) == sizeof(kFastSpeeds), "FAST_DECEL_FOR_SPEED must match SPEED_SELECT_FAST_V");
// 吸引ありの最短走行の表(2026-12-12。params.h の SPEED_SELECT_FAST_SUCTION_* の説明)
static const float kFastSuctionSpeeds[] = SPEED_SELECT_FAST_SUCTION_V_MM_S;
static const float kFastSuctionAccelForSpeed[] = FAST_SUCTION_ACCEL_FOR_SPEED_MM_S2;
static const float kFastSuctionDecelForSpeed[] = FAST_SUCTION_DECEL_FOR_SPEED_MM_S2;
static const float kSuctionAccels[] = SPEED_SELECT_SUCTION_ACCEL_MM_S2;
static const float kFastSuctionSmallSpeeds[] = SPEED_SELECT_FAST_SUCTION_SMALL_V_MM_S;
static const float kFastSuctionLarge90Speeds[] = SPEED_SELECT_FAST_SUCTION_LARGE90_V_MM_S;
static const float kFastSuctionLarge180Speeds[] = SPEED_SELECT_FAST_SUCTION_LARGE180_V_MM_S;
_Static_assert(sizeof(kFastSuctionAccelForSpeed) == sizeof(kFastSuctionSpeeds),
               "FAST_SUCTION_ACCEL_FOR_SPEED must match SPEED_SELECT_FAST_SUCTION_V");
_Static_assert(sizeof(kFastSuctionDecelForSpeed) == sizeof(kFastSuctionSpeeds),
               "FAST_SUCTION_DECEL_FOR_SPEED must match SPEED_SELECT_FAST_SUCTION_V");
// 吸引ありで最短走行を走るか(RUN の FAST で選ぶ・FAST_TEST_SUCTION)。true なら走り出す前にファンを回し、
// 吸引ありのモデル(App_SetSuctionModel)を使い、ゴールに着いたら止める
static bool s_fast_suction = false;
static bool FastSuction(void) {
    return s_fast_suction;
}

// 最短走行の直進の最高速度 s_fast_v から、加速度・減速度を決める(FAST_RUN・FAST_SWEEP)。
// 表にない速さは、それ以下で一番近い速さの値(一番遅い速さより遅ければ最初の値)。吸引ありなら吸引ありの表
static void SetFastAccelForSpeed(void) {
    const float *speeds = s_fast_suction ? kFastSuctionSpeeds : kFastSpeeds;
    const float *acc = s_fast_suction ? kFastSuctionAccelForSpeed : kFastAccelForSpeed;
    const float *dec = s_fast_suction ? kFastSuctionDecelForSpeed : kFastDecelForSpeed;
    uint8_t n = s_fast_suction ? (uint8_t)(sizeof(kFastSuctionSpeeds) / sizeof(kFastSuctionSpeeds[0]))
                               : (uint8_t)(sizeof(kFastSpeeds) / sizeof(kFastSpeeds[0]));
    uint8_t k = 0;
    for (uint8_t i = 0; i < n; i++) {
        if (speeds[i] <= s_fast_v) k = i;
    }
    s_fast_accel = acc[k];
    s_fast_decel = dec[k];
}
static const float kLongSearchSpeeds[] = LONG_LOG_SEARCH_V_MM_S; // 長い走行の探索の直進の速さ
// 最短走行の経路の情報(LOG_EV_ROUTE に残す)
static float s_route_cost = 0.0f;
static float s_route_est = 0.0f;
static uint16_t s_route_count = 0;
static float s_route_est_by_type[4] = { 0.0f, 0.0f, 0.0f, 0.0f };

static const char *DirName(Direction d) {
    switch (d) {
        case DIR_NORTH: return "N";
        case DIR_EAST:  return "E";
        case DIR_SOUTH: return "S";
        case DIR_WEST:  return "W";
        default:        return "?";
    }
}

static const char *PhaseName(SearchPhase p) {
    switch (p) {
        case SEARCH_PHASE_TO_GOAL:  return "TO_GOAL";
        case SEARCH_PHASE_TO_START: return "TO_START";
        case SEARCH_PHASE_DONE:     return "DONE";
        case SEARCH_PHASE_FAILED:   return "FAILED";
        case SEARCH_PHASE_FULL:     return "FULL";
        case SEARCH_PHASE_GOAL_TOUR: return "GOAL_TOUR";
        default:                    return "?";
    }
}

// ---- ログ ----

// 全部の値 + イベント(app/run_log)。区画ごとの判断や動きはイベント(app/log_event.h)で残す。
static void SetupLogger(const char *file_name) {
    RunLog_Setup("search", file_name, SEARCH_LOG_DECIMATION);
}

static void Ev(LogEventCode code, float a, float b, float c, float d, float e) {
    Logger_Event((uint16_t)code, a, b, c, d, e);
}

static void DelayWatching(uint32_t ms);

// LED を消すときのパターン。ログの保存に失敗していたら、SD の失敗を知らせる LED(左後ろ)を残す。
static IndStatus LedIdlePattern(void) {
    return s_log_failed ? IND_LOG_ERROR : IND_NONE;
}

// 直結の LED を全部 SEARCH_LOG_SAVED_LIGHT_MS 点けて消す(SD へ保存できた合図。ModeUI_SaveLogToSD と同じ)。
static void ShowLogSaved(void) {
    Indicator_SetStatus(IND_ALL);
    DelayWatching(SEARCH_LOG_SAVED_LIGHT_MS);
    Indicator_SetStatus(LedIdlePattern());
}

// ログを SD へ流す(待ちのループの中で何度も呼ぶ。待たない)。
// 途中で書けなくなったら、SD の失敗を知らせる LED(左後ろ)を点けたままにする(走りは続ける)。
static void PollLog(void) {
    if (!s_log_file) return;
    Logger_StreamPoll();
    if (!s_log_failed && Logger_StreamFailed()) {
        s_log_failed = true;
        Indicator_SetStatus(LedIdlePattern());
    }
}

// ---- 走行の待ち ----
// フェイルセーフが発動したら止まる(戻らない)。打ち切ったら false。
// どの待ちでも、ログを SD へ流す(PollLog)。

static void CheckFailSafe(void) {
    if (FailSafe_IsTripped()) {
        // 原因をログに残し、ここまでのログを閉じてから止まる(FailSafe_Halt からは戻らない)
        Ev(LOG_EV_FAILSAFE, (float)FailSafe_GetCause(), FailSafe_GetFilteredVoltage(), 0.0f, 0.0f, 0.0f);
        App_ControlLoop_SetEnabled(false);
        if (s_log_file) {
            Timer_DelayMs(SEARCH_LOG_DECIMATION * 2u); // イベントが記録の行に入るのを待つ
            Logger_StreamEnd(NULL);
            s_log_file = false;
        }
        FailSafe_Halt();
    }
}

// 1つの直進の打ち切り[ms]。ふだんは params.h の SEARCH_STEP_TIMEOUT_MS(5 秒)。サーキット(CircuitRun_Run)だけ、
// 外周の直進が 14 区画(2520mm)あって遅い速さでは 5 秒に収まらないので、走る前に CIRCUIT_STEP_TIMEOUT_MS へ延ばす。
// 旋回の前後のオフセット(WaitTargetDistance・WaitMotionDone)は短いので、そちらは延ばさない
static uint32_t s_step_timeout_ms = SEARCH_STEP_TIMEOUT_MS;

// 目標の距離が target_mm に届くまで待つ(区画の境界で壁を読むため、遅れないよう Timer_DelayMs で待たない)。
// 目標の距離が target_mm に届くまでの見込み時間[ms](今の目標の速さで。遅いときは 50mm/s とみる)
static float MsUntil(float target_mm) {
    float rest = target_mm - App_GetTargetDistance();
    if (rest <= 0.0f) return 0.0f;
    float v = fabsf(App_GetControlDebug()->target_mm_s);
    if (v < 50.0f) v = 50.0f;
    return rest / v * 1000.0f;
}

// 時間に余裕があれば、探索の先読みを 1 つ進める(SearchPlanner_Step 1回ぶん。全面探索で最長 十数 ms かかる)。
// ahead_ms: 次に待っている所(壁を読む所など)までの見込み時間。SEARCH_LOOKAHEAD_GUARD_MS より短ければ進めない
// (計算の間はメインが止まるので、壁を読むのや次の指令を出すのが遅れないように)
static void LookaheadPoll(float ahead_ms) {
    if (!SEARCH_LOOKAHEAD_ENABLE || ahead_ms < (float)SEARCH_LOOKAHEAD_GUARD_MS) return;
    uint32_t t0 = Timer_GetMs();
    if (SearchLookahead_ComputeOne(&s_la)) s_la_compute_ms += Timer_GetMs() - t0;
}

static bool WaitTargetDistance(float target_mm) {
    uint32_t t0 = Timer_GetMs();
    while (App_GetTargetDistance() < target_mm) {
        CheckFailSafe();
        PollLog();
        LookaheadPoll(MsUntil(target_mm));
        if (Timer_GetMs() - t0 > SEARCH_STEP_TIMEOUT_MS) return false;
    }
    return true;
}

static bool WaitMotionDone(void) {
    uint32_t t0 = Timer_GetMs();
    while (!App_IsMotionDone()) {
        CheckFailSafe();
        PollLog();
        if (Timer_GetMs() - t0 > SEARCH_STEP_TIMEOUT_MS) return false;
        Timer_DelayMs(1);
    }
    return true;
}

static void DelayWatching(uint32_t ms) {
    uint32_t t0 = Timer_GetMs();
    while (Timer_GetMs() - t0 < ms) {
        CheckFailSafe();
        PollLog();
        if (App_IsMotionDone()) LookaheadPoll(1.0e6f); // 止まって待っている間は先読みを進めてよい
        Timer_DelayMs(1);
    }
}

// ---- 吸引(最短走行だけ。2026-12-12)----
// 回す: ゼロ点を測った後(PrepareStart)、制御を有効にして位置を保っている所で呼ぶ。回転が上がるまで待つ。
// 吸引ありのモデル(並進の FF の V0・B、滑りの K、旋回のこする分)もここから使う
static void SuctionOn(void) {
    // 回し始めだけ SUCTION_KICK_V で強く回してスカートを下ろす(2026-12-19。30% で回し始めると下りないため)
    App_SetFanVoltage(SUCTION_KICK_V); // 電圧一定(電池が減っても吸引が弱まらないように)
    Ev(LOG_EV_FAN_DUTY, (float)Fan_GetDutyPermille() * 0.1f, SUCTION_KICK_V, 0.0f, 0.0f, 0.0f);
    App_SetSuctionModel(true);
    printf("suction on (kick %.1f V %u ms -> %.1f V), wait %u ms\r\n", SUCTION_KICK_V, (unsigned)SUCTION_KICK_MS,
           SUCTION_FAN_V, (unsigned)SUCTION_SPINUP_MS);
    DelayWatching(SUCTION_KICK_MS);
    App_SetFanVoltage(SUCTION_FAN_V);
    Ev(LOG_EV_FAN_DUTY, (float)Fan_GetDutyPermille() * 0.1f, SUCTION_FAN_V, 0.0f, 0.0f, 0.0f);
    DelayWatching(SUCTION_SPINUP_MS - SUCTION_KICK_MS); // 合計は SUCTION_SPINUP_MS のまま
}

// 止める: ゴールに着いた所(止まって 180° を回る前)と、打ち切ったとき。回していなければ何もしない
static void SuctionOff(void) {
    if (App_GetFanVoltage() <= 0.0f) return;
    App_SetFanVoltage(0.0f);
    App_SetSuctionModel(false);
    Ev(LOG_EV_FAN_DUTY, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}

// ---- 動き ----
// ref_mm: 機体の基準点(今いる真ん中、または次に壁を読む境界)の目標の距離。
// 距離は目標の距離の絶対値で決めるので、壁を読む・経路を計算する間に進んだ分が積み重ならない。
// 壁で位置を直す補正(尻当て・壁切れ・前壁)はやめた(2026-11-04)ので、走りの始めから目標の距離を積むだけ。

typedef struct {
    float ref_mm;
    bool at_center;
} DrivePos;

// 今の速さのまま(または止まった状態から)、目標の距離が target_mm になる所まで直進する。
static void StartStraightToV(float target_mm, float v_max, float v_end, float accel) {
    float d = target_mm - App_GetTargetDistance();
    if (d < 1.0f) d = 1.0f;
    App_StartStraight(d, v_max, v_end, accel);
}

// 探索の速さで直進する(最高速度は探索の直進の速さ。終わりの速さの方が速ければ、それに合わせる)
static void StartStraightTo(float target_mm, float v_end) {
    float v_max = (v_end > s_search_v) ? v_end : s_search_v;
    StartStraightToV(target_mm, v_max, v_end, s_search_accel);
}

// 小回りの速さのまま直進する(曲がる前後のオフセット)
static void StartTurnStraightTo(float target_mm) {
    StartStraightToV(target_mm, s_search_turn_v, s_search_turn_v, s_search_accel);
}

// 真ん中で止まる(既に真ん中にいれば何もしない。BlueEyes の half_sectionD)。追記の時間が来ていれば追記する。
static bool StopAtCenter(DrivePos *dp) {
    if (dp->at_center) return true;
    App_SetWallControl(false); // 半区画では横壁追従を使わない(BlueEyes の half_sectionD と同じ)
    dp->ref_mm += HALF_SECTION_MM;
    Ev(LOG_EV_STOP_CENTER, dp->ref_mm, 0.0f, 0.0f, 0.0f, 0.0f);
    StartStraightTo(dp->ref_mm, 0.0f);
    if (!WaitMotionDone()) return false;
    dp->at_center = true;
    return true;
}

// 回れなくなって打ち切られたら(App_ConsumePivotStuck。params.h の PIVOT_STUCK_*)、PIVOT_STUCK_BACK_MM 下がってから
// 残りを 1 回だけ回り直す(2026-12-20、ユーザーの決定「下がってやり直す」)。終わりの目標の向きは最初に決めた所
// (回り始めの目標の向き + angle_deg)なので、回り直した後の向きの基準はずれない。2 回目も回れなければ false。
// 下がった分の目標の距離(PIVOT_STUCK_BACK_MM)は戻さない(この後の前壁合わせや直進の補正で直す)
static bool Pivot(float angle_deg) {
    DelayWatching(SEARCH_TURN_WAIT_MS);
    float final_ref = App_GetAngleRef_deg() + angle_deg;
    App_StartPivot(angle_deg, SEARCH_TURN_OMEGA_DPS, SEARCH_TURN_ALPHA_DPS2);
    if (!WaitMotionDone()) return false;
    if (App_ConsumePivotStuck()) {
        printf("pivot stuck: back %.0f mm and retry\r\n", PIVOT_STUCK_BACK_MM);
        App_StartStraight(-PIVOT_STUCK_BACK_MM, PIVOT_STUCK_BACK_V, 0.0f, SEARCH_ACCEL_MM_S2);
        if (!WaitMotionDone()) return false;
        DelayWatching(SEARCH_TURN_WAIT_MS);
        float rest = final_ref - App_GetAngleRef_deg();
        Ev(LOG_EV_PIVOT_STUCK, App_GetAngleRef_deg(), App_GetGyroAngle_deg(), rest, 1.0f, 0.0f);
        App_StartPivot(rest, SEARCH_TURN_OMEGA_DPS, SEARCH_TURN_ALPHA_DPS2);
        if (!WaitMotionDone()) return false;
        if (App_ConsumePivotStuck()) return false; // 2 回目も回れない
    }
    DelayWatching(SEARCH_TURN_WAIT_MS);
    return true;
}

// 真ん中で前の壁に向いて止まっている所で、前の壁で前後と向きを合わせる。合わせた所を区画の真ん中とする
static bool FrontAlign(DrivePos *dp) {
    DelayWatching(SEARCH_TURN_WAIT_MS);
    App_StartFrontAlign();
    if (!WaitMotionDone()) return false;
    dp->ref_mm = App_GetTargetDistance();
    return true;
}

// 止まったまま、目標の位置に対する2次元の前後のずれが小さくなるのを待つ(エンコーダとジャイロで見たずれ。壁は使わない)。
// 位置のループはいつも2次元の前後のずれを消そうとしているので、待つだけでその分前後に動く。
// 90° 回った後なら、それまでの横のずれを消すことになる。目標の距離は動かさないので、dp->ref_mm(区画の真ん中)はそのまま
static bool AlongSync(void) {
    DelayWatching(SEARCH_TURN_WAIT_MS);
    Ev(LOG_EV_ALONG_SYNC, App_GetPositionError(), App_GetLateralError(), 0.0f, 0.0f, 0.0f);
    uint32_t t0 = Timer_GetMs();
    while (fabsf(App_GetPositionError()) > ALONG_SYNC_TOL_MM) {
        CheckFailSafe();
        PollLog();
        if (Timer_GetMs() - t0 > ALONG_SYNC_TIMEOUT_MS) break; // 小さくならなくても次へ進む
        Timer_DelayMs(1);
    }
    return true;
}

// 真ん中で 180° 向きを変える(探索の行き止まり・ゴール・スタート、最短走行のゴール)。真ん中にいること。
// 前壁合わせを切っているとき(SEARCH_FRONT_ALIGN_ENABLE 0): 前後のずれを消す → 左へ 90° → 前後のずれ(それまでの横のずれ)
// を消す → 左へ 90°
// (SEARCH_TURN_BACK_SPLIT 0 なら、その場で 180° 回るだけ)。
// 前壁合わせを使うとき: walls は今の区画の壁(今の向きから見て)。超信地旋回で位置がずれて壁に当たらないよう(2026-11-04)、
// 前の壁で合わせる → 横の壁のほうへ 90° → その壁(前になる)で合わせる → 90°(横の壁は左を先に使う)。
// 壁がない所は合わせを飛ばす(どこにも壁がなければ、その場で 180° 回るだけ)。
// 探索で 180° の前壁合わせを選んだとき(CORR_FALIGN)も、前壁合わせを使う。
// 回る向きは、180° のたびに左・右を入れ替える(2026-11-07。いつも左だと、ジャイロの倍率のずれが回った量だけたまる。
// search_0044〜0047 では 180° で左回りが 1440° たまり、横壁追従が直した向きが 2° まで育った。前壁合わせで横の壁が
// 片側にしかないときは、その壁のほうへ回る)。向きは走りの始め(StartRunBegin)で左に戻す
static bool s_turn_back_left = true;

// 横の壁に寄っているときは、寄っていない側へ回る(2026-11-07。寄っている側へ回ると、その側の前の角が壁に当たって回れない。
// search_0081 は L 705 で左へ、search_0091 は R 600 で右へ回って止まった)。横の壁センサーが真ん中の基準(WALL_REF_L/R)より
// TURN_BACK_AVOID_COUNTS 以上大きい側を「寄っている側」とし、両方ならより大きい側。どちらでもなければ左右交互の向き。
// 壁の有無は見ない(壁がなければ値は小さいので寄っている側にならない。最短走行のゴールのように壁の観測がない所でも使える)
static float TurnBackDir(float alt_dir) {
    float near_l = (float)ad_l - (float)WALL_REF_L;
    float near_r = (float)ad_r - (float)WALL_REF_R;
    if (near_l < TURN_BACK_AVOID_COUNTS && near_r < TURN_BACK_AVOID_COUNTS) return alt_dir;
    return (near_l > near_r) ? -1.0f : 1.0f; // 左に寄っていれば右へ、右に寄っていれば左へ
}

static bool TurnBack(DrivePos *dp, WallObservation walls) {
    float dir = TurnBackDir(s_turn_back_left ? 1.0f : -1.0f); // + 左
    s_turn_back_left = !s_turn_back_left;
    if (!SEARCH_FRONT_ALIGN_ENABLE && !(s_search_corr & CORR_FALIGN)) {
        if (!SEARCH_TURN_BACK_SPLIT) return Pivot(180.0f * dir);
        return AlongSync() && Pivot(90.0f * dir) && AlongSync() && Pivot(90.0f * dir);
    }
    if (walls.front && !FrontAlign(dp)) return false;
    float side = (walls.left && walls.right) ? 90.0f * dir : walls.left ? 90.0f : walls.right ? -90.0f : 0.0f;
    if (side == 0.0f) return Pivot(180.0f * dir);
    return Pivot(side) && FrontAlign(dp) && Pivot(side);
}

// 壁を見ない 180°(最短走行のゴール。壁の観測を持っていない)
static bool TurnBackNoWalls(DrivePos *dp) {
    WallObservation none = { false, false, false };
    return TurnBack(dp, none);
}

// 走り始め: 機体は後ろの壁に尾を付けて手で置く(押し当てはしない。2026-11-04)。
// そこから SEARCH_START_FRONT_MM 進んだ所を区画の真ん中とする。横の位置と向きは置いたまま。
static bool StartSequence(DrivePos *dp) {
    dp->ref_mm += SEARCH_START_FRONT_MM;
    StartStraightTo(dp->ref_mm, 0.0f);
    if (!WaitMotionDone()) return false;
    dp->at_center = true;
    return true;
}

// ---- 区画の真ん中で回る(RUN の SEARCH_SPIN。壁センサーのモデル用)----
static bool s_spin_cells = false;              // 初めて入った区画ごとに真ん中で回るか(SearchSpin_Run のときだけ)
static bool s_spun[MAZE_SIZE][MAZE_SIZE];      // もう回った区画

static bool SpinAndWait(float angle_deg) {
    App_StartPivot(angle_deg, SENSOR_SPIN_OMEGA_DPS, SENSOR_SPIN_ALPHA_DPS2);
    // 打ち切りは見積もり(台形: 角度/ω + ω/α)の2倍
    float t = fabsf(angle_deg) / SENSOR_SPIN_OMEGA_DPS + SENSOR_SPIN_OMEGA_DPS / SENSOR_SPIN_ALPHA_DPS2;
    uint32_t limit_ms = (uint32_t)(t * 2000.0f);
    uint32_t t0 = Timer_GetMs();
    while (!App_IsMotionDone()) {
        CheckFailSafe();
        PollLog();
        if (Timer_GetMs() - t0 > limit_ms) return false;
        Timer_DelayMs(1);
    }
    return true;
}

// pos の真ん中で止まり、左に SENSOR_SPIN_ANGLE_DEG 回ってから右に同じだけ回って元の向きに戻る。
// 区画の壁(4方向とも分かっていること)をイベントに残す。打ち切ったら false
static bool SpinAtCenter(DrivePos *dp, MazePos pos, Direction heading) {
    if (!StopAtCenter(dp)) return false;
    uint8_t walls = 0;
    for (uint8_t d = 0; d < 4u; d++) {
        if (WallMap_HasWall(&s_map, pos, (Direction)d, WALL_VIEW_KNOWN)) walls |= (uint8_t)(1u << d);
    }
    Ev(LOG_EV_SENSOR_SPIN, (float)pos.x, (float)pos.y, (float)heading, (float)walls, 0.0f);
    DelayWatching(SEARCH_SPIN_HOLD_MS);
    if (!SpinAndWait(+SENSOR_SPIN_ANGLE_DEG)) return false;
    DelayWatching(SEARCH_SPIN_HOLD_MS);
    Ev(LOG_EV_SENSOR_SPIN, (float)pos.x, (float)pos.y, (float)heading, (float)walls, 1.0f);
    if (!SpinAndWait(-SENSOR_SPIN_ANGLE_DEG)) return false;
    Ev(LOG_EV_SENSOR_SPIN, (float)pos.x, (float)pos.y, (float)heading, (float)walls, 2.0f);
    DelayWatching(SEARCH_SPIN_HOLD_MS);
    return true;
}

static WallObservation ReadWalls(WallSensorValues *sv) {
    sv->l = ad_l;
    sv->fl = ad_fl;
    sv->fr = ad_fr;
    sv->r = ad_r;
    WallObservation obs = WallSense_Judge(*sv);

    // BlueEyes の get_wall と同じく、見えた壁を直結の LED に出す
    IndStatus leds = LedIdlePattern();
    if (obs.front) leds |= IND_WALL_FRONT;
    if (obs.left) leds |= IND_WALL_LEFT;
    if (obs.right) leds |= IND_WALL_RIGHT;
    Indicator_SetStatus(leds);
    return obs;
}

// ---- 壁切れ補正(探索で壁の補正を選んだとき)----
// 直進中に新しい壁切れがあれば、その位置から、目標の距離の基準(境界の位置)のずれを求める。
// boundary0 は、この直進で通る境界のうち最初のもの(目標の距離)。壁切れは、どれかの境界を
// WALL_EDGE_POS_L/R_MM 過ぎた所で起きるはずなので、一番近い境界からのずれを補正の量にする。
// 補正したら true を返し、*corr にその量を書く(+ なら機体は思っていたより後ろにいる → 先の基準を先へ)。
typedef struct {
    uint32_t seq;     // 見た壁切れの数(App_GetWallEdge)
    float boundary0;  // 最初の境界の目標の距離(補正するたびに一緒にずらす)
} EdgeCorr;

static void EdgeCorr_Begin(EdgeCorr *ec, float boundary0) {
    ec->seq = App_GetWallEdge(NULL, NULL);
    ec->boundary0 = boundary0;
}

static bool EdgeCorr_Check(EdgeCorr *ec, float *corr) {
    uint8_t side;
    float pos;
    uint32_t seq = App_GetWallEdge(&side, &pos);
    if (seq == ec->seq) return false;
    ec->seq = seq;
    // 壁が切れる位置は左右で違う(side: 0 左, 1 右)
    float edge_mm = (side == 1u) ? WALL_EDGE_POS_R_MM : WALL_EDGE_POS_L_MM;
    // 一番近い境界(boundary0 + 1区画 × k)を選ぶ
    float k = floorf((pos - edge_mm - ec->boundary0) / SECTION_MM + 0.5f);
    if (k < 0.0f) k = 0.0f;
    float expected = ec->boundary0 + k * SECTION_MM + edge_mm;
    float c = pos - expected;
    if (c > WALL_EDGE_WINDOW_MM || c < -WALL_EDGE_WINDOW_MM) return false; // 予想から外れすぎ(使わない)
    if (c > WALL_EDGE_MAX_CORR_MM) c = WALL_EDGE_MAX_CORR_MM;
    if (c < -WALL_EDGE_MAX_CORR_MM) c = -WALL_EDGE_MAX_CORR_MM;
    Ev(LOG_EV_EDGE_CORR, (float)side, c, expected, pos, 0.0f);
    App_AddAlongCorrection(c);
    ec->boundary0 += c;
    *corr = c;
    return true;
}

// 目標の距離が *target − before に届くまで待つ。途中の壁切れで *target を直す(探索の1区画の直進用)。
// 直したら、*target − before(壁を読む所)で v_end になるようにプロファイルを今の速さから引き直す。
static bool WaitTargetDistanceEdge(float *target, EdgeCorr *ec, float before, float v_end) {
    uint32_t t0 = Timer_GetMs();
    while (App_GetTargetDistance() < *target - before) {
        CheckFailSafe();
        PollLog();
        LookaheadPoll(MsUntil(*target - before));
        float c;
        if (EdgeCorr_Check(ec, &c)) {
            *target += c;
            StartStraightTo(*target - before, v_end);
        }
        if (Timer_GetMs() - t0 > SEARCH_STEP_TIMEOUT_MS) return false;
    }
    return true;
}

// 次の境界へ向かい、境界の SEARCH_WALL_READ_BEFORE_MM 手前で壁を読む(真ん中からなら半区画加速 =
// BlueEyes の half_sectionA、境界からなら1区画 = one_sectionU)。読んだ後も機体は同じ速さで境界へ進み続け、
// その間に次の動きを決める(dp->ref_mm は境界の位置のまま)。
// 横壁追従・壁切れ補正を選んだときは、境界から境界への直進の間だけ使う(真ん中からの半区画加速では使わない)。
static bool GoToNextBoundary(DrivePos *dp, uint8_t cells, WallObservation *obs, WallSensorValues *sv) {
    bool edge = (s_search_corr & CORR_EDGE) && !dp->at_center;
    float boundary0 = dp->ref_mm; // 境界から走るなら、今いる境界
    App_SetWallControl((s_search_corr & CORR_WALL) && !dp->at_center);
    dp->ref_mm += dp->at_center ? HALF_SECTION_MM + SECTION_MM * (float)(cells - 1)
                                : SECTION_MM * (float)cells;
    // 壁を読む所(境界の SEARCH_WALL_READ_BEFORE_MM 手前)までに小回りの速さにしておく。曲がるかどうかはそこで決まり、
    // すぐ曲がり始めることがあるので、そこからでは減速が間に合わない(2026-10-08 に、境界で小回りの速さに
    // なるようにしていたら、読む所ではまだ速く、300mm/s 用の角速度のまま 370mm/s で曲がって壁に寄った)。
    // 読んだ後は、次の指令が出るまで小回りの速さのまま進む。
    StartStraightTo(dp->ref_mm - SEARCH_WALL_READ_BEFORE_MM, s_search_turn_v);
    if (edge) {
        // 境界から境界へ走る間は、壁切れで次の境界の位置を直す
        EdgeCorr ec;
        EdgeCorr_Begin(&ec, boundary0);
        if (!WaitTargetDistanceEdge(&dp->ref_mm, &ec, SEARCH_WALL_READ_BEFORE_MM, s_search_turn_v)) return false;
    } else {
        if (!WaitTargetDistance(dp->ref_mm - SEARCH_WALL_READ_BEFORE_MM)) return false;
    }
    *obs = ReadWalls(sv);
    App_SetWallControl(false); // 次の動き(曲がる・止まる・まとめて走る)には持ち越さない
    dp->at_center = false;
    return true;
}

// ---- スラローム(小回り 90°)----
// 境界の手前で壁を読んで「曲がる」と決まったら、止まらずに 前のオフセット → 曲がる → 後ろのオフセット で
// 隣の区画の境界へ進み、その手前で壁を読む(SEARCH_WALL_READ_BEFORE_MM)。オフセットは SearchRun_Run の最初に計算する。
static float s_slalom_pre_mm = 0.0f;
static float s_slalom_post_mm = 0.0f;
static bool s_search_slalom = true; // 探索で曲がるとき、スラローム(true)か超信地旋回(false)か。走る前に選ぶ

static float s_slalom_omega_dps = SLALOM_OMEGA_DPS; // 選んだ速さに合わせた角速度・角加速度
static float s_slalom_alpha_dps2 = SLALOM_ALPHA_DPS2;
static RunProfile s_known_prof; // 探索の既知の区間をまとめて走るときの速さ(ComputeSlalomOffsets で計算する)
static RunProfile ComputeFastTurns(void);

static void ComputeSlalomOffsets(void) {
    SlalomParams p = {
        .v_mm_s = SLALOM_V_MM_S,
        .omega_dps = SLALOM_OMEGA_DPS,
        .alpha_dps2 = SLALOM_ALPHA_DPS2,
        .angle_deg = 90.0f,
    };
    Slalom_ScaleToSpeed(&p, s_search_turn_v); // 選んだ速さでも同じ形で曲がる
    s_slalom_omega_dps = p.omega_dps;
    s_slalom_alpha_dps2 = p.alpha_dps2;
    // 前後のオフセットは、スリップなどのずれのモデルから選んだ速さに合わせて計算する(params.h の SLALOM_SLIP_*)
    SlalomOffsets o = Slalom_SmallTurnOffsets(&p);
    s_slalom_pre_mm = o.pre_mm;
    s_slalom_post_mm = o.post_mm;
    printf("slalom: v=%.0f omega=%.0f alpha=%.0f -> pre %.1f (adj %+.1f) post %.1f (adj %+.1f) mm\r\n",
           p.v_mm_s, p.omega_dps, p.alpha_dps2, s_slalom_pre_mm, o.pre_adj_mm, s_slalom_post_mm, o.post_adj_mm);

    // 既知の区間をまとめて走るとき(TryKnownRun)の設定。最短走行の部品を使うので、その変数に探索の値を入れる
    // (最短走行は走る前に自分の値を入れ直すので、探索・帰り道の始めにここで上書きしてよい)。
    // 直進の最高速度は、探索の直進の速さとスラロームの速さの速い方(終わりの速さより遅いと、その速さまで上げられない)
    s_fast_v = (s_search_v > s_search_turn_v) ? s_search_v : s_search_turn_v;
    s_fast_accel = SEARCH_KNOWN_ACCEL_MM_S2;
    s_fast_decel = 0.0f; // 減速度は加速度から決める(速度帯の最短走行の値を、帰り道の既知の区間に残さない)
    s_fast_small_v = s_search_turn_v;
    s_known_prof = ComputeFastTurns();
}

// 境界にいる(走っている)ときに呼ぶ。距離で決めた曲がり始めの位置(start)まで、小回りの速さ v で進んで待つ。
// 前の壁で曲がり始めをずらす前壁補正はやめた(2026-11-04)。打ち切ったら false(最短走行・既知の区間も同じ待ち方をする)。
static bool WaitSlalomStartV(float start, float v, float accel) {
    StartStraightToV(start, v, v, accel);
    return WaitTargetDistance(start);
}

// 小回りの前壁補正(探索で壁の補正を選び、曲がる区画に前の壁があるとき)。距離で決めた曲がり始め(start)の前後
// SLALOM_FRONT_WINDOW_MM の間で、FL + FR が SLALOM_FRONT_REF_SUM に届いた瞬間まで待つ。届かなければ範囲の終わりまで待つ。
// 曲がり始めを動かした量(+ なら距離で決めた所より先で曲がった = 思っていたより後ろにいた)を
// LOG_EV_FRONT_TRIG と corr_along に残す。打ち切ったら false
static bool WaitSlalomStartFront(float start, float v, float accel) {
    float lo = start - SLALOM_FRONT_WINDOW_MM;
    float hi = start + SLALOM_FRONT_WINDOW_MM;
    StartStraightToV(hi, v, v, accel); // 範囲の終わりまで同じ速さで進めておく
    if (!WaitTargetDistance(lo)) return false;
    uint32_t t0 = Timer_GetMs();
    bool by_sensor = false;
    uint32_t sum = 0;
    while (App_GetTargetDistance() < hi) {
        CheckFailSafe();
        PollLog();
        sum = (uint32_t)ad_fl + ad_fr;
        if ((float)sum >= SLALOM_FRONT_REF_SUM) {
            by_sensor = true;
            break;
        }
        if (Timer_GetMs() - t0 > SEARCH_STEP_TIMEOUT_MS) return false;
    }
    float diff = App_GetTargetDistance() - start;
    Ev(LOG_EV_FRONT_TRIG, diff, (float)sum, by_sensor ? 1.0f : 0.0f, 0.0f, 0.0f);
    App_AddAlongCorrection(diff);
    return true;
}

static bool SlalomTurn(DrivePos *dp, bool right, WallObservation *obs, WallSensorValues *sv) {
    App_SetWallControl(false); // 曲がる区画では横壁追従を使わない
    Ev(LOG_EV_TURN_KIND, 0.0f, right ? 1.0f : 0.0f, s_slalom_pre_mm, s_slalom_post_mm, 0.0f);
    float start = dp->ref_mm + s_slalom_pre_mm;
    if ((s_search_corr & CORR_SFRONT) && obs->front) { // obs はこの(曲がる)区画の壁
        if (!WaitSlalomStartFront(start, s_search_turn_v, s_search_accel)) return false;
    } else {
        if (!WaitSlalomStartV(start, s_search_turn_v, s_search_accel)) return false;
    }
    App_StartSlalom(right ? -90.0f : 90.0f, s_slalom_omega_dps, s_slalom_alpha_dps2);
    if (!WaitMotionDone()) return false;
    // 曲がっている間の道のりも目標の距離に足されているので、曲がり終わった所から後ろのオフセットぶん進む
    dp->ref_mm = App_GetTargetDistance() + s_slalom_post_mm;
    StartTurnStraightTo(dp->ref_mm);
    // 次の境界の SEARCH_WALL_READ_BEFORE_MM 手前で壁を読む(GoToNextBoundary と同じ。dp->ref_mm は境界の位置のまま)
    if (!WaitTargetDistance(dp->ref_mm - SEARCH_WALL_READ_BEFORE_MM)) return false;
    *obs = ReadWalls(sv);
    dp->at_center = false;
    return true;
}

// 真ん中で 180° 回った後の、今いる区画の壁(新しい向きから見た前・右・左)を地図から作る。
// 次の Step はこの壁を地図に書き込むので、センサーで見ていない向きの壁を壊さないようにする。
static WallObservation WallsFromMap(MazePos pos, Direction heading) {
    WallObservation obs = {
        .front = WallMap_HasWall(&s_map, pos, heading, WALL_VIEW_SEARCH),
        .right = WallMap_HasWall(&s_map, pos, Dir_Turn(heading, 1), WALL_VIEW_SEARCH),
        .left = WallMap_HasWall(&s_map, pos, Dir_Turn(heading, -1), WALL_VIEW_SEARCH),
    };
    return obs;
}

static void Record(MazePos pos, Direction heading, WallObservation obs, WallSensorValues sv,
                   Action act, uint32_t plan_ms) {
    if (s_event_count >= SEARCH_EVENT_MAX) return;
    SearchEvent *e = &s_events[s_event_count++];
    e->pos = pos;
    e->heading = (uint8_t)heading;
    e->walls = (uint8_t)((obs.front ? 1u : 0u) | (obs.right ? 2u : 0u) | (obs.left ? 4u : 0u));
    e->action = act.type;
    e->plan_ms = (uint8_t)((plan_ms > 255u) ? 255u : plan_ms);
    e->l = sv.l;
    e->fl = sv.fl;
    e->fr = sv.fr;
    e->r = sv.r;
    Ev(LOG_EV_STEP, (float)pos.x, (float)pos.y, (float)heading, (float)e->walls, (float)act.type);
    Ev(LOG_EV_STEP_INFO, (float)plan_ms, (float)sv.l, (float)sv.fl, (float)sv.fr, (float)sv.r);
}

static void PrintResult(const MazePos *goals, uint8_t goal_count) {
    printf("---- search log: %u cells ----\r\n", s_event_count);
    printf(" #   x y h  F R L  action   plan   L    FL   FR   R\r\n");
    for (uint16_t i = 0; i < s_event_count; i++) {
        const SearchEvent *e = &s_events[i];
        printf("%3u  %u %u %s  %c %c %c  %-10s %3ums %4u %4u %4u %4u\r\n",
               i, e->pos.x, e->pos.y, DirName((Direction)e->heading),
               (e->walls & 1u) ? 'W' : '.', (e->walls & 2u) ? 'W' : '.', (e->walls & 4u) ? 'W' : '.',
               Action_Name((ActionType)e->action), e->plan_ms, e->l, e->fl, e->fr, e->r);
    }
    printf("phase: %s\r\n", PhaseName(s_planner.phase));
    MazePrint_Map(&s_map, NULL, &s_planner.pos, s_planner.heading, goals, goal_count);
}

bool MazeRun_StartSequence(void) {
    DrivePos dp = { .ref_mm = App_GetTargetDistance(), .at_center = true };
    return StartSequence(&dp);
}

// 32bit の値の上位・下位 16bit(イベントの値は CSV で有効数字6桁なので分けて入れる)
static float Hi16(uint32_t v) { return (float)(v >> 16); }
static float Lo16(uint32_t v) { return (float)(v & 0xFFFFu); }

// 今の起動のリセットの原因と、その前の HardFault の記録をログに残す(止まった原因を後から調べるため)
static void LogBootInfo(void) {
    const FaultDiagInfo *b = FaultDiag_GetBootInfo();
    Ev(LOG_EV_BOOT, (float)b->reset_flags, b->had_fault ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
    if (b->had_fault) {
        Ev(LOG_EV_FAULT_PC, Hi16(b->pc), Lo16(b->pc), Hi16(b->lr), Lo16(b->lr), 0.0f);
        Ev(LOG_EV_FAULT_REG, Hi16(b->cfsr), Lo16(b->cfsr), Hi16(b->hfsr), Hi16(b->bfar), Lo16(b->bfar));
    }
}

// 長い走行のモード(LongLogRun_Run)で今走っているのが何番目か(ログの LOG_EV_LONG_RUN 用)。そのモードでなければ 0
static uint16_t s_long_index = 0;
static uint8_t s_long_part = 0;
static uint8_t s_long_step = 0;
static float s_long_v = 0.0f;
static float s_long_v_turn = 0.0f;
// 速度帯の最短走行(FastBands_Run)で今走っている速度帯(1〜)と、何本目か・全部で何本か。そのモードでなければ 0
static uint8_t s_band = 0;
static uint16_t s_band_no = 0;
static uint16_t s_band_total = 0;

// 走り出す前の準備(探索・最短走行・帰り道で共通): 制御を有効にし、記録を始める。今いる所(区画の真ん中)が基準になる。
static void StartRunBegin(DrivePos *dp) {
    s_turn_back_left = true; // 180° の向きは、走りごとに左から始める(TurnBack)
    App_SetPositionHold(true);
    App_SetWallControl(false); // 横壁追従を使うのは、壁の補正を選んだときの境界から境界への直進の間だけ
    App_SetLateralControl(!(s_search_corr & CORR_LAT_OFF)); // 探索で切ると選んだときだけ切る(ほかの走りは使う)
    App_SetLateralInTurn((s_search_corr & CORR_LAT_TURN) != 0u); // 最短走行で選んだときだけ、曲線の最中も効かせる
    Logger_Start(); // ここから記録(手かざしで始めた走りの始まり)
    Ev(LOG_EV_MODE, (float)ModeUI_CurrentMode(), 0.0f, 0.0f, 0.0f, 0.0f);
    Ev(LOG_EV_RUN_TYPE, s_run_type, s_run_kind, 0.0f, 0.0f, 0.0f);
    if (s_run_kind == 1.0f) { // 最短走行: 経路のコスト・見積もりの時間・指令の数
        Ev(LOG_EV_ROUTE, s_route_cost, s_route_est, (float)s_route_count, s_run_type, 0.0f);
    }
    Ev(LOG_EV_HAND_START, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    Ev(LOG_EV_GYRO_RECAL, s_gyro_offset, 0.0f, 0.0f, 0.0f, 0.0f);
    LogBootInfo();
    if (s_run_kind == 1.0f) {
        Ev(LOG_EV_FAST_PARAMS, s_fast_v, s_fast_accel, s_fast_small_v, s_run_type, FastDecel());
        Ev(LOG_EV_FAST_LARGE, s_fast_large90_v, s_fast_large180_v, (float)s_search_corr,
           s_fast_suction ? SUCTION_FAN_V : 0.0f, 0.0f);
    } else {
        Ev(LOG_EV_SEARCH_PARAMS, s_search_v, s_search_turn_v, s_search_accel, s_search_slalom ? 1.0f : 0.0f,
           (float)s_search_corr);
        Ev(LOG_EV_SEARCH_MODE, (float)s_search_map, (float)s_search_scope,
           (s_search_algo == SEARCH_ALGO_ADACHI) ? 2.0f : 1.0f, 0.0f, 0.0f);
    }
    if (s_long_index > 0) {
        Ev(LOG_EV_LONG_RUN, (float)s_long_index, (float)s_long_part, (float)s_long_step, s_long_v, s_long_v_turn);
    }
    if (s_band > 0) {
        Ev(LOG_EV_FAST_BAND, (float)s_band, (float)s_band_no, (float)s_band_total, 0.0f, 0.0f);
    }
    App_SetTargetVelocity(0.0f);
    App_ControlLoop_SetEnabled(true);
    // 吸引ありの最短走行: 位置を保ったままファンを回して待つ(ゼロ点は PrepareStart でファンを止めて測ってある)
    if (s_fast_suction && s_run_kind == 1.0f) SuctionOn();

    dp->ref_mm = 0.0f;
    dp->at_center = true;
}

// 走り出す前の準備(探索・最短走行で共通): StartRunBegin の後、後ろの壁に付けて置いた所から真ん中へ進む。
static bool StartRun(DrivePos *dp) {
    StartRunBegin(dp);
    return StartSequence(dp);
}

// ゴールの真ん中で止まっている間に、行きの地図を flash に残す(帰りで止まっても、行きの地図が残るように。2026-11-06)。
// flash を消している間(1〜2 秒ほど。確かめていない)は CPU が止まり、制御の割り込みも回らないので、
// 先にモーターの出力だけを 0 にしておく(制御を無効にすると目標の距離・位置が 0 に戻るので、無効にはしない)。
// 止まっている間は LED を全部点ける(今までのゴールの合図と同じ)
static void SaveMapAtGoal(void) {
    Indicator_SetStatus(IND_ALL);
    DelayWatching(SEARCH_TURN_WAIT_MS); // 止まりきるのを待つ
    App_SetOutputPaused(true);
    DelayWatching(2); // 出力 0 の tick が1回は回るように
    bool saved = Flash_WriteUserData(&s_map, sizeof(s_map));
    App_SetOutputPaused(false);
    Ev(LOG_EV_MAP_SAVED, saved ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    // ゴールの音は flash に書いた後に鳴らす(書いている間は SysTick も止まり、鳴っている音が切れずに続くため)
    if (saved) {
        Sound_Finish();
    } else {
        Sound_Error();
    }
    DelayWatching(SEARCH_TURN_WAIT_MS);
    Indicator_SetStatus(LedIdlePattern());
}

// 斜めのコストの経路の作業領域(約 22KB)。全面探索の最短経路の候補(SEARCH_FULL_DIAG)と、最短走行の DIAG の経路で使う
// (同時には使わない)
static DiagRouteSolver s_diag_solver;

// 全面探索にする(SearchPlanner_StartFull)。SEARCH_FULL_DIAG なら、確かめる最短経路の候補を斜めのコストで選ぶ
static void StartFullSearch(void) {
    SearchPlanner_StartFull(&s_planner);
    if (SEARCH_FULL_DIAG) {
        s_planner.full_diag = &s_diag_solver;
        s_planner.full_diag_cell_x10 = MAZE_COST_DIAG_CELL_X10;
    }
}

static bool SearchLoop(const DrivePos *dp_start, WallObservation obs, WallSensorValues sv);
static bool TryKnownRun(DrivePos *dp, MazePos c0, Direction h0, WallObservation *obs, WallSensorValues *sv,
                        bool *used);

// 1回の探索(往復: スタート → ゴール → スタート、片道: スタート → ゴール、
// 全面: 最短経路になりうる区画を回る → スタート。logic/maze/search_planner.h)。打ち切ったら false。
// 地図は、初期化(SEARCH_MAP_NEW)か、flash に残した地図に重ねる(SEARCH_MAP_CONTINUE)。
static bool RunSearch(SearchAlgo algo, const MazePos *goals, uint8_t goal_count) {
    MazePos start = { MAZE_START_X, MAZE_START_Y };
    if (s_search_map == SEARCH_MAP_CONTINUE) {
        if (!Flash_ReadUserData(&s_map, sizeof(s_map))) {
            printf("no map in flash: start from an empty map\r\n");
            WallMap_Init(&s_map);
        }
    } else {
        WallMap_Init(&s_map);
    }
    SearchPlanner_Init(&s_planner, &s_map, algo, start, DIR_NORTH, goals, goal_count);
    s_search_algo = algo;
    // 往復探索: ゴールの区画が2つ以上なら、ゴールで止まって 180° 回らず、ゴールの区画を全部回ってから戻る
    // (超信地旋回でずれるため。2026-11-06)
    s_planner.goal_tour = (s_search_scope == SEARCH_SCOPE_ROUND);
    s_event_count = 0;
    memset(s_spun, 0, sizeof(s_spun));
    if (s_search_scope == SEARCH_SCOPE_FULL) {
        // 全面探索: 先にゴールへ向かい、ゴールの真ん中で止まって地図を残してから(180° は回らない)、
        // 最短経路が決まったらスタートへ戻る(段階 TO_GOAL → FULL → TO_START → DONE)
        StartFullSearch();
    }

    DrivePos dp;
    if (!StartRun(&dp)) return false;

    // スタート区画は、決まりで左右に壁があり前は開いている
    // (BlueEyes はセンサーで読んで前の壁を消しているが、yuho の斜め前のセンサーは真ん中では
    //  隣の区画の入り口を見ているので、スタート区画の壁は決まりで入れる)
    WallObservation obs = { .front = false, .right = true, .left = true };
    WallSensorValues sv = { 0, 0, 0, 0 };
    return SearchLoop(&dp, obs, sv);
}

// 探索の繰り返し(壁を読む → 次の動きを決める → 動く)。s_planner の今の位置・向き・段階から始め、
// スタートに着いて段階が DONE になったら true(打ち切った・行けなかったら false)。
// dp_start: 今いる所(制御を有効にした後)、obs / sv: 今いる区画の壁(プランナーに最初に渡す)。
static bool SearchLoop(const DrivePos *dp_start, WallObservation obs, WallSensorValues sv) {
    DrivePos dp = *dp_start;
    SearchLookahead_Init(&s_la, s_la_slots, &s_la_base);
    while (1) {
        MazePos pos = s_planner.pos;
        Direction heading = s_planner.heading;
        uint32_t t0 = Timer_GetMs();
        SearchPhase phase_before = s_planner.phase;
        // 先読みしてあれば写し戻すだけ(Step と同じ結果)。無ければ(求め終えていない・プランナーが動かされた)ふつうに Step
        Action act;
        uint8_t la_ready = (uint8_t)__builtin_popcount(s_la.ready_mask);
        uint8_t la_likely = s_la.likely_count;
        bool la_taken = SEARCH_LOOKAHEAD_ENABLE && SearchLookahead_Take(&s_la, &s_planner, obs, &act);
        if (!la_taken) act = SearchPlanner_Step(&s_planner, obs);
        Record(pos, heading, obs, sv, act, Timer_GetMs() - t0);
        if (SEARCH_LOOKAHEAD_ENABLE) {
            Ev(LOG_EV_LOOKAHEAD, la_taken ? 1.0f : 0.0f, (float)la_ready, (float)la_likely, (float)s_la_compute_ms, 0.0f);
        }
        // 次の区画の先読みを始める(プランナーは次に壁を読む区画・向きになっている)。進めるのは待っている間(LookaheadPoll)
        SearchLookahead_Begin(&s_la, &s_planner);
        s_la_compute_ms = 0u;
        if (s_planner.phase != phase_before) Ev(LOG_EV_PHASE, (float)s_planner.phase, 0.0f, 0.0f, 0.0f, 0.0f);

        // 走ったままゴールに入った(ゴールを回る・全面探索): 最初のゴールの区画の真ん中で止まって地図を残し、
        // そこ(真ん中)から次の指令を始める
        if (phase_before == SEARCH_PHASE_TO_GOAL && s_planner.phase != SEARCH_PHASE_TO_GOAL &&
            act.type != ACTION_STOP) {
            if (!StopAtCenter(&dp)) {
                Ev(LOG_EV_TIMEOUT, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
                App_SetTargetVelocity(0.0f);
                DelayWatching(300);
                App_ControlLoop_SetEnabled(false);
                printf("search: timeout\r\n");
                return false;
            }
            SaveMapAtGoal();
        }

        // SEARCH_SPIN: 初めて入った区画なら、真ん中で止まって回る(壁は今の Step で地図に入った)。
        // 回った後は真ん中から次の動きを始める(ゴールで回った後と同じ)
        if (s_spin_cells && !s_spun[pos.y][pos.x]) {
            s_spun[pos.y][pos.x] = true;
            if (!SpinAtCenter(&dp, pos, heading)) {
                Ev(LOG_EV_TIMEOUT, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
                App_SetTargetVelocity(0.0f);
                DelayWatching(300);
                App_ControlLoop_SetEnabled(false);
                printf("search: spin timeout\r\n");
                return false;
            }
        }

        bool ok = true;
        switch ((ActionType)act.type) {
            case ACTION_FORWARD: {
                // 先の区画の壁が分かっていれば、まとめて走る(直線の加速・大回り)。使わなければ1区画進む
                bool used = false;
                ok = TryKnownRun(&dp, pos, heading, &obs, &sv, &used);
                if (ok && !used) ok = GoToNextBoundary(&dp, act.cells, &obs, &sv);
                break;
            }
            case ACTION_TURN_RIGHT:
            case ACTION_TURN_LEFT:
                if (s_search_slalom && !dp.at_center) {
                    // 走っている: 止まらずにスラロームで曲がる
                    ok = SlalomTurn(&dp, act.type == ACTION_TURN_RIGHT, &obs, &sv);
                } else {
                    // 超信地旋回を選んだとき、または真ん中で止まっている(ゴールで回った後など)とき:
                    // 真ん中で止まって超信地旋回する
                    Ev(LOG_EV_TURN_KIND, 3.0f, (act.type == ACTION_TURN_RIGHT) ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
                    ok = StopAtCenter(&dp)
                      && Pivot((act.type == ACTION_TURN_RIGHT) ? -90.0f : 90.0f)
                      && GoToNextBoundary(&dp, 1, &obs, &sv);
                }
                break;
            case ACTION_TURN_BACK:
                ok = StopAtCenter(&dp) && TurnBack(&dp, obs)
                  && GoToNextBoundary(&dp, 1, &obs, &sv);
                break;
            case ACTION_STOP:
            default:
                // ゴール・スタートに着いた(または行けない): 真ん中で止まって 180°(BlueEyes の last_run)
                ok = StopAtCenter(&dp);
                if (!ok) break;
                if (s_planner.phase == SEARCH_PHASE_FAILED) {
                    App_ControlLoop_SetEnabled(false);
                    return false;
                }
                if (s_search_scope == SEARCH_SCOPE_ONE_WAY && s_planner.phase == SEARCH_PHASE_TO_START) {
                    // 片道探索: ゴールの真ん中で止まって終わる(地図は FinishSearchRun で flash に残す)
                    Indicator_SetStatus(IND_ALL);
                    DelayWatching(SEARCH_GOAL_WAIT_MS);
                    Indicator_SetStatus(LedIdlePattern());
                    App_ControlLoop_SetEnabled(false);
                    return true;
                }
                // ゴールに着いた(ゴールを回らないとき): 回る前に行きの地図を残す
                if (s_planner.phase == SEARCH_PHASE_TO_START) SaveMapAtGoal();
                ok = TurnBack(&dp, obs);
                if (!ok) break;
                Indicator_SetStatus(IND_ALL);
                DelayWatching(SEARCH_GOAL_WAIT_MS);
                Indicator_SetStatus(LedIdlePattern());
                if (s_planner.phase == SEARCH_PHASE_DONE) {
                    App_ControlLoop_SetEnabled(false);
                    return true;
                }
                // ゴールに着いた: 向きを変えたことをプランナーに伝え、帰りを始める
                s_planner.heading = Dir_Opposite(s_planner.heading);
                obs = WallsFromMap(s_planner.pos, s_planner.heading);
                sv = (WallSensorValues){ 0, 0, 0, 0 };
                break;
        }
        if (!ok) {
            Ev(LOG_EV_TIMEOUT, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            App_SetTargetVelocity(0.0f);
            DelayWatching(300);
            App_ControlLoop_SetEnabled(false);
            printf("search: timeout\r\n");
            return false;
        }
    }
}

// 今のゴール(試しのゴールか、params.h の MAZE_GOALS)
static uint8_t GetGoals(const MazePos **goals) {
#if SEARCH_USE_TEST_GOAL
    static const MazePos kGoals[SEARCH_TEST_GOAL_COUNT] = SEARCH_TEST_GOALS;
    *goals = kGoals;
    return SEARCH_TEST_GOAL_COUNT;
#else
    static const MazePos kGoals[MAZE_GOAL_COUNT] = MAZE_GOALS;
    *goals = kGoals;
    return MAZE_GOAL_COUNT;
#endif
}

// 手かざしで走り出した後の準備: ジャイロを合わせ、ログのファイルを開く(探索・最短走行で共通)。
static void PrepareStart(const char *log_name) {
    // 手を離す時間(0.5 秒)。吸引ありも同じ(2026-12-19 に 1 秒足したが、同じ日にユーザーの依頼で戻した)
    Timer_DelayMs(SEARCH_START_DELAY_MS - GYRO_RECAL_MS);
    s_gyro_offset = App_RecalibrateGyroZ(GYRO_RECAL_MS);
    printf("gyro z offset: %.1f\r\n", s_gyro_offset);
    App_ResetGyroAngle(); // スタートの向きを 0° にする(向きの基準を決めるのはここだけ)

    // ログを流すファイルを作る(先に領域を確保するので、少し時間がかかることがある)
    SetupLogger(log_name);
    char path[LOG_STORE_PATH_MAX];
    s_log_failed = false;
    Indicator_SetStatus(IND_NONE);
    s_log_file = Logger_StreamBegin(path, sizeof(path));
    printf("log: %s\r\n", s_log_file ? path : "(no SD, not saved)");
    if (s_log_file) Sound_LogStart();
}

// ログのファイルを閉じる(探索・最短走行で共通)。
// 機体の壁の地図をログのイベントに残す(LOG_EV_MAP_CELLS。PC の log_viewer で描く)。
// 1つのイベントに8区画ずつ入れ、順番待ちが空くのを待ちながら入れる(16×16 で 32 個、約 0.2 秒)。
#define MAP_LOG_CELLS_PER_EVENT 8u
#define MAP_LOG_TIMEOUT_MS      2000u
static void LogMap(void) {
    uint32_t t0 = Timer_GetMs();
    for (uint32_t i = 0; i < MAZE_CELL_COUNT; i += MAP_LOG_CELLS_PER_EVENT) {
        while (Logger_EventQueued() >= Logger_EventCapacity()) {
            if (Timer_GetMs() - t0 > MAP_LOG_TIMEOUT_MS) return; // 記録が止まっているなど
            DelayWatching(SEARCH_LOG_DECIMATION);
        }
        float w[4];
        for (uint32_t k = 0; k < 4u; k++) {
            uint32_t c0 = i + 2u * k;
            uint32_t c1 = c0 + 1u;
            uint32_t lo = (c0 < MAZE_CELL_COUNT) ? s_map.cell[c0 / MAZE_SIZE][c0 % MAZE_SIZE] : 0u;
            uint32_t hi = (c1 < MAZE_CELL_COUNT) ? s_map.cell[c1 / MAZE_SIZE][c1 % MAZE_SIZE] : 0u;
            w[k] = (float)(lo | (hi << 8));
        }
        Ev(LOG_EV_MAP_CELLS, (float)i, w[0], w[1], w[2], w[3]);
    }
    // 全部が記録の行に入るのを待つ
    while (Logger_EventQueued() > 0u && Timer_GetMs() - t0 <= MAP_LOG_TIMEOUT_MS) {
        DelayWatching(SEARCH_LOG_DECIMATION);
    }
}

static void EndRunLog(void) {
    if (s_log_file) {
        uint32_t dropped = 0;
        bool saved = Logger_StreamEnd(&dropped);
        s_log_file = false;
        printf("log %s (dropped %lu rows)\r\n", saved ? "saved" : "save failed", (unsigned long)dropped);
        if (saved) {
            Sound_LogSaved();
            ShowLogSaved();
        } else {
            s_log_failed = true;
            Sound_Error();
            Indicator_SetStatus(LedIdlePattern());
        }
    } else {
        Logger_Stop();
    }
}

static void PrintSettings(const MazePos *goals, uint8_t goal_count) {
    printf("goal (%u,%u) x%u%s, turn %.0f dps\r\n",
           goals[0].x, goals[0].y, goal_count, SEARCH_USE_TEST_GOAL ? " [TEST GOAL]" : "",
           SEARCH_TURN_OMEGA_DPS);
    printf("WALL TH L=%d R=%d F=%d, start front %.0f mm\r\n",
           WALL_TH_L, WALL_TH_R, WALL_TH_FRONT_SUM, SEARCH_START_FRONT_MM);
    // 壁の補正を選んだときに使う値(書き込んだプログラムの値をログと突き合わせられるように)
    printf("CORR: ref L=%d R=%d KP=%.3f max %.1f deg, edge L=%.0f R=%.0f mm, slalom front %.0f +-%.0f mm, "
           "front align sum %.0f\r\n",
           WALL_REF_L, WALL_REF_R, WALL_KP_DEG, WALL_OFFSET_MAX_DEG, WALL_EDGE_POS_L_MM, WALL_EDGE_POS_R_MM,
           SLALOM_FRONT_REF_SUM, SLALOM_FRONT_WINDOW_MM, FRONT_ALIGN_REF_SUM);
}

// 探索が終わった後: ゴールまで行けていれば地図を flash に残し(最短走行のモードで使う。BlueEyes の
// store_map_in_flash)、地図をログに入れてログを閉じ、結果を UART に出す。
static void FinishSearchRun(bool done, const MazePos *goals, uint8_t goal_count) {
    // 結果をログのイベントに残せるよう、ログを閉じる前に行う
    // ゴールに入った後の段階(全面探索の FULL もゴールに入った後)
    if (s_planner.phase == SEARCH_PHASE_TO_START || s_planner.phase == SEARCH_PHASE_DONE ||
        s_planner.phase == SEARCH_PHASE_GOAL_TOUR || s_planner.phase == SEARCH_PHASE_FULL) {
        bool saved = Flash_WriteUserData(&s_map, sizeof(s_map));
        Ev(LOG_EV_MAP_SAVED, saved ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        DelayWatching(SEARCH_LOG_DECIMATION * 2u); // イベントが記録の行に入るのを待つ
        printf("map %s\r\n", saved ? "saved to flash" : "save FAILED");
    }
    LogMap(); // 探索の終わりの地図(ゴールまで行けなかったときも)
    EndRunLog();
    printf("search %s\r\n", done ? "finished" : "stopped");
    PrintResult(goals, goal_count);
}

void SearchRun_Run(SearchAlgo algo) {
    const MazePos *goals;
    uint8_t goal_count = GetGoals(&goals);

    // 探索の速さを選ぶ: 直進の最高速度と、小回り(スラローム)の速さ(電源を切るまでそのまま)
    s_search_v = ModeUI_SelectValue("SPEED", "mm/s", kSearchSpeeds,
                                    (uint8_t)(sizeof(kSearchSpeeds) / sizeof(kSearchSpeeds[0])), SEARCH_V_MM_S);
    s_search_turn_v = ModeUI_SelectValue("SLALOM", "mm/s", kSearchTurnSpeeds,
                                         (uint8_t)(sizeof(kSearchTurnSpeeds) / sizeof(kSearchTurnSpeeds[0])),
                                         SLALOM_V_MM_S);
    printf("SEARCH (%s): v=%.0f mm/s, slalom %.0f mm/s, accel=%.0f\r\n",
           (algo == SEARCH_ALGO_ADACHI) ? "adachi" : "dijkstra", s_search_v, s_search_turn_v, SEARCH_ACCEL_MM_S2);
    PrintSettings(goals, goal_count);
    ComputeSlalomOffsets();

    if (FailSafe_IsTripped()) FailSafe_Halt(); // 起動時の低電圧など

    static const char *const kTypes[] = { "PIVOT", "SMALL" };
    uint8_t type = 1; // 既定はスラローム(小回り)
    while (1) {
        // 曲がり方を選ぶ: ボタンのクリックで切り替え、手かざしで走り出す(シフトレジスタの LED に番号を出す)
        printf("put in the start cell (facing north). turn type: %s  (click: change, hand: START)\r\n", kTypes[type]);
        Indicator_ShowChoice(type);
        while (ModeUI_WaitHandStartOrClick()) {
            type = (uint8_t)((type + 1u) % 2u);
            printf("turn type: %s\r\n", kTypes[type]);
            Indicator_ShowChoice(type);
        }
        s_search_slalom = (type == 1);
        s_run_kind = 0.0f; // 探索の曲がり方
        s_run_type = (float)type;

        PrepareStart(s_spin_cells ? "spin" : "search");
        bool done = RunSearch(algo, goals, goal_count);
        FinishSearchRun(done, goals, goal_count);
    }
}

void SearchSpin_Run(void) {
    s_spin_cells = true;
    printf("SEARCH SPIN: spin +%.0f / -%.0f deg (%.0f dps) at the center of every new cell\r\n",
           SENSOR_SPIN_ANGLE_DEG, SENSOR_SPIN_ANGLE_DEG, SENSOR_SPIN_OMEGA_DPS);
    SearchRun_Run(SEARCH_ALGO_DIJKSTRA);
}

// ---- RUN の SEARCH ----
// 地図(初期化 / 重ねる)・行き先(往復 / 片道 / 全面)・アルゴリズム・直進の速さ・加速度・スラロームの速さ・曲がり方を選んでから、
// 手かざしで探索する(終わったら、同じ設定で次の手かざしを待つ)。
void SearchMenu_Run(void) {
    const MazePos *goals;
    uint8_t goal_count = GetGoals(&goals);
    static const float kTwo[] = { 1.0f, 2.0f };
    static const float kThree[] = { 1.0f, 2.0f, 3.0f };

    s_search_map = (ModeUI_SelectValue("MAP(1 NEW 2 CONTINUE)", "", kTwo, 2u, 1.0f) == 2.0f)
                     ? SEARCH_MAP_CONTINUE : SEARCH_MAP_NEW;
    float scope = ModeUI_SelectValue("SCOPE(1 ROUND 2 ONE-WAY 3 FULL)", "", kThree, 3u, 1.0f);
    s_search_scope = (scope == 3.0f) ? SEARCH_SCOPE_FULL : (scope == 2.0f) ? SEARCH_SCOPE_ONE_WAY : SEARCH_SCOPE_ROUND;
    SearchAlgo algo = (ModeUI_SelectValue("ALGO(1 DIJKSTRA 2 ADACHI)", "", kTwo, 2u, 1.0f) == 2.0f)
                        ? SEARCH_ALGO_ADACHI : SEARCH_ALGO_DIJKSTRA;
    s_search_v = ModeUI_SelectValue("SPEED", "mm/s", kSearchSpeeds,
                                    (uint8_t)(sizeof(kSearchSpeeds) / sizeof(kSearchSpeeds[0])), SEARCH_V_MM_S);
    s_search_accel = ModeUI_SelectValue("ACCEL", "mm/s2", kAccels, (uint8_t)(sizeof(kAccels) / sizeof(kAccels[0])),
                                        SEARCH_ACCEL_MM_S2);
    s_search_turn_v = ModeUI_SelectValue("SLALOM", "mm/s", kSearchTurnSpeeds,
                                         (uint8_t)(sizeof(kSearchTurnSpeeds) / sizeof(kSearchTurnSpeeds[0])),
                                         SLALOM_V_MM_S);
    s_search_slalom = (ModeUI_SelectValue("TURN(1 SLALOM 2 PIVOT)", "", kTwo, 2u, 1.0f) == 1.0f);
    // 壁の補正は全部入れる(横のずれの FB も入れたまま)。2026-11-21 にユーザーの依頼で選ぶのをやめた
    // (前は 2026-11-05 から1つずつ選んでいた。補正を選ぶのは最短走行の FastRun_Run に移した)
    s_search_corr = CORR_ALL;

    static const char *const kMapNames[] = { "", "NEW", "CONTINUE" };
    static const char *const kScopeNames[] = { "", "ROUND", "ONE-WAY", "FULL" };
    printf("SEARCH: map %s, %s, %s, v=%.0f mm/s accel=%.0f, slalom %.0f mm/s, turn %s, "
           "corr wall %s edge %s slalom-front %s turn-back-align %s, lateral FB %s\r\n",
           kMapNames[s_search_map], kScopeNames[s_search_scope], (algo == SEARCH_ALGO_ADACHI) ? "adachi" : "dijkstra",
           s_search_v, s_search_accel, s_search_turn_v, s_search_slalom ? "SLALOM" : "PIVOT",
           (s_search_corr & CORR_WALL) ? "ON" : "OFF", (s_search_corr & CORR_EDGE) ? "ON" : "OFF",
           (s_search_corr & CORR_SFRONT) ? "ON" : "OFF", (s_search_corr & CORR_FALIGN) ? "ON" : "OFF",
           (s_search_corr & CORR_LAT_OFF) ? "OFF" : "ON");
    PrintSettings(goals, goal_count);
    ComputeSlalomOffsets();

    if (FailSafe_IsTripped()) FailSafe_Halt(); // 起動時の低電圧など

    while (1) {
        printf("put in the start cell (facing north). hand: START\r\n");
        Indicator_ClearNumber();
        while (ModeUI_WaitHandStartOrClick()) {
            // 手かざしで始める(クリックは無視する)
        }
        s_run_kind = 0.0f; // 探索の曲がり方
        s_run_type = s_search_slalom ? 1.0f : 0.0f;
        PrepareStart("search");
        bool done = RunSearch(algo, goals, goal_count);
        FinishSearchRun(done, goals, goal_count);
    }
}

// ---- 最短走行 ----
// 探索で flash に残した地図の、分かっている壁だけ(未知の壁は「ある」)で Dijkstra を計算し、
// スタートの真ん中からゴールまでの経路を指令の列にする。走り方は走る前に3つから選ぶ
// (maze_sim の最短走行と同じ指令。logic/maze/run_path):
//   PIVOT: 続く直進を1つにまとめて FAST_V で走り、曲がるときは真ん中で止まって超信地旋回
//   SMALL: 小回り 90° のスラロームだけ(RunPath_FromRoute の use_large = false)
//   LARGE: 大回り 90°・180° に置き換えられる所は置き換える(use_large = true)
//   DIAG : 斜めのコストの経路(logic/maze/diag_route)を、大回りと斜めに置き換える(RunPath_FromRouteEx。2026-11-07)
// スラロームの指令の列では、直進は FAST_V まで加速し、次の旋回の速さまで減速して旋回に入る。

static CommandList s_route;
static RunList s_run_small;
static RunList s_run_large;
static bool s_run_small_ok = false;
static bool s_run_large_ok = false;
static CommandList s_diag_route; // 斜めのコストの区画の経路
static RunList s_run_diag;
static bool s_run_diag_ok = false;
#define DIAG_STEP_MM (SECTION_MM / 1.41421356f) // 斜めの1区間

// 旋回の種類ごとの動き(速さ・角速度・角加速度・角度・前後のオフセット。logic/maze/run_path の RunTurnSpec)
typedef RunTurnSpec FastTurn;

static FastTurn s_fast_turn[RUN_TYPE_COUNT];

// 旋回の速さを指令ごとに決める(2026-12-01)。種類ごとの速さ(s_fast_turn[type].v_mm_s)のままでは前後の加減速が
// 入りきらない旋回を、やめる代わりにその所だけ遅くする(logic/maze/run_path の RunList_OptimizeTurnSpeeds。
// 速さは種類ごとの速さ以下で、入りきる範囲で一番速い値になる)。曲がる軌跡は変えない(角速度は速さに比例、
// 角加速度は2乗に比例。RunType_TurnSpecAt)。
// これで「斜めの入り・出が速くて減速が入りきらない」所をやめずに済むので、斜めの区間が増えて速くなる
// (経路を作る所も RunPath_FromRouteOpt にしてある。小回り・大回りだけの経路は変わらない)。
// 効き目は速さによる。いまの既定(v 800・加速度 2000・小回り 500・大回り 600 / 500)では、斜めの旋回の前後の
// オフセットが長い(45° の前が 97mm)ので遅くする旋回が1つも出ず、経路も時間も変わらない。速さを上げると効く
// (54 迷路の見積もりで v2000・加速度 3000・小回り 750・大回り 1200 / 900 だと 13.742 → 13.582 s。
//  maze_sim の理想の形(円弧だけ・オフセット 0・45° が 1100mm/s)だと 14.491 → 13.502 s)。
// 2026-12-10: 選べるようにしていた TURN V(OPT / FIX)をやめ、最短走行では常に指令ごとに決める
// (ユーザーの依頼。いまの速さでは遅くする旋回が出ないので走りは変わらない。種類ごとの速さに戻して
//  比べたいときは maze_sim の --fix-turn-v で見る)。斜めの旋回の試験(DiagTest_Run)と探索の既知の区間は
// 前のまま種類ごとの速さで走る(形そのものの試験・壁の読み方を変えないため)。
static float s_fast_v_turn[RUN_LIST_MAX]; // 指令ごとの旋回の速さ[mm/s](旋回でない指令は0)
static RunProfile s_fast_prof;            // 経路を作ったときの速さ(走る前に旋回の速さを決め直すのに使う)

// 指令の列の旋回の速さを指令ごとに決めて返す。
// 遅くしても加減速が入りきらない旋回があれば NULL(その列は種類ごとの速さで走る。見積もりで accel! と出る)
static const float *FastTurnSpeeds(const RunList *list) {
    if (!RunList_OptimizeTurnSpeeds(list, &s_fast_prof, 0.0f, 0.0f, s_fast_v_turn)) return NULL;
    return s_fast_v_turn;
}

// 指令iの旋回の動き。v_turn があってその速さが種類ごとの速さより遅いときは、軌跡を変えずにその速さにした形(*buf)
static const FastTurn *TurnSpecAt(const RunList *list, uint16_t i, const float *v_turn, FastTurn *buf) {
    RunType type = (RunType)list->items[i].type;
    if (v_turn != NULL && v_turn[i] > 0.0f && v_turn[i] < s_fast_turn[type].v_mm_s - 1.0f
        && RunType_TurnSpecAt(type, v_turn[i], buf)) {
        return buf;
    }
    return &s_fast_turn[type];
}

// 旋回の形を計算し、経路の計算に使う RunProfile も作る(計算は logic の RunProfile_ForSpeeds。maze_sim と同じ)
static RunProfile ComputeFastTurns(void) {
    RunProfile prof = RunProfile_ForSpeedsLarge(s_fast_v, s_fast_accel, s_fast_small_v, s_fast_large90_v,
                                                s_fast_large180_v, s_fast_turn);
    prof.decel = FastDecel(); // 速度帯で減速度を決めたとき(FAST_BANDS)も、経路の時間の計算を走りに合わせる
    s_fast_prof = prof;       // 走る前に旋回の速さを決め直すときに使う

    static const RunType kTurns[] = { RUN_SMALL90_R, RUN_LARGE90_R, RUN_LARGE180_R, RUN_D45IN_R, RUN_D45OUT_R,
                                      RUN_D135IN_R, RUN_D135OUT_R, RUN_DV90_R, RUN_DV90P_R };
    static const char *const kNames[] = { "small90", "large90", "large180", "d45in", "d45out",
                                          "d135in", "d135out", "dv90", "dv90p" };
    for (int i = 0; i < (int)(sizeof(kTurns) / sizeof(kTurns[0])); i++) {
        const FastTurn *t = &s_fast_turn[kTurns[i]];
        printf("%-8s: v=%.0f omega=%.0f alpha=%.0f -> pre %.1f post %.1f mm%s\r\n",
               kNames[i], t->v_mm_s, t->omega_dps, t->alpha_dps2, t->pre_mm, t->post_mm,
               (t->pre_mm < 0.0f || t->post_mm < 0.0f) ? "  (WARNING: negative offset)" : "");
    }
    return prof;
}

// 次の指令が旋回ならその速さ(v_turn があれば指令ごとの速さ)、そうでなければ(STOP)0
static float NextTurnSpeed(const RunList *list, uint16_t i, const float *v_turn) {
    if (i + 1 >= list->count) return 0.0f;
    RunType next = (RunType)list->items[i + 1].type;
    if (!RunType_IsTurn(next)) return 0.0f;
    if (v_turn != NULL && v_turn[i + 1] > 0.0f) return v_turn[i + 1];
    return s_fast_turn[next].v_mm_s;
}

// 最短走行の直進。目標の距離が end になるまで走る(v_exit の速さで着く。0 なら止まる)。
// 壁の制御・壁切れ補正はやめた(2026-11-04。制御全部乗せのときだけ FastStraightAll で使う)。
// end は境界・中心より少し(半区画未満)手前でもよい(探索の既知の区間の終わり)。
static void StartFastStraightTo(float target_mm, float v_end) {
    float d = target_mm - App_GetTargetDistance();
    if (d < 1.0f) d = 1.0f;
    App_StartStraightAD(d, s_fast_v, v_end, s_fast_accel, FastDecel());
}

static bool FastStraightTo(float end, float v_exit) {
    StartFastStraightTo(end, v_exit);
    uint32_t t0 = Timer_GetMs();
    while (1) {
        CheckFailSafe();
        PollLog();
        if (v_exit > 0.0f ? (App_GetTargetDistance() >= end) : App_IsMotionDone()) break;
        if (Timer_GetMs() - t0 > s_step_timeout_ms) return false;
        if (v_exit <= 0.0f) Timer_DelayMs(1);
    }
    return true;
}

// 制御全部乗せの最短走行の直進(s_fast_all)。目標の距離が *end − before になるまで走る(v_exit の速さで着く。0 なら止まる)。
// from_center / end_center: 始まり・終わりが区画の中心か(でなければ境界)。境界から境界の間だけ横壁追従(CORR_WALL)と
// 壁切れ補正(CORR_EDGE)を使う(探索と同じく、中心から境界・境界から中心の半区画では使わない)。壁切れで直したら *end もずらす。
// 最後の境界を過ぎてからの壁切れは使わない(大回りの前は中心まで半区画しかなく、直すと減速が急になる)。
static bool FastStraightAll(float from, bool from_center, float *end, bool end_center, float before, float v_exit) {
    float b_first = from + (from_center ? HALF_SECTION_MM : 0.0f); // 最初の境界
    float b_last = *end - (end_center ? HALF_SECTION_MM : 0.0f);   // 最後の境界
    EdgeCorr ec;
    EdgeCorr_Begin(&ec, b_first);
    StartFastStraightTo(*end - before, v_exit);
    uint32_t t0 = Timer_GetMs();
    bool ok = true;
    while (1) {
        CheckFailSafe();
        PollLog();
        float d = App_GetTargetDistance();
        App_SetWallControl((s_search_corr & CORR_WALL) && d >= b_first && d < b_last);
        float c;
        if ((s_search_corr & CORR_EDGE) && d < b_last && EdgeCorr_Check(&ec, &c)) {
            *end += c;
            b_first += c;
            b_last += c;
            StartFastStraightTo(*end - before, v_exit);
        }
        if (v_exit > 0.0f ? (App_GetTargetDistance() >= *end - before) : App_IsMotionDone()) break;
        if (Timer_GetMs() - t0 > s_step_timeout_ms) {
            ok = false;
            break;
        }
        if (v_exit <= 0.0f) Timer_DelayMs(1);
    }
    App_SetWallControl(false); // 曲がる・止まる所には持ち越さない
    return ok;
}

// 制御全部乗せで次の指令が小回りのとき、今の指令の終わりのこれだけ手前で待つのをやめる。小回りの前壁補正の範囲は
// 曲がり始めの SLALOM_FRONT_WINDOW_MM 手前からなので、そこで前の壁を見て、範囲の始まりから使えるようにする
// (探索は境界の SEARCH_WALL_READ_BEFORE_MM 手前で壁を読むので、もともと範囲の手前にいる)
static float FrontWindowBefore(const RunList *list, uint16_t i, const float *v_turn) {
    if (!s_fast_all || !(s_search_corr & CORR_SFRONT) || i + 1u >= list->count) return 0.0f;
    RunType next = (RunType)list->items[i + 1u].type;
    if (next != RUN_SMALL90_R && next != RUN_SMALL90_L) return 0.0f; // 小回りだけ(大回り・斜めは前壁補正を使わない)
    FastTurn buf;
    float b = SLALOM_FRONT_WINDOW_MM - TurnSpecAt(list, (uint16_t)(i + 1u), v_turn, &buf)->pre_mm;
    return (b > 0.0f) ? b : 0.0f;
}

// LOG_EV_TURN_KIND の kind(log_event.h)
static float TurnKindCode(RunType type) {
    switch (type) {
        case RUN_LARGE90_R:
        case RUN_LARGE90_L:  return 1.0f;
        case RUN_LARGE180_R:
        case RUN_LARGE180_L: return 2.0f;
        case RUN_D45IN_R:
        case RUN_D45IN_L:    return 4.0f;
        case RUN_D45OUT_R:
        case RUN_D45OUT_L:   return 5.0f;
        case RUN_D135IN_R:
        case RUN_D135IN_L:   return 6.0f;
        case RUN_D135OUT_R:
        case RUN_D135OUT_L:  return 7.0f;
        case RUN_DV90_R:
        case RUN_DV90_L:     return 8.0f;
        case RUN_DV90P_R:
        case RUN_DV90P_L:    return 9.0f;
        default:             return 0.0f; // 小回り
    }
}

// v_turn: 指令ごとの旋回の速さ[mm/s](RUN_LIST_MAX 個。NULL なら種類ごとの速さ s_fast_turn[type].v_mm_s)。
//   遅い速さの指令は、曲がる軌跡を変えずにその速さの形で走る(RunType_TurnSpecAt。前後のオフセットもその速さの値)。
// v_final: 最後の直進(次が STOP)の終わりの速さ。0 なら止まる(最短走行)。探索の既知の区間では、スラロームの速さで
//   走り続けたまま次の区画へ入る。end_before: そのとき、最後の直進の終わりのこれだけ手前で待つのをやめる
//   (探索で壁を境界の手前で読むため。その所までに v_final にする)。*ref_mm は終わり(境界)の位置になる。
// スタートは区画の中心。
// 制御全部乗せ(s_fast_all)のときは、直進で横壁追従・壁切れ補正、前に壁がある小回りで前壁補正を使う。
static bool RunList_Drive(const RunList *list, float *ref_mm, float v_final, float end_before,
                          const float *v_turn) {
    bool at_center = true; // 今の指令の始まりが区画の中心か(小回りは境界から境界、大回りは中心から中心)
    for (uint16_t i = 0; i < list->count; i++) {
        RunType type = (RunType)list->items[i].type;
        Ev(LOG_EV_RUN_CMD, (float)i, (float)type, (float)list->items[i].halves,
           (v_turn != NULL) ? v_turn[i] : 0.0f, 0.0f);
        if (type == RUN_STOP) break;

        if (type == RUN_STRAIGHT || type == RUN_DIAG) {
            // 斜めの直進(DIAG)は斜めの1区間(1区画/√2)ごと。斜めでは壁の補正を使わない(制御全部乗せでも)
            bool diag = (type == RUN_DIAG);
            uint8_t halves = list->items[i].halves;
            float end = *ref_mm + (diag ? DIAG_STEP_MM : HALF_SECTION_MM) * (float)halves;
            bool end_center = !diag && (at_center != ((halves & 1u) != 0u));
            bool last = (i + 1u >= list->count) || (list->items[i + 1u].type == RUN_STOP);
            if (last && v_final > 0.0f) {
                if (!FastStraightTo(end - end_before, v_final)) return false;
            } else if (s_fast_all && !diag) {
                if (!FastStraightAll(*ref_mm, at_center, &end, end_center, FrontWindowBefore(list, i, v_turn),
                                     NextTurnSpeed(list, i, v_turn))) return false;
            } else {
                if (!FastStraightTo(end, NextTurnSpeed(list, i, v_turn))) return false;
            }
            *ref_mm = end;
            at_center = end_center;
            continue;
        }

        // 旋回: 前のオフセット → 曲がる → 後ろのオフセット(どれも旋回の速さで)
        FastTurn spec;
        const FastTurn *t = TurnSpecAt(list, i, v_turn, &spec);
        float deg = RunType_TurnDeg(type); // 時計回りが正(斜めは 45・135 も)
        Ev(LOG_EV_TURN_KIND, TurnKindCode(type), (deg > 0.0f) ? 1.0f : 0.0f, t->pre_mm, t->post_mm, 0.0f);
        float start = *ref_mm + t->pre_mm;
        // 小回りの前壁補正(制御全部乗せのとき): 前の指令を前壁補正の範囲の始まり(FrontWindowBefore)で終えているので、
        // ここで前の壁を見る(探索で壁を読むのと同じしきい値)。大回りは前壁補正の基準がないので使わない
        bool front = false;
        if (s_fast_all && (s_search_corr & CORR_SFRONT) && (type == RUN_SMALL90_R || type == RUN_SMALL90_L)) {
            WallSensorValues sv = { .l = ad_l, .fl = ad_fl, .fr = ad_fr, .r = ad_r };
            front = WallSense_Judge(sv).front;
        }
        if (front) {
            if (!WaitSlalomStartFront(start, t->v_mm_s, s_fast_accel)) return false;
        } else {
            if (!WaitSlalomStartV(start, t->v_mm_s, s_fast_accel)) return false;
        }
        App_StartSlalom(-deg, t->omega_dps, t->alpha_dps2);
        if (!WaitMotionDone()) return false;
        *ref_mm = App_GetTargetDistance() + t->post_mm;
        // 後ろのオフセットは、次が旋回(直結)ならその速さへ向けて変える。時間の計算(run_path.h の
        // 「旋回どうしが直接つながるときは、前の旋回の後オフセット + 次の旋回の前オフセットを長さ0の
        // 直進とみなし、その中で速度を変える」)と合わせるため(2026-12-11)。
        // ここを旋回の速さで一定にしていると、速さの違う旋回が直結する所で次の旋回の前オフセットだけでは
        // 減速しきれず、速い速さのまま曲がって軌跡が広がる(斜めの出 → 小回りで 850mm/s のまま曲がり、
        // 小回りの半径が 64 → 90mm になって柱に当たっていた)。次が直進なら今までどおり旋回の速さのまま
        float v_after = NextTurnSpeed(list, i, v_turn);
        StartStraightToV(*ref_mm, t->v_mm_s, (v_after > 0.0f) ? v_after : t->v_mm_s, s_fast_accel);
        if (!WaitTargetDistance(*ref_mm - FrontWindowBefore(list, i, v_turn))) return false;
        at_center = RunType_IsLarge(type);
    }
    return true;
}

// 経路(区画の指令の列)をたどった後の、ゴールの区画と向き
static void RouteEnd(MazePos *pos, Direction *heading) {
    *pos = (MazePos){ MAZE_START_X, MAZE_START_Y };
    *heading = DIR_NORTH;
    for (uint16_t i = 0; i < s_route.count; i++) {
        Action act = s_route.items[i];
        if (act.type == ACTION_STOP) break;
        uint8_t n = 1;
        if (act.type == ACTION_FORWARD) {
            n = act.cells;
        } else {
            *heading = Dir_Turn(*heading, Action_QuarterTurns((ActionType)act.type));
        }
        for (uint8_t k = 0; k < n; k++) MazePos_Step(*pos, *heading, pos);
    }
}

// 最短走行のゴールの真ん中で 180°。制御全部乗せのときは、地図で分かっている壁(未知の壁は「ない」)で前壁合わせをする
// ゴールの真ん中で止めて、180° も帰り道も走らないか(今回の試験 FastTest_Run。2026-12-11 にユーザーの依頼)。
// 手でスタートへ戻すので、ゴールで向きを作る必要がない。11-30〜12-11 は 180° と帰り道を
// 「壁の補正を全部入れた探索と同じ状態」で走っていた(壁を使わないと 180° の向きを保証できないため)が、
// 走らないことにしたのでその切り替えも要らなくなった。
static bool s_fast_stop_at_goal = false;

// pos / heading: 今いるゴールの区画と、その真ん中で向いている向き
static bool TurnBackAtGoal(DrivePos *dp, MazePos pos, Direction heading) {
    if (!s_fast_all) {
        // 回る間は位置のループの補正を止める(2026-12-20、ユーザーの依頼「最短のゴールの超信地旋回がずれるのがいやだ」)。
        // 走ってきた横のずれが回るにつれて前後のずれに変わり、補正が車輪を回して機体が出ていた。
        // 目標の位置は残すので、残ったずれは帰り道の走りで直す(180° 回ると横のずれは横のずれに戻る)
        App_SetPositionFreeze(true);
        bool ok = TurnBackNoWalls(dp);
        App_SetPositionFreeze(false);
        return ok;
    }
    return TurnBack(dp, WallsFromMap(pos, heading));
}

// スラロームの指令の列で走り終えた所(RunFastSlalom が書く): ゴールの区画と、その区画の真ん中で向いている向き
// (斜めのまま止まったときは、FastEndToCenter で真ん中へ進んだ後の向き)
static MazePos s_fast_end_pos;
static Direction s_fast_end_heading;

// スラロームの指令の列で止まった所を s_fast_end_* に書く。斜めのまま止まった(ゴールに斜めに入った。2026-12-16)なら、
// center のとき 45° 回ってその区画の真ん中へ半区画進む(180° と帰り道は区画の真ん中から始めるため)。
// 斜めの点は「区画に向き d で入る境目の真ん中を、d から z の側へ 45° 傾いて通る所」なので、z と逆へ 45° 回ると d を向く
// (Pivot は反時計回りが正、z は時計回りが正)。その区画はゴールで、入る境目に壁はない(RunGoal_DiagTail で確かめてある)
static bool FastEndToCenter(const RunList *list, DrivePos *dp, bool center) {
    MazePos start = { MAZE_START_X, MAZE_START_Y };
    int z = 0;
    if (!RunList_EndPose(list, start, DIR_NORTH, &s_fast_end_pos, &s_fast_end_heading, &z)) {
        RouteEnd(&s_fast_end_pos, &s_fast_end_heading); // 区画の中心でも斜めの点でもない(起きないはず)
        z = 0;
    }
    if (z == 0 || !center) return true;
    if (!Pivot(45.0f * (float)z)) return false;
    dp->ref_mm += HALF_SECTION_MM;
    StartStraightTo(dp->ref_mm, 0.0f);
    if (!WaitMotionDone()) return false;
    dp->at_center = true;
    return true;
}

// スラロームの指令の列で走る(スタート → ゴールの中で止まって 180°)。打ち切ったら false。
// 列の start_mm が 0 より大きければ(PrepareFastRoute の列。2026-12-16)、置いた所(後ろの壁に付けた所)から真ん中で止まらずに
// 走り出す(最初の直進が start_mm だけ長い。logic の run_path.h の「スタートとゴールの扱い」)。0 なら(試験の列など)
// 今までどおり真ん中へ進んで止まってから走る。
static bool RunFastSlalom(const RunList *list, const float *v_turn) {
    DrivePos dp;
    if (list->start_mm > 0.0f) {
        StartRunBegin(&dp);
        dp.ref_mm += list->start_mm; // 中心(ここから半区画で最初の境界)。目標の距離は置いた所から数える
    } else if (!StartRun(&dp)) {
        SuctionOff();
        return false;
    }
    float ref = dp.ref_mm;
    bool ok = RunList_Drive(list, &ref, 0.0f, 0.0f, v_turn);
    SuctionOff(); // ゴールに着いた(または打ち切った)ので吸引を止める。180° は吸引なしで回る
    if (ok) {
        dp.ref_mm = ref;
        dp.at_center = true;
        // ゴールで止める試験(FastTest_Run)のときは 180° を回らない(斜めで止まっても真ん中へ進まない)。手でスタートへ戻すため(2026-12-11)
        ok = FastEndToCenter(list, &dp, !s_fast_stop_at_goal);
        if (ok && !s_fast_stop_at_goal) ok = TurnBackAtGoal(&dp, s_fast_end_pos, s_fast_end_heading); // ゴールの真ん中で 180°
    }
    if (ok) {
        Indicator_SetStatus(IND_ALL);
        DelayWatching(SEARCH_GOAL_WAIT_MS);
        Indicator_SetStatus(LedIdlePattern());
    } else {
        Ev(LOG_EV_TIMEOUT, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        App_SetTargetVelocity(0.0f);
        DelayWatching(300);
        printf("fast run: timeout\r\n");
    }
    App_ControlLoop_SetEnabled(false);
    return ok;
}

// 指令の列と見積もりの時間を出し、見積もりの時間[s]を返す(経路がなければ 0)。
// v_turn(指令ごとの旋回の速さ)があれば、その速さで数え、種類ごとの速さより遅くした旋回の数も出す
static float PrintRunList(const char *name, const RunList *list, bool ok, const RunProfile *prof,
                          const float *v_turn) {
    if (!ok) {
        printf("[%s] no route\r\n", name);
        return 0.0f;
    }
    float race = 0.0f, total = 0.0f;
    uint16_t bad = 0;
    bool fits = RunList_EstimateRace(list, prof, v_turn, &race, &total, NULL, &bad);
    uint16_t slowed = 0;
    float v_min = 0.0f;
    if (v_turn != NULL) {
        for (uint16_t i = 0; i < list->count; i++) {
            RunType t = (RunType)list->items[i].type;
            if (!RunType_IsTurn(t) || RunType_IsPivot(t) || v_turn[i] <= 0.0f) continue;
            if (v_turn[i] >= s_fast_turn[t].v_mm_s - 1.0f) continue;
            if (slowed == 0 || v_turn[i] < v_min) v_min = v_turn[i];
            slowed++;
        }
    }
    // 規定の時間(スタートの区画を出てからゴールの区画に入るまで)と、止まるまでの時間
    printf("[%s] %.3f s (to stop %.3f s)%s", name, race, total, fits ? "" : " (accel!)");
    if (slowed > 0) printf(", %u turns slowed (min %.0f mm/s)", (unsigned)slowed, v_min);
    printf("\r\n");
    RunList_Print(list);
    printf("start %.0f mm before the center, goal line %u before the stop\r\n", list->start_mm,
           (unsigned)list->goal_tail);
    return race;
}

// 真ん中から真ん中まで cells 区画まっすぐ走って止まる(制御全部乗せのときは、境界から境界の間で壁の補正を使う)。
static bool FastStraight(DrivePos *dp, uint8_t cells) {
    float end = dp->ref_mm + SECTION_MM * (float)cells;
    if (s_fast_all) {
        if (!FastStraightAll(dp->ref_mm, true, &end, true, 0.0f, 0.0f)) return false;
    } else {
        if (!FastStraightTo(end, 0.0f)) return false;
    }
    dp->ref_mm = end;
    dp->at_center = true;
    return true;
}

// 経路どおりに走る(スタートの真ん中 → ゴールの真ん中で止まって 180°)。打ち切ったら false。
static bool RunFast(void) {
    DrivePos dp;
    if (!StartRun(&dp)) {
        SuctionOff();
        return false;
    }

    uint8_t cells = 0; // まとめて走る直進の区画数
    bool ok = true;

    for (uint16_t i = 0; i < s_route.count && ok; i++) {
        Action act = s_route.items[i];
        Ev(LOG_EV_ROUTE_CMD, (float)i, (float)act.type, (float)act.cells, 0.0f, 0.0f);
        if (act.type == ACTION_FORWARD) {
            cells += act.cells;
        } else if (act.type == ACTION_STOP) {
            if (cells > 0) ok = FastStraight(&dp, cells);
            cells = 0;
            break;
        } else {
            // 曲がる: それまでの直進を走って真ん中で止まり、回ってから隣の区画へ(次の直進にまとめる)
            if (cells > 0) ok = ok && FastStraight(&dp, cells);
            int q = Action_QuarterTurns((ActionType)act.type);
            ok = ok && Pivot((q == 1) ? -90.0f : (q == -1) ? 90.0f : 180.0f);
            cells = 1;
        }
    }
    SuctionOff(); // ゴールに着いた(または打ち切った)ので吸引を止める。180° は吸引なしで回る
    if (ok) {
        RouteEnd(&s_fast_end_pos, &s_fast_end_heading);
        ok = TurnBackAtGoal(&dp, s_fast_end_pos, s_fast_end_heading); // ゴールの真ん中で 180°
    }
    if (ok) {
        Indicator_SetStatus(IND_ALL);
        DelayWatching(SEARCH_GOAL_WAIT_MS);
        Indicator_SetStatus(LedIdlePattern());
    } else {
        Ev(LOG_EV_TIMEOUT, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        App_SetTargetVelocity(0.0f);
        DelayWatching(300);
        printf("fast run: timeout\r\n");
    }
    App_ControlLoop_SetEnabled(false);
    return ok;
}

// 最短走行の準備: 探索で flash に残した地図を s_map に読み、分かっている壁だけでスタートからゴールまでの経路を
// 計算し、小回りだけ・大回りありの指令の列も作る(maze_sim の small / large と同じ)。今の s_fast_v /
// s_fast_small_v を使う。地図や経路がなければ false。
static bool PrepareFastRoute(const MazePos *goals, uint8_t goal_count) {
    if (!Flash_ReadUserData(&s_map, sizeof(s_map))) {
        printf("no map in flash. run SEARCH first.\r\n");
        return false;
    }
    MazePos start = { MAZE_START_X, MAZE_START_Y };
    MazeSolver *solver = &s_planner.work.solver; // 探索はしないので、プランナーの作業領域を借りる
    Dijkstra_Compute(solver, &s_map, WALL_VIEW_KNOWN, NULL, goals, goal_count);
    bool route_ok = Dijkstra_BuildRoute(solver, start, DIR_NORTH, true, &s_route);
    MazePrint_Map(&s_map, solver, &start, DIR_NORTH, goals, goal_count);
    if (!route_ok) {
        printf("no route to the goal with known walls.\r\n");
        return false;
    }
    s_route_cost = (float)Dijkstra_Cost(solver, start, DIR_NORTH);
    printf("route (cost %.0f):\r\n", s_route_cost);
    CommandList_Print(&s_route);

    RunProfile prof = ComputeFastTurns();
    // 旋回の速さを指令ごとに決めながら作る(種類ごとの速さのままでは加減速が入りきらない斜め・大回りを、
    // やめる代わりに遅くして使う)。s_fast_v_turn はここでは見積もりの表示にだけ使い、
    // 走る前に FastTurnSpeeds で選んだ列のぶんを決め直す(同じ列からは同じ速さになる)
    float *vt = s_fast_v_turn;
    // スタートは置いた所から止まらずに走り出し、ゴールは区画の中を一番遠くまで進んで止まる(斜めのままも入れる)。
    // 時間は規定の時間(スタートの区画を出てからゴールの区画に入るまで)で比べる(RunPath_FromRouteGoal。2026-12-16)
    RunGoal goal;
    const RunGoal *gp = RunGoal_ForRoute(&s_route, &s_map, WALL_VIEW_KNOWN, goals, goal_count, start, DIR_NORTH, &goal)
                            ? &goal : NULL;
    s_run_small_ok = RunPath_FromRouteGoal(&s_route, &prof, false, false, gp, vt, &s_run_small);
    s_route_est_by_type[1] = PrintRunList("small", &s_run_small, s_run_small_ok, &prof, vt);
    s_run_large_ok = RunPath_FromRouteGoal(&s_route, &prof, true, false, gp, vt, &s_run_large);
    s_route_est_by_type[2] = PrintRunList("large", &s_run_large, s_run_large_ok, &prof, vt);

    // 斜め: 作り方の違う候補をいくつか作って、見積もりの時間が一番短いものを採る(2026-12-10)。
    // 斜めのコストの経路(diag_route)は「道のりが短い」基準でジグザグを安くして選ぶので、旋回の速さが
    // 入っていない。斜めの旋回だけ速さが固定(FAST_D* の 400〜600mm/s)なので、直進を速くすると
    // 「ジグザグを作るための遠回り」が損になる。54 迷路の見積もりで、v2000・加速度 3000・小回り 750・
    // 大回り 1200 / 900 だと 斜めコスト 7 の経路が 13.582 s に対し、ふつうのコストの経路を斜めにした方が
    // 13.169 s。逆に今の既定の速さでは大回り(600)が小回り(500)とほとんど変わらないので、大回りを使わない方が
    // 速い迷路が 29 / 54 ある。どれが速いかは速さと迷路で変わるので、全部作って見積もりで選ぶ
    // (54 迷路の平均: 既定の速さで 20.808 → 20.554 s、v2000 の設定で 13.582 → 13.063 s)。
    // 候補を増やしても、走る前の計算が増えるだけで実機の走りは変わらない(RAM は指令の列1つ分 = 約 0.5KB)。
    static const struct {
        const char *name;
        uint16_t cost;   // 斜めのコスト(0 ならふつうのコストの経路 = 大回り・小回りと同じ経路)
        bool use_large;  // 大回りに置き換えるか
    } kDiagCands[] = {
        { "diag",             MAZE_COST_DIAG_CELL_X10, true  }, // 2026-12-10 より前と同じ
        { "diag(cost 12)",    12u,                     true  }, // 斜めを安くしすぎない経路
        { "diag(no large)",   MAZE_COST_DIAG_CELL_X10, false }, // 大回りが斜めの入りを邪魔する場合
        { "diag(plain route)", 0u,                     true  }, // 遠回りせず、ふつうの経路を斜めにするだけ
    };
    static RunList trial;
    float best = 0.0f;
    bool best_fits = false;
    uint8_t best_c = 0xFFu;
    s_run_diag_ok = false;
    for (uint8_t c = 0; c < (uint8_t)(sizeof(kDiagCands) / sizeof(kDiagCands[0])); c++) {
        const CommandList *src = &s_route;
        if (kDiagCands[c].cost > 0u) {
            DiagRoute_Compute(&s_diag_solver, &s_map, WALL_VIEW_KNOWN, NULL, kDiagCands[c].cost, goals, goal_count);
            if (!DiagRoute_BuildRoute(&s_diag_solver, start, DIR_NORTH, &s_diag_route)) continue;
            src = &s_diag_route;
        }
        RunGoal dgoal; // 斜めのコストの経路は、違うゴールの区画に入ることもある
        const RunGoal *dgp =
            RunGoal_ForRoute(src, &s_map, WALL_VIEW_KNOWN, goals, goal_count, start, DIR_NORTH, &dgoal) ? &dgoal : NULL;
        if (!RunPath_FromRouteGoal(src, &prof, kDiagCands[c].use_large, true, dgp, vt, &trial)) continue;
        float total = 0.0f;
        bool fits = RunList_EstimateRace(&trial, &prof, vt, &total, NULL, NULL, NULL);
        printf("[%s] %.3f s%s\r\n", kDiagCands[c].name, total, fits ? "" : " (accel!)");
        // 加速度が足りる方を優先し、同じなら時間が短い方
        if (!s_run_diag_ok || (fits && !best_fits) || (fits == best_fits && total < best)) {
            s_run_diag = trial;
            best = total;
            best_fits = fits;
            best_c = c;
            s_run_diag_ok = true;
        }
    }
    // 大回りだけ(斜めなし)の方が速ければそれにする。斜めを使う意味がない迷路で遅くならないように
    if (s_run_large_ok && s_route_est_by_type[2] > 0.0f && (!s_run_diag_ok || s_route_est_by_type[2] < best)) {
        s_run_diag = s_run_large;
        best = s_route_est_by_type[2];
        best_c = 0xFFu;
        s_run_diag_ok = true;
    }
    if (s_run_diag_ok) {
        printf("diag: chose %s\r\n", (best_c == 0xFFu) ? "large (no diagonal)" : kDiagCands[best_c].name);
        if (best_c != 0xFFu && kDiagCands[best_c].cost > 0u) {
            // 選んだ候補の区画の経路を s_diag_route に戻してから表示する(途中の候補で上書きしてあるため)
            DiagRoute_Compute(&s_diag_solver, &s_map, WALL_VIEW_KNOWN, NULL, kDiagCands[best_c].cost, goals,
                              goal_count);
            if (DiagRoute_BuildRoute(&s_diag_solver, start, DIR_NORTH, &s_diag_route)) {
                printf("diag route (cost x10 %u):\r\n",
                       (unsigned)DiagRoute_Cost(&s_diag_solver, start, DIR_NORTH));
                CommandList_Print(&s_diag_route);
            }
        }
    }
    // vt は最後に試した候補の速さなので、採った列のぶんを入れ直す(走るときと同じ FastTurnSpeeds で)
    const float *diag_vt = s_run_diag_ok ? FastTurnSpeeds(&s_run_diag) : NULL;
    s_route_est_by_type[3] = PrintRunList("diag", &s_run_diag, s_run_diag_ok, &prof, diag_vt);
    return true;
}

void FastRun_Run(void) {
    const MazePos *goals;
    uint8_t goal_count = GetGoals(&goals);

    // 直進の最高速度・加速度・小回り(スラローム)の速さ・走り方を選ぶ。走り方が LARGE か DIAG なら大回り 90°・180° の速さも選ぶ
    // (選ばなければ FAST_LARGE* の速さ。電源を切るまでそのまま)。
    // 加速度は、最高速度に合う値(FAST_ACCEL_FOR_SPEED_MM_S2)から始める(回さずに決めればその値)。
    // 減速度は加速度から決める(FAST_DECEL_MAX_MM_S2 まで)
    // 最初に吸引を選ぶ(2026-12-12。回さずに決めると吸引なし)。吸引ありなら、速さ・加速度・旋回の速さを吸引ありの表から選び、
    // 走り出す前にファンを回す(SuctionOn。params.h の SPEED_SELECT_FAST_SUCTION_* の説明)
    static const float kSuctionChoice[] = { 1.0f, 2.0f };
    s_fast_suction = (ModeUI_SelectValue("SUCTION(1 OFF 2 ON)", "", kSuctionChoice, 2u, 1.0f) == 2.0f);
    const float *speeds = s_fast_suction ? kFastSuctionSpeeds : kFastSpeeds;
    uint8_t nv = s_fast_suction ? (uint8_t)(sizeof(kFastSuctionSpeeds) / sizeof(kFastSuctionSpeeds[0]))
                                : (uint8_t)(sizeof(kFastSpeeds) / sizeof(kFastSpeeds[0]));
    const float *accels = s_fast_suction ? kSuctionAccels : kAccels;
    const uint8_t na = s_fast_suction ? (uint8_t)(sizeof(kSuctionAccels) / sizeof(kSuctionAccels[0]))
                                      : (uint8_t)(sizeof(kAccels) / sizeof(kAccels[0]));
    const float *smalls = s_fast_suction ? kFastSuctionSmallSpeeds : kFastSmallSpeeds;
    uint8_t ns = s_fast_suction ? (uint8_t)(sizeof(kFastSuctionSmallSpeeds) / sizeof(kFastSuctionSmallSpeeds[0]))
                                : (uint8_t)(sizeof(kFastSmallSpeeds) / sizeof(kFastSmallSpeeds[0]));
    const float *l90s = s_fast_suction ? kFastSuctionLarge90Speeds : kFastLarge90Speeds;
    uint8_t n90 = s_fast_suction ? (uint8_t)(sizeof(kFastSuctionLarge90Speeds) / sizeof(kFastSuctionLarge90Speeds[0]))
                                 : (uint8_t)(sizeof(kFastLarge90Speeds) / sizeof(kFastLarge90Speeds[0]));
    const float *l180s = s_fast_suction ? kFastSuctionLarge180Speeds : kFastLarge180Speeds;
    uint8_t n180 = s_fast_suction
                   ? (uint8_t)(sizeof(kFastSuctionLarge180Speeds) / sizeof(kFastSuctionLarge180Speeds[0]))
                   : (uint8_t)(sizeof(kFastLarge180Speeds) / sizeof(kFastLarge180Speeds[0]));

    s_fast_v = ModeUI_SelectValue("SPEED", "mm/s", speeds, nv, FAST_V_MM_S);
    SetFastAccelForSpeed();
    uint8_t a_start = 0;
    for (uint8_t i = 0; i < na; i++) {
        if (accels[i] <= s_fast_accel) a_start = i; // 表の値以下で一番近いもの
    }
    s_fast_accel = ModeUI_SelectValueFrom("ACCEL", "mm/s2", accels, na, a_start, s_fast_accel);
    s_fast_decel = 0.0f; // 加速度と FAST_DECEL_MAX_MM_S2(吸引ありなら FAST_SUCTION_DECEL_MAX_MM_S2)の小さい方
    s_fast_small_v = ModeUI_SelectValue("SMALL TURN", "mm/s", smalls, ns, FAST_SMALL_V_MM_S);
    // 走り方: 1 SMALL、2 LARGE、3 PIVOT、4 DIAG(下の type は 0 PIVOT、1 SMALL、2 LARGE、3 DIAG)
    static const float kTurnValues[] = { 1.0f, 2.0f, 3.0f, 4.0f };
    float turn = ModeUI_SelectValue("TURN(1 SMALL 2 LARGE 3 PIVOT 4 DIAG)", "", kTurnValues, 4u, 1.0f);
    uint8_t type = (turn == 4.0f) ? 3u : (turn == 3.0f) ? 0u : (turn == 2.0f) ? 2u : 1u;
    if (type == 2u || type == 3u) {
        // 大回りの速さ(2026-11-08)。回さずに決めれば FAST_LARGE* の速さ。DIAG も大回りを使うので選ぶ
        s_fast_large90_v = ModeUI_SelectValue("LARGE90", "mm/s", l90s, n90, FAST_LARGE90_V_MM_S);
        s_fast_large180_v = ModeUI_SelectValue("LARGE180", "mm/s", l180s, n180, FAST_LARGE180_V_MM_S);
    }
    // 速さを選び終えたらピピピと鳴らし、続けて壁の補正を1つずつ選ぶ(回さずに決めると補正なし、横のずれの FB は ON、
    // 曲線の最中の横のずれの FB は OFF)。
    // どれかを入れたら制御全部乗せ(s_fast_all)の走りで、選んだものだけを使う(2026-11-21。ユーザーの依頼)。
    // 呼ぶ前に s_fast_all が立っている(壁の補正を呼ぶ側で決めてある)ときは選ばない。
    // 2026-11-07〜11-30 は制御全部乗せ(FAST_ALL)がこの道を通っていた
    if (!s_fast_all) {
        static const float kTwo[] = { 1.0f, 2.0f };
        Sound_Ready();
        Sound_Wait();
        s_search_corr = 0u;
        if (ModeUI_SelectValue("WALL(1 OFF 2 ON)", "", kTwo, 2u, 1.0f) == 2.0f) s_search_corr |= CORR_WALL;
        if (ModeUI_SelectValue("EDGE(1 OFF 2 ON)", "", kTwo, 2u, 1.0f) == 2.0f) s_search_corr |= CORR_EDGE;
        if (ModeUI_SelectValue("SLALOM FRONT(1 OFF 2 ON)", "", kTwo, 2u, 1.0f) == 2.0f) s_search_corr |= CORR_SFRONT;
        if (ModeUI_SelectValue("TURN BACK ALIGN(1 OFF 2 ON)", "", kTwo, 2u, 1.0f) == 2.0f) s_search_corr |= CORR_FALIGN;
        if (ModeUI_SelectValue("LAT FB(1 ON 2 OFF)", "", kTwo, 2u, 1.0f) == 2.0f) s_search_corr |= CORR_LAT_OFF;
        // 横のずれの FB を使うときだけ、曲線の最中も効かせるかを選ぶ(2026-11-29。回さずに決めると直進の間だけ)
        if (!(s_search_corr & CORR_LAT_OFF)
            && ModeUI_SelectValue("LAT IN TURN(1 OFF 2 ON)", "", kTwo, 2u, 1.0f) == 2.0f) {
            s_search_corr |= CORR_LAT_TURN;
        }
        s_fast_all = (s_search_corr & CORR_ALL) != 0u;
    }
    printf("FAST RUN: v=%.0f mm/s accel=%.0f decel=%.0f, small turn %.0f mm/s, large90 %.0f, large180 %.0f mm/s\r\n",
           s_fast_v, s_fast_accel, FastDecel(), s_fast_small_v, s_fast_large90_v, s_fast_large180_v);
    printf("FAST RUN: suction %s\r\n", s_fast_suction ? "ON (fan 2.4 V, suction model: V0/B, slip K x SUCTION_SLIP_K_SCALE, turn F x SUCTION_TURN_F_SCALE)"
                                                      : "OFF");
    printf("FAST RUN: turn speed per command\r\n");
    printf("FAST RUN: corr wall %s edge %s slalom-front %s turn-back-align %s, lateral FB %s (in turn %s)\r\n",
           (s_search_corr & CORR_WALL) ? "ON" : "OFF", (s_search_corr & CORR_EDGE) ? "ON" : "OFF",
           (s_search_corr & CORR_SFRONT) ? "ON" : "OFF", (s_search_corr & CORR_FALIGN) ? "ON" : "OFF",
           (s_search_corr & CORR_LAT_OFF) ? "OFF" : "ON",
           (s_search_corr & CORR_LAT_TURN) ? "ON" : "OFF");
    PrintSettings(goals, goal_count);

    if (FailSafe_IsTripped()) FailSafe_Halt(); // 起動時の低電圧など

    if (!PrepareFastRoute(goals, goal_count)) {
        ModeUI_WaitClickBlinking(IND_ALL); // 地図・経路がないことを全部の LED の点滅で知らせる
        while (1) {
            if (FailSafe_IsTripped()) FailSafe_Halt();
            Timer_DelayMs(10);
        }
    }

    static const char *const kTypes[] = { "PIVOT", "SMALL", "LARGE", "DIAG" };
    if ((type == 1 && !s_run_small_ok) || (type == 2 && !s_run_large_ok) || (type == 3 && !s_run_diag_ok)) {
        printf("%s: no run list. reset and choose another type\r\n", kTypes[type]);
        ModeUI_WaitClickBlinking(IND_ALL);
        while (1) {
            if (FailSafe_IsTripped()) FailSafe_Halt();
            Timer_DelayMs(10);
        }
    }
    while (1) {
        // 手かざしで走り出す(終わったら、同じ設定で次の手かざしを待つ。クリックは無視する)
        printf("put in the start cell (facing north). run type: %s  (hand: START)\r\n", kTypes[type]);
        Indicator_ClearNumber();
        while (ModeUI_WaitHandStartOrClick()) {
        }

        s_run_kind = 1.0f; // 最短走行の走り方
        s_run_type = (float)type;
        s_route_count = (type == 0) ? s_route.count : (type == 1) ? s_run_small.count
                      : (type == 2) ? s_run_large.count : s_run_diag.count;
        s_route_est = s_route_est_by_type[type];
        PrepareStart("fast");
        const RunList *list = (type == 1) ? &s_run_small : (type == 2) ? &s_run_large : &s_run_diag;
        bool done = (type == 0) ? RunFast() : RunFastSlalom(list, FastTurnSpeeds(list));
        LogMap(); // 走った地図(flash から読んだもの)
        EndRunLog();
        printf("fast run (%s) %s\r\n", kTypes[type], done ? "finished" : "stopped");
        if (done && !s_log_failed) Sound_Finish(); // ログを残せなかったときは EndRunLog の失敗の音のまま
    }
}

// ---- サーキット(RUN の CIRCUIT。2026-12-20)----
// 支部サーキット(クラシックの迷路の外周を 2 周してタイムを競う東日本支部のオリジナル種目)用のモード。
// コースは外周 1 区画幅のリングで分岐がないので、地図も経路計算も flash も使わない。指令の列を外周の形から
// 直接組んで走る(斜めの旋回の試験 DiagTest_Run と同じ作り)。
//
// 時計回り(スタートの区画 (0,0) に北向きで置き、北へ出て右へ曲がる)の 1 周は「直進 → 大回り 90°」× 4。
// 直進の長さは、1 周目の最初だけ MAZE_SIZE−2 区画(スタートの区画の中心 → 最初の角の大回りが始まる区画の中心)、
// それ以外は MAZE_SIZE−3 区画(角を抜けた区画の中心 → 次の角が始まる区画の中心)。大回り 90° は「0 R 0」
// (区画の中心 → 2 つ先の区画の中心)なので、角の区画はこの指令が受け持つ。
// 大回り 90° の円弧(半径 1 区画 = 180mm)は、角の内側の柱から約 53mm・外周の壁から約 200mm 離れて通る。
//
// スタートは置いた所(後ろの壁に尾を付けた所)から中心で止まらずに走り出す(start_mm。最短走行と同じ)。
// 最後の周でスタートの区画の角を抜けたら、次の辺をまっすぐ進んで止まる(止まるまでの長さ = CircuitRunoutHalves)。
// 規定の時間はスタートの線を越えた所までなので、止まるまでの分は goal_tail に入れて見積もりから外す。
// 曲がり方は大回り 90° だけ(外周の角は前後に 1 区画ずつあるので、小回りにする意味がない)。旋回の速さも
// 指令ごとには決めない(FastTurnSpeeds を使わない。旋回の前後が長い直進なので、遅くする必要がない)。
#define CIRCUIT_CMDS_PER_LAP 8u                                   // 1 周の指令の数(直進 4 + 大回り 90° 4)
#define CIRCUIT_FIRST_HALVES ((uint8_t)(2u * (MAZE_SIZE - 2u)))   // 1 周目の最初の直進[半区画]
#define CIRCUIT_SIDE_HALVES  ((uint8_t)(2u * (MAZE_SIZE - 3u)))   // それ以外の 1 辺の直進[半区画]
#define CIRCUIT_RUNOUT_MAX_HALVES ((uint32_t)(2u * (MAZE_SIZE - 3u))) // 止まるまでの長さの上限(1 辺まで)
#define CIRCUIT_LAPS_MAX     8u                                   // 周回数の上限(RUN_LIST_MAX に収まる)

static RunList s_circuit;       // 全部の指令(見積もりと形の確かめに使う)
static RunList s_circuit_slice; // 1 周ぶんを取り出して走る列(周回ごとの時間を測るため、周ごとに分けて走る)
static uint32_t s_circuit_lap_ms[CIRCUIT_LAPS_MAX]; // 周回ごとの時間[ms]
static uint8_t s_circuit_laps_done = 0u;            // そのうち走り切った周の数(打ち切ったら途中まで)

static RunCommand CircuitCmd(RunType type, uint8_t halves) {
    RunCommand c = { (uint8_t)type, halves };
    return c;
}

// 最後の周でスタートの線を越えた後、止まるまでの長さ[半区画]。最後の大回りは区画 (0,1) の中心で抜けるので、
// そこから (0, CIRCUIT_STOP_CELL_Y) の中心までの 2 × (CIRCUIT_STOP_CELL_Y − 1) 半区画(2026-12-20、ユーザーの依頼で
// 止まる区画を (0,8) に決めた。前は止まれる距離 + 余裕で決めていて、(0,3) あたりで止まっていた)。
// 大回りを抜けた速さから止まれる距離に CIRCUIT_RUNOUT_MARGIN_MM を足した長さより短いときだけ、そちらへ延ばす
_Static_assert(CIRCUIT_STOP_CELL_Y >= 2u && CIRCUIT_STOP_CELL_Y <= MAZE_SIZE - 2u, "CIRCUIT_STOP_CELL_Y out of range");
static uint8_t CircuitRunoutHalves(void) {
    uint32_t halves = 2u * (CIRCUIT_STOP_CELL_Y - 1u);
    float decel = FastDecel();
    float d = CIRCUIT_RUNOUT_MARGIN_MM;
    if (decel > 0.0f) d += s_fast_large90_v * s_fast_large90_v / (2.0f * decel);
    uint32_t need = (uint32_t)ceilf(d / HALF_SECTION_MM);
    if (need > halves) {
        printf("CIRCUIT: (0,%u) is too near to stop, stop %u halves after the last corner\r\n",
               (unsigned)CIRCUIT_STOP_CELL_Y, (unsigned)need);
        halves = need;
    }
    if (halves > CIRCUIT_RUNOUT_MAX_HALVES) halves = CIRCUIT_RUNOUT_MAX_HALVES;
    return (uint8_t)halves;
}

// 外周を laps 周する指令の列を作る(時計回り)。形が正しいか(区画の経路に戻せるか)も確かめる
static bool BuildCircuit(uint8_t laps, uint8_t runout_halves, RunList *out) {
    RunList_Clear(out);
    for (uint8_t lap = 0; lap < laps; lap++) {
        for (uint8_t side = 0; side < 4u; side++) {
            uint8_t halves = (lap == 0u && side == 0u) ? CIRCUIT_FIRST_HALVES : CIRCUIT_SIDE_HALVES;
            if (!RunList_Push(out, CircuitCmd(RUN_STRAIGHT, halves))) return false;
            if (!RunList_Push(out, CircuitCmd(RUN_LARGE90_R, 0u))) return false;
        }
    }
    if (!RunList_Push(out, CircuitCmd(RUN_STRAIGHT, runout_halves))) return false;
    if (!RunList_Push(out, CircuitCmd(RUN_STOP, 0u))) return false;
    out->start_mm = RUN_START_BACK_MM; // 置いた所から走り出す(スタートの区画の中心では止まらない)
    out->goal_tail = runout_halves;    // 止まるまでの最後の直進は規定の時間に入れない
    static CommandList check;          // 区画の経路(1区画ずつの指令)。スタックに置くには大きいので static
    return RunList_ToRoute(out, &check);
}

// 指令 from から to−1 までを取り出して走る(終わりに STOP を足す)。切れ目は大回りの後なので、列を分けても
// 走りは変わらない(大回りの後ろのオフセットは、次が直進なら旋回の速さのまま進むため。RunList_Drive)
static bool CircuitDriveSlice(uint16_t from, uint16_t to, float *ref) {
    RunList_Clear(&s_circuit_slice);
    for (uint16_t i = from; i < to; i++) {
        if (!RunList_Push(&s_circuit_slice, s_circuit.items[i])) return false;
    }
    if (!RunList_Push(&s_circuit_slice, CircuitCmd(RUN_STOP, 0u))) return false;
    return RunList_Drive(&s_circuit_slice, ref, 0.0f, 0.0f, NULL); // 旋回は種類ごとの速さ
}

// 1 回ぶん走る(置いた所 → laps 周 → 止まるまで)。周回ごとの時間を s_circuit_lap_ms に入れ、
// 止まるまでの時間を *total_ms に入れる。打ち切ったら false
static bool CircuitDrive(uint8_t laps, uint32_t *total_ms) {
    DrivePos dp;
    StartRunBegin(&dp);              // 置いた所から止まらずに走り出す(StartSequence は通らない)
    dp.ref_mm += s_circuit.start_mm; // 中心(ここから半区画で最初の境界)。目標の距離は置いた所から数える
    float ref = dp.ref_mm;
    Ev(LOG_EV_CIRCUIT, (float)laps, 1.0f, (float)(MAZE_SIZE - 3u), s_route_est, (float)s_circuit.goal_tail);
    uint32_t t0 = Timer_GetMs();
    uint32_t t_lap = t0;
    bool ok = true;
    uint16_t i = 0;
    s_circuit_laps_done = 0u;
    for (uint8_t lap = 0; lap < laps && ok; lap++) {
        Indicator_ShowCount((uint8_t)(lap + 1u)); // 今何周目か(シフトレジスタの棒)
        ok = CircuitDriveSlice(i, (uint16_t)(i + CIRCUIT_CMDS_PER_LAP), &ref);
        i = (uint16_t)(i + CIRCUIT_CMDS_PER_LAP);
        uint32_t now = Timer_GetMs();
        s_circuit_lap_ms[lap] = now - t_lap;
        if (ok) s_circuit_laps_done = (uint8_t)(lap + 1u);
        t_lap = now;
        Ev(LOG_EV_CIRCUIT_LAP, (float)(lap + 1u), (float)s_circuit_lap_ms[lap], (float)(now - t0),
           ok ? 1.0f : 0.0f, 0.0f);
    }
    if (ok) ok = CircuitDriveSlice(i, (uint16_t)(s_circuit.count - 1u), &ref); // 最後の直進(止まるまで)
    *total_ms = Timer_GetMs() - t0;
    SuctionOff(); // 止まった(または打ち切った)ので吸引を止める
    if (ok) {
        Indicator_SetStatus(IND_ALL);
        DelayWatching(SEARCH_GOAL_WAIT_MS);
        Indicator_SetStatus(LedIdlePattern());
    } else {
        Ev(LOG_EV_TIMEOUT, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        App_SetTargetVelocity(0.0f);
        DelayWatching(300);
        printf("circuit: timeout\r\n");
    }
    App_ControlLoop_SetEnabled(false);
    return ok;
}

void CircuitRun_Run(void) {
    // 速さ・加速度・減速度はサーキット用の表から選ぶ(params.h の CIRCUIT_*。吸引ありなら吸引ありの表。2026-12-20)。
    // 大回り 90° の速さは RUN の FAST と同じ表。
    // 小回り・180°・斜めは外周では使わないので選ばない(小回りの速さは旋回の形の計算にだけ入る)
    static const float kCircuitSpeeds[] = CIRCUIT_V_MM_S;
    static const float kCircuitSuctionSpeeds[] = CIRCUIT_SUCTION_V_MM_S;
    static const float kCircuitSuctionAccels[] = CIRCUIT_SUCTION_ACCEL_MM_S2;
    static const float kCircuitSuctionDecels[] = CIRCUIT_SUCTION_DECEL_MM_S2;
    static const float kCircuitDecels[] = CIRCUIT_DECEL_MM_S2;
    static const float kSuctionChoice[] = { 1.0f, 2.0f };
    s_fast_suction = (ModeUI_SelectValue("SUCTION(1 OFF 2 ON)", "", kSuctionChoice, 2u, 1.0f) == 2.0f);
    const float *speeds = s_fast_suction ? kCircuitSuctionSpeeds : kCircuitSpeeds;
    uint8_t nv = s_fast_suction ? (uint8_t)(sizeof(kCircuitSuctionSpeeds) / sizeof(kCircuitSuctionSpeeds[0]))
                                : (uint8_t)(sizeof(kCircuitSpeeds) / sizeof(kCircuitSpeeds[0]));
    const float *accels = s_fast_suction ? kCircuitSuctionAccels : kAccels;
    uint8_t na = s_fast_suction ? (uint8_t)(sizeof(kCircuitSuctionAccels) / sizeof(kCircuitSuctionAccels[0]))
                                : (uint8_t)(sizeof(kAccels) / sizeof(kAccels[0]));
    const float *decels = s_fast_suction ? kCircuitSuctionDecels : kCircuitDecels;
    uint8_t nd = s_fast_suction ? (uint8_t)(sizeof(kCircuitSuctionDecels) / sizeof(kCircuitSuctionDecels[0]))
                                : (uint8_t)(sizeof(kCircuitDecels) / sizeof(kCircuitDecels[0]));
    const float *l90s = s_fast_suction ? kFastSuctionLarge90Speeds : kFastLarge90Speeds;
    uint8_t n90 = s_fast_suction ? (uint8_t)(sizeof(kFastSuctionLarge90Speeds) / sizeof(kFastSuctionLarge90Speeds[0]))
                                 : (uint8_t)(sizeof(kFastLarge90Speeds) / sizeof(kFastLarge90Speeds[0]));

    s_fast_v = ModeUI_SelectValue("SPEED", "mm/s", speeds, nv, FAST_V_MM_S);
    // 加速度・減速度は、最高速度に合う値(FAST の表。3000 より上は 3000 の値)以下で一番近いものから始める
    SetFastAccelForSpeed();
    s_fast_decel = 0.0f;
    float decel_def = FastDecel(); // 加速度と FAST_DECEL_MAX_MM_S2(吸引ありなら FAST_SUCTION_DECEL_MAX_MM_S2)の小さい方
    uint8_t a_start = 0;
    for (uint8_t i = 0; i < na; i++) {
        if (accels[i] <= s_fast_accel) a_start = i; // 表の値以下で一番近いもの
    }
    s_fast_accel = ModeUI_SelectValueFrom("ACCEL", "mm/s2", accels, na, a_start, s_fast_accel);
    uint8_t d_start = 0;
    for (uint8_t i = 0; i < nd; i++) {
        if (decels[i] <= decel_def) d_start = i;
    }
    s_fast_decel = ModeUI_SelectValueFrom("DECEL", "mm/s2", decels, nd, d_start, decel_def); // 選んだ値をそのまま使う
    s_fast_large90_v = ModeUI_SelectValue("LARGE90", "mm/s", l90s, n90, FAST_LARGE90_V_MM_S);
    s_fast_small_v = FAST_SMALL_V_MM_S; // 外周では使わない(旋回の形の計算にだけ入る)
    // 周回数は選ばない(規定の 2 周だけ走る。2026-12-20、ユーザーの依頼)
    uint8_t laps = CIRCUIT_LAPS;
    _Static_assert(CIRCUIT_LAPS >= 1u && CIRCUIT_LAPS <= CIRCUIT_LAPS_MAX, "CIRCUIT_LAPS out of range");
    // 横壁追従(回さずに決めると使わない)。外周は両側に壁が途切れずに続くので、長い直進で効くはず
    // (壁切れ・前壁合わせは外周に壁の切れ目も曲がる前の前壁もないので選ばない)
    static const float kTwo[] = { 1.0f, 2.0f };
    Sound_Ready();
    Sound_Wait();
    s_search_corr = 0u;
    if (ModeUI_SelectValue("WALL(1 OFF 2 ON)", "", kTwo, 2u, 1.0f) == 2.0f) s_search_corr |= CORR_WALL;
    s_fast_all = (s_search_corr & CORR_ALL) != 0u;

    s_step_timeout_ms = CIRCUIT_STEP_TIMEOUT_MS; // 外周の直進は 14 区画あるので、打ち切りを延ばす
    RunProfile prof = ComputeFastTurns();
    uint8_t runout = CircuitRunoutHalves();
    printf("CIRCUIT: %u laps clockwise around the outer loop of the %u x %u maze (straight %u cells between corners)\r\n",
           (unsigned)laps, (unsigned)MAZE_SIZE, (unsigned)MAZE_SIZE, (unsigned)(MAZE_SIZE - 3u));
    printf("CIRCUIT: v=%.0f mm/s accel=%.0f decel=%.0f, large90 %.0f mm/s, run-out %u halves (%.0f mm)\r\n",
           s_fast_v, s_fast_accel, FastDecel(), s_fast_large90_v, (unsigned)runout,
           (double)((float)runout * HALF_SECTION_MM));
    printf("CIRCUIT: suction %s, corr wall %s\r\n", s_fast_suction ? "ON (fan 2.4 V)" : "OFF",
           (s_search_corr & CORR_WALL) ? "ON" : "OFF");
    {
        // 最高速度の手前で加速しているときの並進の FF の電圧の見積もり(A·v + V0 + B·a)。電池より高ければ PWM が頭打ちする
        float v_m_s = s_fast_v * 0.001f;
        float a_m_s2 = s_fast_accel * 0.001f;
        float v_need = s_fast_suction ? (MODEL_A * v_m_s + MODEL_V0_SUCTION + MODEL_B_SUCTION * a_m_s2)
                                      : (MODEL_A * v_m_s + MODEL_V0 + MODEL_B * a_m_s2);
        float vbat = FailSafe_GetFilteredVoltage();
        printf("CIRCUIT: FF voltage near v max while accelerating %.2f V (battery %.2f V)%s\r\n", (double)v_need,
               (double)vbat, (v_need > vbat - 1.0f) ? "  ** may saturate: lower SPEED or ACCEL **" : "");
    }

    if (FailSafe_IsTripped()) FailSafe_Halt(); // 起動時の低電圧など

    if (!BuildCircuit(laps, runout, &s_circuit)) {
        printf("CIRCUIT: could not build the run list\r\n");
        ModeUI_WaitClickBlinking(IND_ALL);
        while (1) {
            if (FailSafe_IsTripped()) FailSafe_Halt();
            Timer_DelayMs(10);
        }
    }
    float est = PrintRunList("circuit", &s_circuit, true, &prof, NULL);

    while (1) {
        // 手かざしで走り出す(終わったら、同じ設定で次の手かざしを待つ。クリックは無視する)
        printf("put in the start cell (facing north, tail on the back wall). %u laps (hand: START)\r\n",
               (unsigned)laps);
        Indicator_ClearNumber();
        while (ModeUI_WaitHandStartOrClick()) {
        }

        s_run_kind = 1.0f; // 最短走行の走り方
        s_run_type = 5.0f; // 5 = サーキット(log_event.h の LOG_EV_RUN_TYPE)
        s_route_cost = 0.0f;
        s_route_count = s_circuit.count;
        s_route_est = est;
        PrepareStart("circuit");
        uint32_t total_ms = 0;
        bool done = CircuitDrive(laps, &total_ms);
        EndRunLog();
        // 周回ごとの時間。1 周目は置いた所からなので、規定の時間(スタートの線を越えてから)より長い。
        // 2 周目からは同じ所(スタートの区画の角を抜けた所)どうしの間なので、そのまま 1 周の時間になる
        for (uint8_t lap = 0; lap < s_circuit_laps_done; lap++) {
            printf("lap %u: %.3f s%s\r\n", (unsigned)(lap + 1u), (double)((float)s_circuit_lap_ms[lap] * 0.001f),
                   (lap == 0u) ? " (from the start cell)" : "");
        }
        if (s_circuit_laps_done < laps) printf("lap %u: stopped\r\n", (unsigned)(s_circuit_laps_done + 1u));
        printf("circuit %s: %.3f s to stop (estimate %.3f s for the race time)\r\n", done ? "finished" : "stopped",
               (double)((float)total_ms * 0.001f), (double)est);
        if (done && !s_log_failed) Sound_Finish(); // ログを残せなかったときは EndRunLog の失敗の音のまま
    }
}

// ---- 斜めの旋回の試験(RUN の TEST の DIAG)----
// 指令の列は区画の経路からの置き換えではなく、決まった形を直接組む(置き換えだと、速い方の小回りに戻されることがある)。
// 形(右回り。x が東、y が北で、置いた区画が (0, 0)。左回りは x が西へ。5×7 の試しの迷路に収まる。2026-11-07 に作り直した):
//   1 45  : S3 D45IN_R D2 D45OUT_L S1               (0,0)〜(0,3) (1,3) (1,4) (2,4) (2,5) (2,6) で北向きに止まる
//   2 135 : S3 D135IN_R D2 D135OUT_L S3             (0,0)〜(0,2) (1,2) (1,1) (2,1) (2,0) (3,0) (3,1) (3,2) で北向き
//   3 V90 : S3 D45IN_R D2 DV90_R D2 D45OUT_R S1     (0,0)〜(0,3) (1,3) (1,4) (2,4) (3,4) (3,3) (4,3) (4,2) (4,1) で南向き
//   4 V90P: S3 D45IN_R D1 DV90P_R D1 D45OUT_R S3    (0,0)〜(0,3) (1,3) (1,4) (2,4) (2,3) (3,3) (3,2) (3,1) (3,0) で南向き
// (maze_sim の logic で、区画の経路に戻せること・通る区画を確かめた。通る区画の間の壁は外しておく)

// 左右を入れ替えた旋回
static RunType MirrorTurn(RunType t) {
    if (!RunType_IsTurn(t)) return t;
    float deg = RunType_TurnDeg(t);
    // 右と左は隣どうしの番号(右が先)
    return (deg > 0.0f) ? (RunType)((int)t + 1) : (RunType)((int)t - 1);
}

static bool BuildDiagTest(int pattern, bool right, RunList *out) {
    static const RunCommand k45[] = { { RUN_STRAIGHT, 3 }, { RUN_D45IN_R, 0 }, { RUN_DIAG, 2 }, { RUN_D45OUT_L, 0 },
                                      { RUN_STRAIGHT, 1 }, { RUN_STOP, 0 } };
    static const RunCommand k135[] = { { RUN_STRAIGHT, 3 }, { RUN_D135IN_R, 0 }, { RUN_DIAG, 2 }, { RUN_D135OUT_L, 0 },
                                       { RUN_STRAIGHT, 3 }, { RUN_STOP, 0 } };
    static const RunCommand kV90[] = { { RUN_STRAIGHT, 3 }, { RUN_D45IN_R, 0 }, { RUN_DIAG, 2 }, { RUN_DV90_R, 0 },
                                       { RUN_DIAG, 2 }, { RUN_D45OUT_R, 0 }, { RUN_STRAIGHT, 1 }, { RUN_STOP, 0 } };
    static const RunCommand kV90P[] = { { RUN_STRAIGHT, 3 }, { RUN_D45IN_R, 0 }, { RUN_DIAG, 1 }, { RUN_DV90P_R, 0 },
                                        { RUN_DIAG, 1 }, { RUN_D45OUT_R, 0 }, { RUN_STRAIGHT, 3 }, { RUN_STOP, 0 } };
    const RunCommand *src = (pattern == 2) ? k135 : (pattern == 3) ? kV90 : (pattern == 4) ? kV90P : k45;
    RunList_Clear(out);
    for (int i = 0;; i++) {
        RunCommand c = src[i];
        if (!right) c.type = (uint8_t)MirrorTurn((RunType)c.type);
        if (!RunList_Push(out, c)) return false;
        if (c.type == RUN_STOP) break;
    }
    CommandList check;
    return RunList_ToRoute(out, &check); // 形が正しいか(区画の経路に戻せるか)
}

void DiagTest_Run(void) {
    static const float kPatterns[] = { 1.0f, 2.0f, 3.0f, 4.0f };
    static const float kSides[] = { 1.0f, 2.0f };
    static const char *const kNames[] = { "", "45", "135", "V90", "V90P" };
    static const char *const kAreas[] = { "", "x 0..2, y 0..6, stop at (2,6) facing N", "x 0..3, y 0..2, stop at (3,2) facing N",
                                          "x 0..4, y 0..4, stop at (4,1) facing S", "x 0..3, y 0..4, stop at (3,0) facing S" };
    int pattern = (int)ModeUI_SelectValue("DIAG(1 45 2 135 3 V90 4 V90P)", "", kPatterns, 4u, 1.0f);
    bool right = ModeUI_SelectValue("SIDE(1 RIGHT 2 LEFT)", "", kSides, 2u, 1.0f) == 1.0f;
    s_fast_v = ModeUI_SelectValue("SPEED", "mm/s", kFastSpeeds, (uint8_t)(sizeof(kFastSpeeds) / sizeof(kFastSpeeds[0])),
                                  FAST_V_MM_S);
    SetFastAccelForSpeed();
    s_fast_decel = 0.0f;
    RunProfile prof = ComputeFastTurns();
    if (FailSafe_IsTripped()) FailSafe_Halt();
    if (!BuildDiagTest(pattern, right, &s_run_diag)) {
        printf("DIAG TEST: could not build the run list\r\n");
        ModeUI_WaitClickBlinking(IND_ALL);
        while (1) {
            if (FailSafe_IsTripped()) FailSafe_Halt();
            Timer_DelayMs(10);
        }
    }
    printf("DIAG TEST %s %s: v=%.0f accel=%.0f. area (cells, %s): %s\r\n", kNames[pattern], right ? "RIGHT" : "LEFT",
           s_fast_v, s_fast_accel, right ? "x to the east" : "x to the west", kAreas[pattern]);
    float est = PrintRunList("diag test", &s_run_diag, true, &prof, NULL);
    while (1) {
        printf("put in the cell (0,0) facing north (hand: START)\r\n");
        Indicator_ClearNumber();
        while (ModeUI_WaitHandStartOrClick()) {
        }
        s_run_kind = 1.0f; // 最短走行の走り方(4 = 斜めの旋回の試験)
        s_run_type = 4.0f;
        s_route_count = s_run_diag.count;
        s_route_est = est;
        PrepareStart("diag");
        DrivePos dp;
        bool done = StartRun(&dp);
        if (done) {
            Ev(LOG_EV_DIAG_TEST, (float)pattern, right ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f);
            float ref = dp.ref_mm;
            done = RunList_Drive(&s_run_diag, &ref, 0.0f, 0.0f, NULL); // 試験は種類ごとの速さで走る
        }
        if (!done) {
            Ev(LOG_EV_TIMEOUT, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f);
            App_SetTargetVelocity(0.0f);
        }
        DelayWatching(300);
        App_ControlLoop_SetEnabled(false);
        EndRunLog();
        printf("diag test %s\r\n", done ? "finished" : "stopped");
    }
}

// ---- 経路の計算時間の試験(RUN の TEST の PLAN)----
static void PlanBenchOne(const char *name, const WallMap *map, const MazePos *goals, uint8_t goal_count) {
    const MazePos start = { MAZE_START_X, MAZE_START_Y };
    const uint32_t n = PLAN_BENCH_REPEAT;
    MazeSolver *ms = &s_planner.work.solver; // 探索はしないので、プランナーの作業領域を借りる
    uint32_t t0 = Timer_GetMs();
    for (uint32_t i = 0; i < n; i++) Dijkstra_ComputeFrom(ms, map, WALL_VIEW_SEARCH, NULL, goals, goal_count, start, DIR_NORTH);
    uint32_t t1 = Timer_GetMs();
    s_diag_solver.heap_only = true;
    for (uint32_t i = 0; i < n; i++) {
        DiagRoute_ComputeFrom(&s_diag_solver, map, WALL_VIEW_SEARCH, NULL, MAZE_COST_DIAG_CELL_X10, goals, goal_count,
                              start, DIR_NORTH);
    }
    uint32_t t2 = Timer_GetMs();
    s_diag_solver.heap_only = false;
    for (uint32_t i = 0; i < n; i++) {
        DiagRoute_ComputeFrom(&s_diag_solver, map, WALL_VIEW_SEARCH, NULL, MAZE_COST_DIAG_CELL_X10, goals, goal_count,
                              start, DIR_NORTH);
    }
    uint32_t t3 = Timer_GetMs();
    bool bucket = s_diag_solver.use_bucket;
    for (uint32_t i = 0; i < n; i++) {
        DiagRoute_Compute(&s_diag_solver, map, WALL_VIEW_KNOWN, NULL, MAZE_COST_DIAG_CELL_X10, goals, goal_count);
    }
    uint32_t t4 = Timer_GetMs();
    float k = 1000.0f / (float)n; // [ms] → 1回あたり [µs]
    printf("%s: dijkstra %.0f us, diag (heap) %.0f us, diag (bucket%s) %.0f us, diag all nodes (fast run) %.0f us\r\n",
           name, (float)(t1 - t0) * k, (float)(t2 - t1) * k, bucket ? "" : " NOT USED", (float)(t3 - t2) * k,
           (float)(t4 - t3) * k);
}

void PlanBench_Run(void) {
    const MazePos *goals;
    uint8_t goal_count = GetGoals(&goals);
    static const MazePos kCenter[MAZE_GOAL_COUNT] = MAZE_GOALS;
    printf("PLAN BENCH: %u times each (motors are not used)\r\n", (unsigned)PLAN_BENCH_REPEAT);
    WallMap_Init(&s_map); // 何も分かっていない地図
    PlanBenchOne("empty map -> center", &s_map, kCenter, MAZE_GOAL_COUNT);
    if (Flash_ReadUserData(&s_map, sizeof(s_map))) {
        PlanBenchOne("flash map -> goals", &s_map, goals, goal_count);
    } else {
        printf("no map in flash\r\n");
    }
    printf("PLAN BENCH: done\r\n");
    Indicator_SetStatus(IND_ALL);
    while (1) {
        if (FailSafe_IsTripped()) FailSafe_Halt();
        Timer_DelayMs(10);
    }
}

// ---- 最短走行の後の帰り道 ----
// 最短走行でゴールの真ん中に着いて 180° 回った後(pos / heading はその区画と今の向き)、探索の帰りと同じく
// スタートへ戻る。地図は最短走行に使った s_map(flash から読んだもの)。走りながら見た壁も書き足す(flash には残さない)。
// 速さは今の s_search_v / s_search_turn_v。スタートに着いて 180° 回ったら(北向き)true。
// full なら、まっすぐ戻らずに、ゴールから全面探索(最短経路になりうる区画を回る → スタート)をする
// (全面探索の行き先は今いる所によらず決まるので、ゴールから始めてもよい)。
static bool ReturnToStart(MazePos pos, Direction heading, const MazePos *goals, uint8_t goal_count, bool full) {
    MazePos start = { MAZE_START_X, MAZE_START_Y };
    SearchPlanner_Init(&s_planner, &s_map, SEARCH_ALGO_DIJKSTRA, start, DIR_NORTH, goals, goal_count);
    s_planner.pos = pos;
    s_planner.heading = heading;
    s_planner.phase = SEARCH_PHASE_TO_START;
    if (full) StartFullSearch();
    s_event_count = 0;
    s_search_slalom = true;

    DrivePos dp;
    StartRunBegin(&dp); // ゴールの真ん中から(後ろの壁から真ん中へ進む動きはしない)
    WallObservation obs = WallsFromMap(pos, heading);
    WallSensorValues sv = { 0, 0, 0, 0 };
    return SearchLoop(&dp, obs, sv);
}

// 最短走行を1回走り(type 1: SMALL、2: LARGE。今の s_fast_v / s_fast_accel / s_fast_small_v で)、ゴールから
// スタートへ自分で戻る(長い走行・最短走行の連続のモード用)。経路は毎回作り直す(小回りの速さで変わるため)。
// それぞれ別のログ(fast / back)。うまくいかなければ *why に理由を書いて false。
// full_back なら、帰り道の代わりにゴールから全面探索をして(速さは今の s_search_v / s_search_turn_v のまま)、
// スタートに着いたら地図を flash に残す(ログは search)。
static bool FastRunAndReturn(uint8_t type, const MazePos *goals, uint8_t goal_count, bool full_back,
                             const char **why) {
    if (!PrepareFastRoute(goals, goal_count)) {
        *why = "no route";
        return false;
    }
    const RunList *list = (type == 1u) ? &s_run_small : &s_run_large;
    if ((type == 1u && !s_run_small_ok) || (type == 2u && !s_run_large_ok)) {
        *why = "no run list";
        return false;
    }
    s_run_kind = 1.0f;
    s_run_type = (float)type;
    s_route_count = list->count;
    s_route_est = s_route_est_by_type[type];
    printf("fast: v=%.0f accel %.0f decel %.0f small turn %.0f mm/s, %s\r\n", s_fast_v, s_fast_accel, FastDecel(),
           s_fast_small_v, (type == 1u) ? "SMALL" : "LARGE");
    PrepareStart("fast");
    bool done = RunFastSlalom(list, FastTurnSpeeds(list));
    LogMap();
    EndRunLog();
    if (!done) {
        *why = "fast run stopped";
        return false;
    }

    MazePos pos = s_fast_end_pos;          // ゴールの区画と、着いたときの向き(180° 回ったので今は逆向き。
    Direction heading = s_fast_end_heading; // RunFastSlalom が書く。一番遠い区画・斜めで止まった後の向き)
    if (!full_back) {
        s_search_v = LONG_LOG_RETURN_V_MM_S;
        s_search_turn_v = LONG_LOG_RETURN_V_MM_S;
    }
    ComputeSlalomOffsets();
    s_run_kind = full_back ? 0.0f : 2.0f; // 探索 / 帰り道
    s_run_type = 1.0f;
    Timer_DelayMs(LONG_LOG_PAUSE_MS);
    PrepareStart(full_back ? "search" : "back");
    bool back = ReturnToStart(pos, Dir_Opposite(heading), goals, goal_count, full_back);
    if (back && full_back) {
        bool saved = Flash_WriteUserData(&s_map, sizeof(s_map));
        Ev(LOG_EV_MAP_SAVED, saved ? 1.0f : 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        DelayWatching(SEARCH_LOG_DECIMATION * 2u); // イベントが記録の行に入るのを待つ
        printf("map %s\r\n", saved ? "saved to flash" : "save FAILED");
    }
    LogMap();
    EndRunLog();
    if (!back) {
        *why = "return stopped";
        return false;
    }
    return true;
}

// ---- 長い走行(ログを取るための試験のモード)----
// 探索を、直進の速さ × スラロームの速さの組み合わせ(LONG_LOG_SEARCH_V_MM_S × SPEED_SELECT_SEARCH_TURN_V_MM_S)で
// LONG_LOG_REPEAT 回ずつ走り、次に最短走行を、小回り(SMALL)を小回りの速さ(LONG_LOG_FAST_SMALL_V_MM_S)ごとに、
// 大回り(LARGE)を1通り、LONG_LOG_REPEAT 回ずつ走る(直進は FAST_V_MM_S)。最短走行の後はゴールからスタートへ自分で戻る。
// 置き直さずに続ける(探索はスタートに戻って北を向いて終わる)。1回ごとに別のログになる(search / fast / back)。
// 走る順は「段」と「その中の番号」で数える(電池を替えた後に続きから始めるため。選ぶ画面の LED は 15 個まで):
//   段 1〜4: 探索(直進の速さが 1〜4 番目)。中の番号はスラロームの速さ × くり返し
//   段 5: 最短走行の小回り(小回りの速さ × くり返し)、段 6: 最短走行の大回り(くり返し)
// 走る前に、止まった状態の電池の電圧が LONG_LOG_MIN_VBAT_V より低ければ、次に走る段と番号を LED で出して止まる。

typedef enum { LONG_SEARCH = 0, LONG_FAST_SMALL, LONG_FAST_LARGE } LongKind;

typedef struct {
    LongKind kind;
    float v;      // 探索: 直進の速さ、最短走行: 直進の最高速度
    float v_turn; // 探索: スラロームの速さ、最短走行: 小回りの速さ
    uint8_t part; // 段(1〜)
    uint8_t step; // 段の中の番号(1〜)
} LongRun;

#define COUNT_OF(a) ((uint8_t)(sizeof(a) / sizeof((a)[0])))
#define LONG_PART_COUNT (COUNT_OF(kLongSearchSpeeds) + 2u)
#define LONG_RUN_MAX (COUNT_OF(kLongSearchSpeeds) * COUNT_OF(kSearchTurnSpeeds) * LONG_LOG_REPEAT + \
                      COUNT_OF(kLongFastSmallSpeeds) * LONG_LOG_REPEAT + LONG_LOG_REPEAT)
_Static_assert(COUNT_OF(kSearchTurnSpeeds) * LONG_LOG_REPEAT <= 15u, "too many steps in a part for the LED display");
_Static_assert(COUNT_OF(kLongFastSmallSpeeds) * LONG_LOG_REPEAT <= 15u, "too many steps in a part for the LED display");

static LongRun s_long_runs[LONG_RUN_MAX];

static uint16_t BuildLongRuns(void) {
    uint16_t n = 0;
    for (uint8_t i = 0; i < COUNT_OF(kLongSearchSpeeds); i++) {
        uint8_t step = 1;
        for (uint8_t j = 0; j < COUNT_OF(kSearchTurnSpeeds); j++) {
            for (uint8_t k = 0; k < LONG_LOG_REPEAT; k++) {
                s_long_runs[n++] = (LongRun){ LONG_SEARCH, kLongSearchSpeeds[i], kSearchTurnSpeeds[j], (uint8_t)(i + 1u), step++ };
            }
        }
    }
    uint8_t part = (uint8_t)(COUNT_OF(kLongSearchSpeeds) + 1u);
    uint8_t step = 1;
    for (uint8_t j = 0; j < COUNT_OF(kLongFastSmallSpeeds); j++) {
        for (uint8_t k = 0; k < LONG_LOG_REPEAT; k++) {
            s_long_runs[n++] = (LongRun){ LONG_FAST_SMALL, FAST_V_MM_S, kLongFastSmallSpeeds[j], part, step++ };
        }
    }
    part++;
    step = 1;
    for (uint8_t k = 0; k < LONG_LOG_REPEAT; k++) {
        s_long_runs[n++] = (LongRun){ LONG_FAST_LARGE, FAST_V_MM_S, FAST_SMALL_V_MM_S, part, step++ };
    }
    return n;
}

// 段と番号を、シフトレジスタの LED の棒グラフで交互に出し続ける(戻らない)。何かで止まったときに使う。
// 段を出している間は直結の LED も全部点け、番号と見分けられるようにする。
static void LongLogHalt(const char *why, uint8_t part, uint8_t step) {
    App_ControlLoop_SetEnabled(false);
    printf("LONG LOG stopped (%s). next: part %u step %u\r\n", why, part, step);
    while (1) {
        Indicator_SetStatus(IND_ALL);
        Indicator_ShowCount(part);
        for (int i = 0; i < 100; i++) {
            if (FailSafe_IsTripped()) FailSafe_Halt();
            Timer_DelayMs(10);
        }
        Indicator_SetStatus(IND_NONE);
        Indicator_ClearNumber();
        Timer_DelayMs(300);
        Indicator_ShowCount(step);
        for (int i = 0; i < 60; i++) {
            if (FailSafe_IsTripped()) FailSafe_Halt();
            Timer_DelayMs(10);
        }
        Indicator_ClearNumber();
        Timer_DelayMs(600);
    }
}

void LongLogRun_Run(void) {
    const MazePos *goals;
    uint8_t goal_count = GetGoals(&goals);
    uint16_t count = BuildLongRuns();

    // どこから始めるか(段と番号)を選ぶ
    static float part_values[LONG_PART_COUNT];
    for (uint8_t i = 0; i < LONG_PART_COUNT; i++) part_values[i] = (float)(i + 1u);
    uint8_t part = (uint8_t)ModeUI_SelectValue("PART", "", part_values, LONG_PART_COUNT, 1.0f);
    uint8_t steps_in_part = 0;
    for (uint16_t i = 0; i < count; i++) {
        if (s_long_runs[i].part == part) steps_in_part++;
    }
    static float step_values[15];
    for (uint8_t i = 0; i < steps_in_part && i < 15u; i++) step_values[i] = (float)(i + 1u);
    uint8_t step = (uint8_t)ModeUI_SelectValue("STEP", "", step_values, steps_in_part, 1.0f);
    uint16_t first = 0;
    while (first < count && !(s_long_runs[first].part == part && s_long_runs[first].step == step)) first++;
    printf("LONG LOG: %u runs, start at #%u (part %u step %u). put in the start cell (facing north), hand: START\r\n",
           count, first + 1u, part, step);
    PrintSettings(goals, goal_count);
    if (FailSafe_IsTripped()) FailSafe_Halt();

    Indicator_ClearNumber();
    while (ModeUI_WaitHandStartOrClick()) {
        // 最初の1回だけ手かざしで始める(あとは置き直さずに続ける)。クリックは無視する
    }

    for (uint16_t i = first; i < count; i++) {
        const LongRun *r = &s_long_runs[i];
        // 止まった状態の電池の電圧(フィルタ済み)を見てから走る
        Timer_DelayMs(LONG_LOG_PAUSE_MS);
        float vbat = FailSafe_GetFilteredVoltage();
        printf("---- LONG LOG #%u/%u (part %u step %u): vbat %.2f V\r\n", i + 1u, count, r->part, r->step, vbat);
        if (vbat < LONG_LOG_MIN_VBAT_V) LongLogHalt("low battery", r->part, r->step);

        s_long_index = (uint16_t)(i + 1u);
        s_long_part = r->part;
        s_long_step = r->step;
        s_long_v = r->v;
        s_long_v_turn = r->v_turn;

        if (r->kind == LONG_SEARCH) {
            s_search_v = r->v;
            s_search_turn_v = r->v_turn;
            ComputeSlalomOffsets();
            s_search_slalom = true;
            s_run_kind = 0.0f;
            s_run_type = 1.0f;
            printf("search: v=%.0f slalom %.0f mm/s\r\n", s_search_v, s_search_turn_v);
            PrepareStart("search");
            bool done = RunSearch(SEARCH_ALGO_DIJKSTRA, goals, goal_count);
            FinishSearchRun(done, goals, goal_count);
            if (!done) LongLogHalt("search stopped", r->part, r->step);
            continue;
        }

        // 最短走行: 走ってから、ゴールからスタートへ戻る
        s_fast_v = r->v;
        s_fast_accel = FAST_ACCEL_MM_S2;
        s_fast_small_v = r->v_turn;
        const char *why = NULL;
        if (!FastRunAndReturn((r->kind == LONG_FAST_SMALL) ? 1u : 2u, goals, goal_count, false, &why)) {
            LongLogHalt(why, r->part, r->step);
        }
    }
    s_long_index = 0;
    printf("LONG LOG: all runs done\r\n");
    LongLogHalt("all done", (uint8_t)(LONG_PART_COUNT + 1u), 1u);
}

// ---- 最短走行の連続(速さ・加速度・小回りの速さを変えて続けて走る)----
// 探索で flash に残した地図で、直進の速さ・加速度・小回りの速さの範囲(FROM / TO)と走り方(SMALL / LARGE / 両方)を選び、
// 1回の手かざしで全部の組み合わせを走る。1本ごとにゴールからスタートへ自分で戻る(FastRunAndReturn)。
// 並びは 小回りの速さ → 加速度 → 直進の速さ → 走り方 の順に入れ子(内側ほど先に変わる)で、FAST_SWEEP_REPEAT 回ずつ。
// 打ち切り・電池の低下・全部終わったら、何本目かを LED の棒グラフで点滅させて止まる。

static uint8_t IndexOfValue(const float *values, uint8_t count, float v) {
    for (uint8_t i = 0; i < count; i++) {
        if (values[i] == v) return i;
    }
    return 0;
}

static void FastSweepHalt(const char *why, uint16_t no) {
    App_ControlLoop_SetEnabled(false);
    printf("FAST SWEEP stopped (%s) at #%u\r\n", why, no);
    uint16_t bar = (no > 15u) ? 15u : no;
    while (1) {
        Indicator_ShowCount(bar);
        for (int i = 0; i < 50; i++) {
            if (FailSafe_IsTripped()) FailSafe_Halt();
            Timer_DelayMs(10);
        }
        Indicator_ClearNumber();
        Timer_DelayMs(300);
    }
}

void FastSweep_Run(void) {
    const MazePos *goals;
    uint8_t goal_count = GetGoals(&goals);
    const uint8_t nv = COUNT_OF(kFastSpeeds);
    const uint8_t ns = COUNT_OF(kFastSmallSpeeds);
    // 加速度・減速度は選ばない(直進の最高速度から決まる。SetFastAccelForSpeed)
    uint8_t v0 = IndexOfValue(kFastSpeeds, nv, ModeUI_SelectValue("SPEED FROM", "mm/s", kFastSpeeds, nv, kFastSpeeds[0]));
    uint8_t v1 = IndexOfValue(kFastSpeeds, nv, ModeUI_SelectValue("SPEED TO", "mm/s", kFastSpeeds, nv, kFastSpeeds[0]));
    uint8_t s0 = IndexOfValue(kFastSmallSpeeds, ns,
                              ModeUI_SelectValue("SMALL FROM", "mm/s", kFastSmallSpeeds, ns, kFastSmallSpeeds[0]));
    uint8_t s1 = IndexOfValue(kFastSmallSpeeds, ns,
                              ModeUI_SelectValue("SMALL TO", "mm/s", kFastSmallSpeeds, ns, kFastSmallSpeeds[0]));
    static const float kTypeValues[] = { 1.0f, 2.0f, 3.0f }; // 1 SMALL、2 LARGE、3 両方
    uint8_t types = (uint8_t)ModeUI_SelectValue("TYPE(1 SMALL 2 LARGE 3 BOTH)", "", kTypeValues, 3u, 1.0f);
    if (v1 < v0) v1 = v0;
    if (s1 < s0) s1 = s0;
    uint8_t t0 = (types == 2u) ? 2u : 1u;
    uint8_t t1 = (types == 1u) ? 1u : 2u;
    uint16_t total = (uint16_t)((v1 - v0 + 1u) * (s1 - s0 + 1u) * (t1 - t0 + 1u) * FAST_SWEEP_REPEAT);
    printf("FAST SWEEP: speed %.0f..%.0f (accel/decel from speed), small %.0f..%.0f, type %u..%u, x%u = %u runs\r\n",
           kFastSpeeds[v0], kFastSpeeds[v1], kFastSmallSpeeds[s0], kFastSmallSpeeds[s1], t0, t1, FAST_SWEEP_REPEAT,
           total);
    PrintSettings(goals, goal_count);
    if (FailSafe_IsTripped()) FailSafe_Halt();
    // 地図があるかを先に確かめる(なければ走らずに止まる)
    if (!PrepareFastRoute(goals, goal_count)) FastSweepHalt("no map / no route", 0);

    printf("put in the start cell (facing north). hand: START\r\n");
    Indicator_ClearNumber();
    while (ModeUI_WaitHandStartOrClick()) {
        // 最初の1回だけ手かざしで始める(あとは置き直さずに続ける)。クリックは無視する
    }

    uint16_t no = 0;
    for (uint8_t si = s0; si <= s1; si++) {
        for (uint8_t vi = v0; vi <= v1; vi++) {
            for (uint8_t t = t0; t <= t1; t++) {
                for (uint8_t rep = 0; rep < FAST_SWEEP_REPEAT; rep++) {
                    no++;
                    Timer_DelayMs(LONG_LOG_PAUSE_MS);
                    float vbat = FailSafe_GetFilteredVoltage();
                    printf("---- FAST SWEEP #%u/%u: vbat %.2f V\r\n", no, total, vbat);
                    if (vbat < LONG_LOG_MIN_VBAT_V) FastSweepHalt("low battery", no);
                    s_fast_v = kFastSpeeds[vi];
                    SetFastAccelForSpeed();
                    s_fast_small_v = kFastSmallSpeeds[si];
                    const char *why = NULL;
                    if (!FastRunAndReturn(t, goals, goal_count, false, &why)) FastSweepHalt(why, no);
                }
            }
        }
    }
    printf("FAST SWEEP: all done\r\n");
    FastSweepHalt("all done", no);
}

// ---- 速度帯の最短走行(RUN の FAST_BANDS)----
// params.h の FAST_BANDS(直進の速さ・加速度・減速度・小回りの速さ・走り方の組)から、始めと終わりの速度帯を選び、
// 1回の手かざしで、遅い速度帯から順に「最短走行 → ゴールからスタートへ自分で戻る」を FAST_BAND_REPEAT 回ずつ走る。
// ログ取り(範囲を選ぶ)にも、本番(始めと終わりに同じ速度帯を選ぶ)にも使う。止まり方・LED は FAST_SWEEP と同じ。

typedef struct {
    float v;       // 直進の最高速度
    float accel;   // 直進の加速度
    float decel;   // 直進の減速度
    float small_v; // 小回りの速さ
    uint8_t type;  // 1 SMALL、2 LARGE
} FastBand;

static const FastBand kFastBands[] = FAST_BANDS;
_Static_assert(COUNT_OF(kFastBands) <= 15u, "too many fast bands for the LED display");

void FastBands_Run(void) {
    const MazePos *goals;
    uint8_t goal_count = GetGoals(&goals);
    const uint8_t nb = COUNT_OF(kFastBands);
    static float band_values[COUNT_OF(kFastBands)];
    for (uint8_t i = 0; i < nb; i++) band_values[i] = (float)(i + 1u);
    for (uint8_t i = 0; i < nb; i++) {
        const FastBand *b = &kFastBands[i];
        printf("band %u: v %.0f accel %.0f decel %.0f small %.0f %s\r\n", i + 1u, b->v, b->accel, b->decel,
               b->small_v, (b->type == 1u) ? "SMALL" : "LARGE");
    }
    uint8_t b0 = (uint8_t)ModeUI_SelectValue("BAND FROM", "", band_values, nb, 1.0f);
    uint8_t b1 = (uint8_t)ModeUI_SelectValue("BAND TO", "", band_values, nb, 1.0f);
    if (b1 < b0) b1 = b0;
    s_band_total = (uint16_t)((b1 - b0 + 1u) * FAST_BAND_REPEAT);
    printf("FAST BANDS: band %u..%u, x%u = %u runs\r\n", b0, b1, FAST_BAND_REPEAT, s_band_total);
    PrintSettings(goals, goal_count);
    if (FailSafe_IsTripped()) FailSafe_Halt();
    if (!PrepareFastRoute(goals, goal_count)) FastSweepHalt("no map / no route", 0);

    printf("put in the start cell (facing north). hand: START\r\n");
    Indicator_ClearNumber();
    while (ModeUI_WaitHandStartOrClick()) {
        // 最初の1回だけ手かざしで始める(あとは置き直さずに続ける)。クリックは無視する
    }

    s_band_no = 0;
    for (uint8_t b = b0; b <= b1; b++) {
        const FastBand *band = &kFastBands[b - 1u];
        for (uint8_t rep = 0; rep < FAST_BAND_REPEAT; rep++) {
            s_band_no++;
            Timer_DelayMs(LONG_LOG_PAUSE_MS);
            float vbat = FailSafe_GetFilteredVoltage();
            printf("---- FAST BANDS #%u/%u: band %u, vbat %.2f V\r\n", s_band_no, s_band_total, b, vbat);
            if (vbat < LONG_LOG_MIN_VBAT_V) FastSweepHalt("low battery", s_band_no);
            s_band = b;
            s_fast_v = band->v;
            s_fast_accel = band->accel;
            s_fast_decel = band->decel;
            s_fast_small_v = band->small_v;
            const char *why = NULL;
            if (!FastRunAndReturn(band->type, goals, goal_count, false, &why)) FastSweepHalt(why, s_band_no);
        }
    }
    printf("FAST BANDS: all done\r\n");
    FastSweepHalt("all done", s_band_no);
}

// ---- 今回の試験(RUN の 5 FAST_TEST)----
// 値を選ばずに、params.h の FAST_TEST_* で走るだけの枠。今試したいことに合わせて中身を書き換えて使う
// (2026-11-30 にユーザーの依頼で、最短走行の制御全部乗せ(FAST_ALL)から作り替えた。全部乗せは RUN の FAST で
// WALL / EDGE / SLALOM FRONT / TURN BACK ALIGN を全部 ON にすれば同じ)。
// いまの中身: 横のずれの FB を曲線の最中も効かせる(LAT IN TURN)の OFF と ON を比べる。
// 2026-12-11 にユーザーの依頼で、1本ごとに「スタートに置く → ボタン → 手かざし → ゴールの真ん中で止まる」
// 方式にした(180° も帰り道も走らない。手でスタートへ戻す)。走り終わりに全部の LED を点けて次の合図を待つ。
// ボタンを先に入れるのは、運んでいる間に手が前のセンサーを通っても走り出さないようにするため。
// 選んだ設定は走りごとに s_search_corr へ入れるので、ログのイベント(LOG_EV_FAST_LARGE の c)で ON / OFF が分かる。
// ゴールは params.h の SEARCH_USE_TEST_GOAL / SEARCH_TEST_GOALS で選ぶ(12-11 は (1,0))。止まり方・LED は FAST_SWEEP と同じ。
_Static_assert(FAST_TEST_TYPE == 1 || FAST_TEST_TYPE == 2, "FAST_TEST_TYPE must be 1 (SMALL) or 2 (LARGE)");

void FastTest_Run(void) {
    const MazePos *goals;
    uint8_t goal_count = GetGoals(&goals);
    const uint8_t runs = FAST_TEST_LAT_IN_TURN_BOTH ? 2u : 1u;
    const uint16_t total = (uint16_t)(runs * FAST_TEST_REPEAT);
    s_fast_stop_at_goal = true; // ゴールの真ん中で止める(180° も帰り道も走らない。手でスタートへ戻す)
    s_fast_suction = (FAST_TEST_SUCTION != 0); // 吸引ありで走るか(2026-12-12)
    // 直進の最高速度と小回りの速さを選ぶ(2026-12-14。ユーザーの依頼。前は FAST_TEST_* の固定)。
    // 表は RUN の FAST と同じ(吸引ありなら吸引ありの表)。加速度・減速度は選んだ直進の速さの表の値(SetFastAccelForSpeed)
    {
        const float *speeds = s_fast_suction ? kFastSuctionSpeeds : kFastSpeeds;
        uint8_t nv = s_fast_suction ? (uint8_t)(sizeof(kFastSuctionSpeeds) / sizeof(kFastSuctionSpeeds[0]))
                                    : (uint8_t)(sizeof(kFastSpeeds) / sizeof(kFastSpeeds[0]));
        const float *smalls = s_fast_suction ? kFastSuctionSmallSpeeds : kFastSmallSpeeds;
        uint8_t ns = s_fast_suction ? (uint8_t)(sizeof(kFastSuctionSmallSpeeds) / sizeof(kFastSuctionSmallSpeeds[0]))
                                    : (uint8_t)(sizeof(kFastSmallSpeeds) / sizeof(kFastSmallSpeeds[0]));
        s_fast_v = ModeUI_SelectValue("SPEED", "mm/s", speeds, nv, FAST_TEST_V_MM_S);
        SetFastAccelForSpeed();
        s_fast_small_v = ModeUI_SelectValue("SMALL TURN", "mm/s", smalls, ns, FAST_TEST_SMALL_V_MM_S);
    }
    printf("FAST TEST: v=%.0f accel %.0f decel %.0f small %.0f %s, wall corr 0x%02X, lat in turn %s, x%u = %u runs\r\n",
           s_fast_v, s_fast_accel, FastDecel(), s_fast_small_v, (FAST_TEST_TYPE == 2) ? "LARGE" : "SMALL",
           (unsigned)FAST_TEST_WALL_CORR,
           FAST_TEST_LAT_IN_TURN_BOTH ? "OFF then ON" : (FAST_TEST_LAT_IN_TURN ? "ON" : "OFF"),
           (unsigned)FAST_TEST_REPEAT, (unsigned)total);
    printf("FAST TEST: suction %s\r\n", s_fast_suction ? "ON (fan 2.4 V)" : "OFF");
    PrintSettings(goals, goal_count);
    if (FailSafe_IsTripped()) FailSafe_Halt();
    // 地図があるかを先に確かめる(なければ走らずに止まる)
    if (!PrepareFastRoute(goals, goal_count)) FastSweepHalt("no map / no route", 0);

    const RunList *list = (FAST_TEST_TYPE == 2) ? &s_run_large : &s_run_small;
    if ((FAST_TEST_TYPE == 2) ? !s_run_large_ok : !s_run_small_ok) FastSweepHalt("no run list", 0);

    uint16_t no = 0;
    for (uint8_t rep = 0; rep < FAST_TEST_REPEAT; rep++) {
        for (uint8_t i = 0; i < runs; i++) {
            bool in_turn = FAST_TEST_LAT_IN_TURN_BOTH ? (i == 1u) : (FAST_TEST_LAT_IN_TURN != 0);
            no++;
            float vbat = FailSafe_GetFilteredVoltage();
            printf("---- FAST TEST #%u/%u: lat in turn %s, vbat %.2f V\r\n", no, total, in_turn ? "ON" : "OFF", vbat);
            if (vbat < LONG_LOG_MIN_VBAT_V) FastSweepHalt("low battery", no);
            // 1本ごとに手で置き直して始める(ゴールで止まるので、自分ではスタートへ戻らない)。
            // まずボタンで「置き直しが済んだ」合図をしてから、手かざしで走り出す(2026-12-11 にユーザーの依頼)。
            // 機体を運んでいる間に手が前のセンサーを通っても走り出さないようにするため
            printf("put in the start cell (facing north). click when placed\r\n");
            Indicator_ClearNumber();
            ModeUI_WaitClick();
            // 置いた所を真上から撮る(2026-12-14): 手かざしを待つ間、直結の LED_1〜6 を全部点けておく(camera-pose。
            // 手を見つけると ModeUI_WaitHandStartOrClick が LED を手の合図に変える)
            Indicator_SetStatus(IND_ALL);
            printf("take a photo of the START from above (LEDs on), then hand: START\r\n");
            while (ModeUI_WaitHandStartOrClick()) {
                // ここからはクリックは無視する(手かざしだけで走り出す)
            }
            Indicator_SetStatus(IND_NONE);
            // この走りの条件。走りごとに入れ直す(StartRunBegin がこれを読む)
            s_search_corr = (uint8_t)(FAST_TEST_WALL_CORR | (in_turn ? CORR_LAT_TURN : 0u));
            s_fast_all = (FAST_TEST_WALL_CORR != 0);
            s_run_kind = 1.0f; // 最短走行
            s_run_type = (float)FAST_TEST_TYPE;
            s_route_count = list->count;
            s_route_est = s_route_est_by_type[FAST_TEST_TYPE];
            PrepareStart("fast");
            bool done = RunFastSlalom(list, FastTurnSpeeds(list)); // ゴールの真ん中で止まる(180° はしない)
            LogMap();
            EndRunLog();
            if (!done) FastSweepHalt("fast run stopped", no);
            // ゴールで止まった所を真上から撮る(2026-12-14): 直結の LED_1〜6 を全部点けてボタンを待つ(ファンは止まっている)
            printf("#%u: take a photo of the STOP at the goal from above (LEDs on), then click\r\n", no);
            Indicator_ClearNumber();
            Indicator_SetStatus(IND_ALL);
            ModeUI_WaitClick();
            Indicator_SetStatus(LedIdlePattern());
        }
    }
    printf("FAST TEST: all done\r\n");
    FastSweepHalt("all done", no);
}

// ---- 自立賞(RUN の AUTO)----
// 1回の手かざしで、機体に触らずに「探索 → 最短走行とスタートへの帰り道 を AUTONOMOUS_FAST_COUNT 回」走る。
// AUTONOMOUS_FINAL_FULL_SEARCH なら、最後の最短走行の後は帰り道の代わりにゴールから全面探索をして
// スタートへ戻り、地図を flash に残す。
// 設定はすべて params.h の AUTONOMOUS_*(選ぶものはない。本番で操作を間違えないように)。
// 探索は往復か全面(どちらもスタートに戻って北を向いて終わるので、そのまま最短走行を始められる)。
// 電池の電圧では止めない(止まった時点で終わりなので、走り続ける。フェイルセーフの低電圧も AUTO の間は使わない)。
// 走れなかったときは、そこで止まり、シフトレジスタの LED に何本目かを出す(FAST_SWEEP と同じ。探索で止まったら 0 本目)。
_Static_assert(AUTONOMOUS_SEARCH_SCOPE == 1 || AUTONOMOUS_SEARCH_SCOPE == 3,
               "AUTONOMOUS_SEARCH_SCOPE must be 1 (round) or 3 (full): the search must end at the start");

void AutonomousRun_Run(void) {
    // 低電圧のフェイルセーフも使わない(電圧の降下で途中で止めない。速度偏差・角速度のフェイルセーフはそのまま。
    // 電源を切るまで戻らないので、戻さない)。AUTO を選ぶ前に発動していたら、下の FailSafe_IsTripped で止まる
    FailSafe_SetLowVoltageEnabled(false);
    const MazePos *goals;
    uint8_t goal_count = GetGoals(&goals);

    s_search_map = SEARCH_MAP_NEW;
    s_search_scope = (AUTONOMOUS_SEARCH_SCOPE == 3) ? SEARCH_SCOPE_FULL : SEARCH_SCOPE_ROUND;
    SearchAlgo algo = (AUTONOMOUS_SEARCH_ALGO == 2) ? SEARCH_ALGO_ADACHI : SEARCH_ALGO_DIJKSTRA;
    s_search_v = AUTONOMOUS_SEARCH_V_MM_S;
    s_search_turn_v = AUTONOMOUS_SEARCH_TURN_V_MM_S;
    s_search_accel = AUTONOMOUS_SEARCH_ACCEL_MM_S2;
    s_search_slalom = true;
    printf("AUTO: search %s (%s) v=%.0f slalom %.0f accel %.0f, then fast v=%.0f accel %.0f decel %.0f small %.0f %s x%u%s\r\n",
           (AUTONOMOUS_SEARCH_SCOPE == 3) ? "FULL" : "ROUND", (algo == SEARCH_ALGO_ADACHI) ? "adachi" : "dijkstra",
           s_search_v, s_search_turn_v, s_search_accel, AUTONOMOUS_FAST_V_MM_S, AUTONOMOUS_FAST_ACCEL_MM_S2,
           AUTONOMOUS_FAST_DECEL_MM_S2, AUTONOMOUS_FAST_SMALL_V_MM_S, (AUTONOMOUS_FAST_TYPE == 2) ? "LARGE" : "SMALL",
           (unsigned)AUTONOMOUS_FAST_COUNT, AUTONOMOUS_FINAL_FULL_SEARCH ? ", then full search" : "");
    PrintSettings(goals, goal_count);
    ComputeSlalomOffsets();
    if (FailSafe_IsTripped()) FailSafe_Halt(); // 起動時の低電圧など

    printf("put in the start cell (facing north). hand: START\r\n");
    Indicator_ClearNumber();
    while (ModeUI_WaitHandStartOrClick()) {
        // 手かざしで始める(クリックは無視する)。この後は最後まで触らない
    }

    // 探索(スタートに戻って北を向いて終わる。ゴールまで行けたら地図を flash に残す)
    s_run_kind = 0.0f;
    s_run_type = 1.0f;
    PrepareStart("search");
    bool done = RunSearch(algo, goals, goal_count);
    FinishSearchRun(done, goals, goal_count);
    if (!done) FastSweepHalt("search stopped", 0);

    // 最短走行とスタートへの帰り道(flash の地図を使う)
    for (uint16_t n = 1; n <= AUTONOMOUS_FAST_COUNT; n++) {
        Timer_DelayMs(LONG_LOG_PAUSE_MS);
        float vbat = FailSafe_GetFilteredVoltage();
        printf("---- AUTO fast #%u/%u: vbat %.2f V\r\n", n, (unsigned)AUTONOMOUS_FAST_COUNT, vbat); // 記録だけ
        s_band = 0;
        s_fast_v = AUTONOMOUS_FAST_V_MM_S;
        s_fast_accel = AUTONOMOUS_FAST_ACCEL_MM_S2;
        s_fast_decel = AUTONOMOUS_FAST_DECEL_MM_S2;
        s_fast_small_v = AUTONOMOUS_FAST_SMALL_V_MM_S;
        // 最後の1本の後は全面探索(探索と同じ速さ。FastRunAndReturn の帰り道で変えた速さを戻す)
        bool full_back = AUTONOMOUS_FINAL_FULL_SEARCH && n == AUTONOMOUS_FAST_COUNT;
        if (full_back) {
            s_search_v = AUTONOMOUS_SEARCH_V_MM_S;
            s_search_turn_v = AUTONOMOUS_SEARCH_TURN_V_MM_S;
            s_search_accel = AUTONOMOUS_SEARCH_ACCEL_MM_S2;
        }
        const char *why = NULL;
        if (!FastRunAndReturn(AUTONOMOUS_FAST_TYPE, goals, goal_count, full_back, &why)) FastSweepHalt(why, n);
    }
    printf("AUTO: all done\r\n");
    FastSweepHalt("all done", AUTONOMOUS_FAST_COUNT);
}

// ---- 探索の既知の区間をまとめて走る(直線の加速・大回り)----
// 探索で「まっすぐ進む」と決まったとき(区画 C0 の入口の境界の手前にいて、C0 を抜けて C1 へ)、その先をプランナーの経路
// (Dijkstra の next_dir)でたどる。壁が全部分かっている区画が続く間は、そこで壁を読む必要がないので、まとめて
// 最短走行と同じ指令の列(RunPath_FromRoute)にして走る(直線は s_search_v まで加速、「0 R 0」は大回りに置き換える)。
// 区間の終わりは、まだ分かっていない区画・目的地(ゴールかスタート)の区画 E の入口の境界。壁を読む所(境界の
// SEARCH_WALL_READ_BEFORE_MM 手前)までにスラロームの速さにして、そこで壁を読んで探索に戻る。
// 指令の列は「1つ手前の区画 P の真ん中から」作る(最短走行の部品は区画の真ん中が基準のため。P → C0 の半区画は走り済み)。
// 大回りが区間の最後の区画の真ん中で終わると境界に戻れないので、最後の2区画はまっすぐ進む形になるよう手前で切る。
// 使わなかったら *used = false(呼び出し側がふつうに1区画進む)。走って失敗したら false。

static RunList s_known_list;

static bool TryKnownRun(DrivePos *dp, MazePos c0, Direction h0, WallObservation *obs, WallSensorValues *sv,
                        bool *used) {
    *used = false;
    if (!SEARCH_KNOWN_FAST_ENABLE || dp->at_center || s_spin_cells) return true; // SEARCH_SPIN は区画を飛ばさない

    // 先読みと指令の列は logic 層(maze_sim と同じ計算)。moves[k] は C1 から数えて k 回目に進む向き(moves[0] = C1 に入る向き)
    static Direction moves[MAZE_CELL_COUNT];
    uint16_t m = SearchPlanner_KnownRun(&s_planner, SEARCH_KNOWN_MIN_MOVES, moves);
    if (m == 0u) return true; // 短すぎる・Dijkstra でない(ふつうに1区画ずつ進む)
    bool use_large = SEARCH_KNOWN_LARGE && s_search_v >= FAST_LARGE90_V_MM_S && s_search_v >= FAST_LARGE180_V_MM_S;
    if (!RunPath_FromKnownRun(moves, m, &s_known_prof, use_large, &s_known_list)) return true;

    // 区間の終わりの区画 E と、そこに入る向き
    MazePos e = c0;
    MazePos_Step(e, h0, &e); // C1
    for (uint16_t k = 1; k <= m; k++) MazePos_Step(e, moves[k], &e);

    *used = true;
    Ev(LOG_EV_KNOWN_RUN, (float)(m + 1u), (float)s_known_list.count, use_large ? 1.0f : 0.0f, (float)e.x, (float)e.y);
    float ref = dp->ref_mm - HALF_SECTION_MM; // P(C0 の1つ手前の区画)の真ん中
    // 探索の既知の区間は種類ごとの速さのまま(速さを変えると壁の読み方・ログの条件が探索と変わる)
    if (!RunList_Drive(&s_known_list, &ref, s_search_turn_v, SEARCH_WALL_READ_BEFORE_MM, NULL)) return false;
    dp->ref_mm = ref; // E の入口の境界
    dp->at_center = false;
    s_planner.pos = e;
    s_planner.heading = moves[m];
    *obs = ReadWalls(sv);
    return true;
}
