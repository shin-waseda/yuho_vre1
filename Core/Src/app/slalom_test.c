#include "app/slalom_test.h"

#include <stdio.h>
#include "interface/timer.h"
#include "app/mode_ui.h"
#include "app/control_loop.h"
#include "app/failsafe.h"
#include "app/logger.h"
#include "app/search_run.h"
#include "logic/control/slalom.h"

#define SLALOM_TEST_ACCEL_MM_S2  SEARCH_ACCEL_MM_S2 // 直進の加速度・減速度(探索と同じ)
#define SLALOM_TEST_PRE_MS       200   // 走り出す前に止まったまま記録する時間
#define SLALOM_TEST_POST_MS      500   // 止まった後も記録する時間
#define SLALOM_TEST_TIMEOUT_MS   3000  // 1つの動きがこれを過ぎても終わらなければ打ち切る
#define SLALOM_TEST_LOG_MS       4000  // 記録の長さ(走る時間は約 1.5 秒 + 前後の待ち。真ん中へ進む間は記録しない)
#define SLALOM_TEST_START_DELAY_MS 1000 // 手を離してから走り出すまでの待ち(ジャイロのゼロ点を測る時間を含む)

#define HALF_SECTION_MM (SECTION_MM * 0.5f)
#define SLALOM_FAN_SPINDOWN_MS 1000 // 吸引ありのとき、止まってファンを止めてから制御を切るまで(羽根の反トルクが収まるまで)

// 吸引ありで走るか(SLALOM_SWEEP で選ぶ。2026-12-12)。1 本ごとに、ゼロ点を測った後に電圧一定(SUCTION_FAN_V)で回して
// SUCTION_SPINUP_MS 待ってから走り、止まったら止める。吸引ありのモデル(App_SetSuctionModel)は使わない(同定のため。ユーザーの選択)
static bool s_suction = false;


static void SetupLogger(void) {
    const ControlDebug *d = App_GetControlDebug();

    Logger_Init();
    Logger_SetDirName("slalom");
    Logger_SetFileName("turn");
    Logger_AddField("target", &d->target_mm_s);
    Logger_AddField("omega_ref", &d->target_omega_dps);
    Logger_AddField("gyro_z", &d->gyro_z_dps);
    Logger_AddField("pos_ref", &d->pos_ref);
    Logger_AddField("dist", &d->dist_mm);
    Logger_AddField("vl", &d->vl);
    Logger_AddField("vr", &d->vr);
    Logger_AddField("vl_ref", &d->vl_ref);
    Logger_AddField("vr_ref", &d->vr_ref);
    Logger_AddField("angle_ref", &d->angle_ref_deg);
    Logger_AddField("angle", &d->angle_deg);
    Logger_AddField("ff_l", &d->ff_l);
    Logger_AddField("ff_r", &d->ff_r);
    Logger_AddField("i_s", &d->i_s);
    Logger_AddField("f_ff", &d->f_ff);
    Logger_AddField("fb_d", &d->fb_d);   // ターンの FF が合っていれば 0 付近
    Logger_AddField("pwm_l", &d->pwm_l); // 電圧が上限に届いたかを見る
    Logger_AddField("pwm_r", &d->pwm_r);
    Logger_AddField("vbat", &d->vbat);
    Logger_AddField("ad_l", &d->ad_l); // 曲がった後の横のずれを壁で見る
    Logger_AddField("ad_r", &d->ad_r);
    Logger_AddField("fan_duty", &d->fan_duty); // 吸引ファンのデューティ[%](0 なら吸引なし。2026-12-12)
    Logger_SetDuration(SLALOM_TEST_LOG_MS);
}

static void CheckFailSafe(void) {
    if (FailSafe_IsTripped()) {
        Logger_Stop();
        App_ControlLoop_SetEnabled(false);
        ModeUI_SaveLogToSD(); // 止まったときの様子も残す(どこが限界だったかを後で見るため)
        FailSafe_Halt();
    }
}

static void DelayWatching(uint32_t ms) {
    uint32_t t0 = Timer_GetMs();
    while (Timer_GetMs() - t0 < ms) {
        CheckFailSafe();
        Timer_DelayMs(1);
    }
}

// 目標の距離が target_mm に届くまで待つ(曲がり始める位置を遅らせないよう Timer_DelayMs で待たない)
static bool WaitTargetDistance(float target_mm) {
    uint32_t t0 = Timer_GetMs();
    while (App_GetTargetDistance() < target_mm) {
        CheckFailSafe();
        if (Timer_GetMs() - t0 > SLALOM_TEST_TIMEOUT_MS) return false;
    }
    return true;
}

static bool WaitMotionDone(void) {
    uint32_t t0 = Timer_GetMs();
    while (!App_IsMotionDone()) {
        CheckFailSafe();
        if (Timer_GetMs() - t0 > SLALOM_TEST_TIMEOUT_MS) return false;
    }
    return true;
}

// 目標の距離が target_mm になる所まで、v_max まで加速して直進する(v_end の速さで着く)
static void StraightTo(float target_mm, float v_max, float v_end) {
    float d = target_mm - App_GetTargetDistance();
    if (d < 1.0f) d = 1.0f;
    App_StartStraight(d, v_max, v_end, SLALOM_TEST_ACCEL_MM_S2);
}

// ---- 旋回の種類 ----
// 小回り 90°: 真ん中 → 半区画 + 1区画で入口の境界 → 曲がる → 1区画 + 半区画で止まる(縦3・横2区画)
// 大回り 90°: 真ん中 → 1区画で次の区画の中心 → 曲がる(斜め隣の中心へ) → 1区画で止まる(縦3・横3区画)
// 大回り 180°: 真ん中 → 1区画で次の区画の中心 → U ターン(隣の列の中心へ) → 1区画で止まる(縦3・横2区画)
typedef struct {
    const char *name;     // 表示とファイル名(向きの r / l を後ろに付ける)
    float v_mm_s, omega_dps, alpha_dps2, angle_deg;
    float pre_mm, post_mm;
    float approach_mm;    // 真ん中から旋回の始まり(前のオフセットの前)まで
    float exit_mm;        // 旋回の終わり(後ろのオフセットの後)から止まる所まで
} TestTurn;

#define TEST_TURN_COUNT 3
// 小回り(s90)の速さ。走る前に選ぶ(SPEED_SELECT_SLALOM_TEST_V_MM_S。探索より上まで選べる)。大回りは FAST_LARGE* のまま
static float s_s90_v = SLALOM_V_MM_S;
static const float kSpeeds[] = SPEED_SELECT_SLALOM_TEST_V_MM_S;
static TestTurn s_turns[TEST_TURN_COUNT];

static void ComputeTurns(void) {

    SlalomParams s90 = { SLALOM_V_MM_S, SLALOM_OMEGA_DPS, SLALOM_ALPHA_DPS2, 90.0f };
    Slalom_ScaleToSpeed(&s90, s_s90_v); // 選んだ速さでも同じ形で曲がる(探索と同じ)
    SlalomOffsets so = Slalom_SmallTurnOffsets(&s90); // 前後のオフセットは探索・最短走行と同じモデルで計算する
    s_turns[0] = (TestTurn){ "s90", s90.v_mm_s, s90.omega_dps, s90.alpha_dps2, 90.0f,
                             so.pre_mm, so.post_mm,
                             HALF_SECTION_MM + SECTION_MM, SECTION_MM + HALF_SECTION_MM };

    // 大回りの前後のオフセットは最短走行と同じ計算(スリップのモデル + *_ADJ。2026-11-08)
    SlalomParams l90 = { FAST_LARGE90_V_MM_S, FAST_LARGE90_OMEGA_DPS, FAST_LARGE90_ALPHA_DPS2, 90.0f };
    SlalomOffsets o90 = Slalom_Large90Offsets(&l90);
    s_turns[1] = (TestTurn){ "l90", l90.v_mm_s, l90.omega_dps, l90.alpha_dps2, 90.0f,
                             o90.pre_mm, o90.post_mm,
                             SECTION_MM, SECTION_MM };

    SlalomParams l180 = { FAST_LARGE180_V_MM_S, 0.0f, FAST_LARGE180_ALPHA_DPS2, 180.0f };
    Slalom_SolveOmegaForSide(&l180, SECTION_MM);
    SlalomOffsets o180 = Slalom_Large180Offsets(&l180);
    s_turns[2] = (TestTurn){ "l180", l180.v_mm_s, l180.omega_dps, l180.alpha_dps2, 180.0f,
                             o180.pre_mm, o180.post_mm,
                             SECTION_MM, SECTION_MM };

    for (int i = 0; i < TEST_TURN_COUNT; i++) {
        const TestTurn *t = &s_turns[i];
        printf("%-4s: v=%.0f omega=%.0f alpha=%.0f (lateral %.0f mm/s^2) -> pre %.1f post %.1f mm%s\r\n",
               t->name, t->v_mm_s, t->omega_dps, t->alpha_dps2,
               t->v_mm_s * t->omega_dps * 3.14159265f / 180.0f, t->pre_mm, t->post_mm,
               (t->pre_mm < 0.0f || t->post_mm < 0.0f) ? "  (WARNING: negative offset)" : "");
    }
}

// 1回走る。right: 右(時計回り)に曲がる。打ち切ったら false。
// from_wall: 後ろの壁に尾を付けて置いた所から始める(まず区画の真ん中へ進む)。false なら区画の真ん中から始める。
// 尻当て・壁の制御は使わない(2026-11-04)。
static bool RunOnce(const TestTurn *t, bool right, bool from_wall) {
    App_SetPositionHold(true);
    App_SetTargetVelocity(0.0f);
    App_ControlLoop_SetEnabled(true);
    if (s_suction) {
        // 位置を保ったまま回して待つ(ゼロ点は呼ぶ前にファンを止めて測ってある)
        App_SetFanVoltage(SUCTION_FAN_V);
        DelayWatching(SUCTION_SPINUP_MS);
    }

    if (from_wall && !MazeRun_StartSequence()) return false;
    float base = App_GetTargetDistance(); // 区画の真ん中の目標の距離
    Logger_Start(); // 曲がるところを細かく残すため、記録は真ん中に着いてから
    DelayWatching(SLALOM_TEST_PRE_MS);

    // 旋回の始まりまで加速して、前のオフセットまで旋回の速さで進む
    float ref = base + t->approach_mm + t->pre_mm;
    StraightTo(ref, t->v_mm_s, t->v_mm_s);
    if (!WaitTargetDistance(ref)) return false;

    // 曲がる(並進の速さは保ったまま)。曲がっている間の道のりも目標の距離に足されていく
    App_StartSlalom(right ? -t->angle_deg : t->angle_deg, t->omega_dps, t->alpha_dps2);
    if (!WaitMotionDone()) return false;

    // 後ろのオフセット + 出口の直進で止まる
    ref = App_GetTargetDistance() + t->post_mm + t->exit_mm;
    StraightTo(ref, t->v_mm_s, 0.0f);
    if (!WaitMotionDone()) return false;

    DelayWatching(SLALOM_TEST_POST_MS);
    Logger_Stop();
    if (s_suction) {
        // 止まった所を保ったままファンを止める(次のゼロ点と 180° は吸引なし)
        App_SetFanVoltage(0.0f);
        DelayWatching(SLALOM_FAN_SPINDOWN_MS);
    }
    App_ControlLoop_SetEnabled(false);
    return true;
}

void SlalomTest_Run(void) {
    // 小回り(s90)の速さを選ぶ(角速度・角加速度は形が変わらないように合わせる)
    s_s90_v = ModeUI_SelectValue("SPEED(s90)", "mm/s", kSpeeds, (uint8_t)(sizeof(kSpeeds) / sizeof(kSpeeds[0])),
                                 SLALOM_V_MM_S);
    printf("SLALOM TEST (wall control off)\r\n");
    ComputeTurns();
    printf("K_THETA=%.3f K_OMEGA=%.3f, POSITION_KP=%.2f, VS_KP=%.2f VS_KI=%.1f\r\n",
           DRIVE_VD_K_THETA, DRIVE_VD_K_OMEGA, POSITION_KP, DRIVE_VS_KP, DRIVE_VS_KI);
    printf("MODEL: A+=%.3f A-=%.3f sigma=%.2f mm, B_OMEGA=%.4f, D=%.3f V\r\n",
           MODEL_A_PLUS, MODEL_A_MINUS, MODEL_SIGMA_M * 1000.0f, MODEL_B_OMEGA, MODEL_D);

    if (FailSafe_IsTripped()) FailSafe_Halt(); // 起動時の低電圧など

    SetupLogger();
    // 選べる組み合わせ: 旋回の種類 × 右・左(番号 = 種類 × 2 + 左なら 1)
    static const char *const kFileNames[TEST_TURN_COUNT * 2] = {
        "s90r", "s90l", "l90r", "l90l", "l180r", "l180l",
    };
    uint8_t sel = 0;

    while (1) {
        // 旋回を選ぶ: ボタンのクリックで切り替え、手かざしで走り出す(シフトレジスタの LED に番号を出す)
        printf("put with the tail on the back wall (facing north). turn: %s  (click: change, hand: RUN)\r\n",
               kFileNames[sel]);
        Indicator_ShowChoice(sel);
        while (ModeUI_WaitHandStartOrClick()) {
            sel = (uint8_t)((sel + 1u) % (TEST_TURN_COUNT * 2u));
            printf("turn: %s\r\n", kFileNames[sel]);
            Indicator_ShowChoice(sel);
        }
        const TestTurn *t = &s_turns[sel / 2u];
        bool right = (sel % 2u) == 0u;
        Logger_SetFileName(kFileNames[sel]);

        Timer_DelayMs(SLALOM_TEST_START_DELAY_MS - GYRO_RECAL_MS); // 手を離す時間
        printf("gyro z offset: %.1f\r\n", App_RecalibrateGyroZ(GYRO_RECAL_MS));
        App_ResetGyroAngle(); // 走り出しの向きを 0° にする

        bool ok = RunOnce(t, right, true);
        if (!ok) {
            App_SetTargetVelocity(0.0f);
            DelayWatching(300);
            Logger_Stop();
            App_ControlLoop_SetEnabled(false);
            printf("timeout\r\n");
        }
        printf("done: %lu samples x %lu fields (recordable %lu ms)\r\n",
               (unsigned long)Logger_SampleCount(), (unsigned long)Logger_FieldCount(),
               (unsigned long)Logger_RecordableMs());
        SdSaveResult saved = ModeUI_SaveLogToSD(); // SDがあれば自動で保存

        // SD に保存できたら、UART へは送らずにすぐ次を選べるようにする(ログを貯めやすくするため)
        if (saved != SD_SAVE_OK) {
            printf("press button to DUMP\r\n");
            if (saved == SD_SAVE_FAILED) {
                ModeUI_WaitClickBlinking(IND_LOG_ERROR); // 保存の失敗を左後ろのLEDの点滅で知らせながら待つ
            } else {
                ModeUI_WaitClick();
            }
            Logger_Dump();
        }
    }
}

// ---- 小回りの連続の試験(速さを上げながら、右で行って左で戻る)----
// A(西と南に壁)から北向きに出て右の試験 → B(東と南に壁)の真ん中で東向きに止まる → 180° 回る →
// 左の試験 → A の真ん中で南向きに止まる → 180° 回る、をくり返す(置き直さずに右と左のログが同じ数ずつ取れる)。
// 1つの速さで SLALOM_SWEEP_REPEAT 往復し、選んだ始めの速さから終わりの速さまで、選べる速さの順に上げていく。
// 打ち切った・電池が下がったときは、その時の速さの番号を LED の棒グラフで点滅させて止まる。

// 区画の真ん中で 180° 回る(探索の超信地旋回と同じ速さ)。打ち切ったら false
static bool TurnAround(void) {
    App_SetPositionHold(true);
    App_SetTargetVelocity(0.0f);
    App_ControlLoop_SetEnabled(true);
    DelayWatching(100);
    App_StartPivot(180.0f, SEARCH_TURN_OMEGA_DPS, SEARCH_TURN_ALPHA_DPS2);
    bool ok = WaitMotionDone();
    DelayWatching(100);
    App_ControlLoop_SetEnabled(false);
    return ok;
}

// 選んでいた速さの番号(1〜)を棒グラフで点滅させ続ける(戻らない)
static void SweepHalt(const char *why, uint8_t speed_no) {
    App_ControlLoop_SetEnabled(false);
    printf("SLALOM SWEEP stopped (%s) at speed #%u\r\n", why, speed_no);
    while (1) {
        Indicator_ShowCount(speed_no);
        for (int i = 0; i < 50; i++) {
            if (FailSafe_IsTripped()) FailSafe_Halt();
            Timer_DelayMs(10);
        }
        Indicator_ClearNumber();
        Timer_DelayMs(300);
    }
}

void SlalomSweep_Run(void) {
    const uint8_t count = (uint8_t)(sizeof(kSpeeds) / sizeof(kSpeeds[0]));
    float v_from = ModeUI_SelectValue("FROM(s90)", "mm/s", kSpeeds, count, kSpeeds[0]);
    float v_to = ModeUI_SelectValue("TO(s90)", "mm/s", kSpeeds, count, kSpeeds[count - 1u]);
    uint8_t i_from = 0, i_to = 0;
    for (uint8_t i = 0; i < count; i++) {
        if (kSpeeds[i] == v_from) i_from = i;
        if (kSpeeds[i] == v_to) i_to = i;
    }
    if (i_to < i_from) i_to = i_from;
    // 吸引(2026-12-12)。FROM・TO の後に選ぶ(ショートカットの 6・7 は FROM・TO を順に埋めるので、前に置くとずれる)。
    // 回さずに決めると吸引なし。吸引ありのモデルは使わない(同定のため)
    static const float kSuctionChoice[] = { 1.0f, 2.0f };
    s_suction = (ModeUI_SelectValue("SUCTION(1 OFF 2 ON)", "", kSuctionChoice, 2u, 1.0f) == 2.0f);
    printf("SLALOM SWEEP: s90 %.0f -> %.0f mm/s, %u round trips each (wall control off), suction %s\r\n",
           kSpeeds[i_from], kSpeeds[i_to], SLALOM_SWEEP_REPEAT,
           s_suction ? "ON (fan 2.4 V each run, no suction model)" : "OFF");
    printf("put in cell A facing north, with the tail on the south wall. B is 2 east, 2 north. hand: START\r\n");
    if (FailSafe_IsTripped()) FailSafe_Halt();

    SetupLogger();
    Indicator_ClearNumber();
    while (ModeUI_WaitHandStartOrClick()) {
        // 最初の1回だけ手かざしで始める(クリックは無視する)
    }
    Timer_DelayMs(SLALOM_TEST_START_DELAY_MS - GYRO_RECAL_MS); // 手を離す時間

    bool first = true;
    for (uint8_t si = i_from; si <= i_to; si++) {
        s_s90_v = kSpeeds[si];
        ComputeTurns();
        for (uint8_t rep = 0; rep < SLALOM_SWEEP_REPEAT; rep++) {
            for (uint8_t dir = 0; dir < 2u; dir++) { // 0: 右(A → B)、1: 左(B → A)
                bool right = (dir == 0u);
                // 1 往復ごとに手で置き直す(2026-12-12。ユーザーの選択)。右の試験はいつも A の後ろの壁に付けて置いた所から、
                // 左の試験は B の真ん中で 180° 回った所から。置き直さずに続けると横のずれが走りごとにたまり、A での 180° で
                // 壁に当たって回りきれなかった(s90r_fan_0003・s90l_0008_dup1 で走り出す前の向きのずれが 135°・154°)
                bool from_wall = right;
                if (right && !first) {
                    // 左の試験で A の真ん中に南向きに止まっている。ボタン → 置き直す → 手かざしで次の往復
                    App_ControlLoop_SetEnabled(false);
                    printf("round done. press button, put in A facing north with the tail on the south wall, "
                           "then hand: START (s90 %.0f mm/s, round %u/%u)\r\n", s_s90_v, rep + 1u, SLALOM_SWEEP_REPEAT);
                    Indicator_ShowCount((uint8_t)(si + 1u)); // 次の速さの番号を棒グラフで出す
                    ModeUI_WaitClick();
                    while (ModeUI_WaitHandStartOrClick()) {
                        // ここからはクリックは無視する(手かざしだけで走り出す)
                    }
                    Indicator_ClearNumber();
                    Timer_DelayMs(SLALOM_TEST_START_DELAY_MS - GYRO_RECAL_MS); // 手を離す時間
                } else if (!right) {
                    DelayWatching(SLALOM_SWEEP_PAUSE_MS);
                    if (!TurnAround()) SweepHalt("turn around timeout", (uint8_t)(si + 1u));
                }
                first = false;
                float vbat = FailSafe_GetFilteredVoltage();
                printf("---- s90 %s %.0f mm/s (round %u/%u): vbat %.2f V\r\n", right ? "R" : "L", s_s90_v,
                       rep + 1u, SLALOM_SWEEP_REPEAT, vbat);
                if (vbat < LONG_LOG_MIN_VBAT_V) SweepHalt("low battery", (uint8_t)(si + 1u));

                // 吸引ありはファイル名に _fan を付ける(s90r_fan_NNNN。吸引なしと分けて数える)
                Logger_SetFileName(right ? (s_suction ? "s90r_fan" : "s90r") : (s_suction ? "s90l_fan" : "s90l"));
                printf("gyro z offset: %.1f\r\n", App_RecalibrateGyroZ(GYRO_RECAL_MS));
                if (right) App_ResetGyroAngle(); // 置き直した向きを 0° にする(往復の途中の左の試験では決め直さない)
                bool ok = RunOnce(&s_turns[0], right, from_wall);
                if (!ok) {
                    App_SetTargetVelocity(0.0f);
                    App_SetFanVoltage(0.0f); // 打ち切ったら吸引も止める
                    DelayWatching(300);
                    Logger_Stop();
                    App_ControlLoop_SetEnabled(false);
                }
                SdSaveResult saved = ModeUI_SaveLogToSD();
                if (!ok) SweepHalt("timeout", (uint8_t)(si + 1u));
                if (saved == SD_SAVE_FAILED) SweepHalt("SD save failed", (uint8_t)(si + 1u));
            }
        }
    }
    printf("SLALOM SWEEP: all done\r\n");
    SweepHalt("all done", (uint8_t)(i_to + 1u));
}
