#include "app/fan_ff_run.h"

#include <math.h>
#include <stdio.h>
#include "interface/timer.h"
#include "interface/button.h"
#include "interface/fan.h"
#include "interface/indicator.h"
#include "interface/log_store.h"
#include "app/mode_ui.h"
#include "app/control_loop.h"
#include "app/failsafe.h"
#include "app/logger.h"
#include "app/log_event.h"
#include "app/run_log.h"
#include "app/search_run.h" // MazeRun_StartSequence(後ろの壁から真ん中へ進む)

// 直進を吸引なし・ありで交互に走り、並進の FB が足した電圧を測る(説明は app/fan_ff_run.h)。

#define FAN_FF_SECTIONS        6       // 走る区画の数(通路は 7 区画。走らせる場所が 7 区画しかない。12-12)
// 吸引ありの印(0 でなければ吸引あり)。12-12 の初めはこのデューティ[%]固定で回し、その後は電圧一定(SUCTION_FAN_V)にした。
// ログの LOG_EV_FAN_RUN の duty にはこの値(30)が入る
#define FAN_FF_DUTY_PCT        30u
#define FAN_FF_MAX_RUNS        32u     // 1 回で走る本数の上限(結果の表の大きさ)
#define FAN_FF_LOG_DECIMATION  5u      // 記録の間隔[tick](探索と同じ 5ms。42 列で 34 KB/s)
#define FAN_FF_START_DELAY_MS  1000u   // 手を離してから動き出すまで
#define FAN_FF_SPINUP_MS       2000u   // ファンを回してから走り出すまで(回転が上がりきるのに約 1〜1.5 秒。0007)
#define FAN_FF_SETTLE_MS       500u    // 台形が終わってから(止まって位置が落ち着くまで)
#define FAN_FF_SPINDOWN_MS     1500u   // ファンを止めてから回るまで(惰性で回る羽根の振動と反トルクが収まるまで)
#define FAN_FF_PAUSE_MS        500u    // 回った後、次の走りの前の待ち

static float s_accel = 3000.0f;
static const float kSpeeds[] = SPEED_SELECT_STRAIGHT_V_MM_S;
static const float kAccels[] = SPEED_SELECT_ACCEL_MM_S2;
static const float kPairs[] = { 1.0f, 2.0f };

static bool s_streaming = false;

// 1 本ごとの結果(終わりに UART へまとめて出す)
typedef struct {
    float v_max;
    uint32_t duty;
    float fb_cruise; // 一定の速さの間の並進の FB の平均[V](NAN なら一定の速さの所がなかった)
    float fb_accel;  // 加速の間の平均[V]
} RunResult;
static RunResult s_res[FAN_FF_MAX_RUNS];
static uint32_t s_done = 0u;

static float DistanceMm(void) {
    return (float)FAN_FF_SECTIONS * SECTION_MM;
}

// 台形の時間の見積もり[ms]の 1.5 倍 + 1 秒(これを過ぎても終わらなければ打ち切る)
static uint32_t TimeoutMs(float v_max) {
    float ms = (DistanceMm() / v_max + v_max / s_accel) * 1000.0f;
    return (uint32_t)(ms * 1.5f) + 1000u;
}

// なし・あり・あり・なし のくり返し(行きと帰りが交互なので、向きと吸引が重ならないように)。番号は全体で数える
static uint32_t DutyFor(uint32_t i) {
    uint32_t k = i % 4u;
    return (k == 1u || k == 2u) ? FAN_FF_DUTY_PCT : 0u;
}

// duty > 0 なら吸引の電圧一定(SUCTION_FAN_V。2026-12-12 から。それまでは duty のデューティ固定)、0 なら止める
static void SetFan(uint32_t duty) {
    App_SetFanVoltage((duty > 0u) ? SUCTION_FAN_V : 0.0f);
    Logger_Event(LOG_EV_FAN_DUTY, (float)Fan_GetDutyPermille() * 0.1f, (duty > 0u) ? SUCTION_FAN_V : 0.0f, 0.0f, 0.0f,
                 0.0f);
}

// フェイルセーフが働いていたら、ファンを止めて記録を閉じてから止まる(戻らない)
static void CheckFailSafe(void) {
    if (!FailSafe_IsTripped()) return;
    App_SetFanVoltage(0.0f);
    Logger_Event(LOG_EV_FAILSAFE, (float)FailSafe_GetCause(), FailSafe_GetFilteredVoltage(), 0.0f, 0.0f, 0.0f);
    Timer_DelayMs(FAN_FF_LOG_DECIMATION * 2u); // イベントが記録の行に入るのを待つ
    if (s_streaming) {
        Logger_StreamEnd(NULL); // ここまでのログは残す
        s_streaming = false;
    } else {
        Logger_Stop();
    }
    printf("FAILSAFE: %s (vbat=%.2f V)\r\n", FailSafe_CauseName(FailSafe_GetCause()), FailSafe_GetFilteredVoltage());
    FailSafe_Halt();
}

// ms 待つ(フェイルセーフを見て、SD へ送る)
static void Wait(uint32_t ms) {
    uint32_t t0 = Timer_GetMs();
    while (Timer_GetMs() - t0 < ms) {
        CheckFailSafe();
        if (s_streaming) Logger_StreamPoll();
        Timer_DelayMs(1);
    }
}

static bool Pressed(void) {
    if (!Button_IsPressed()) return false;
    Timer_DelayMs(20);
    return Button_IsPressed();
}

// 止まっている所(通路の端の区画の真ん中)で 180° 回る。打ち切ったら false
static bool TurnAround(void) {
    App_SetPositionHold(true);
    App_SetTargetVelocity(0.0f);
    App_ControlLoop_SetEnabled(true);
    Wait(100);
    App_StartPivot(180.0f, SEARCH_TURN_OMEGA_DPS, SEARCH_TURN_ALPHA_DPS2);
    uint32_t t0 = Timer_GetMs();
    while (!App_IsMotionDone()) {
        Wait(1);
        if (Timer_GetMs() - t0 > 3000u) return false;
    }
    Wait(100);
    App_ControlLoop_SetEnabled(false);
    return true;
}

// 1 本走る(i は 0 から)。制御を無効にした、止まった状態で呼ぶ。終わりも制御を無効にして戻る。打ち切ったら false
static bool RunOne(uint32_t i, float v_max) {
    const ControlDebug *d = App_GetControlDebug();
    uint32_t duty = DutyFor(i);

    // ゼロ点はファンを止めて測る(12-12 に決めた。回したままだと 100ms の平均が ±1dps 揺れる)
    float ofs = App_RecalibrateGyroZ(GYRO_RECAL_MS);
    App_SetPositionHold(true);
    App_SetTargetVelocity(0.0f);
    App_ControlLoop_SetEnabled(true);
    if (duty > 0u) SetFan(duty);
    Wait(FAN_FF_SPINUP_MS); // 吸引なしでも同じだけ待つ(時間と電池の減りを揃える)

    float vbat = FailSafe_GetFilteredVoltage();
    printf("---- #%lu: fan %lu%%, v %.0f mm/s, accel %.0f mm/s^2, vbat %.2f V, gyro z offset %.1f\r\n",
           (unsigned long)(i + 1u), (unsigned long)duty, v_max, s_accel, vbat, ofs);
    Logger_Event(LOG_EV_FAN_RUN, (float)(i + 1u), (float)duty, v_max, s_accel, vbat);

    App_StartStraight(DistanceMm(), v_max, 0.0f, s_accel);
    uint32_t t0 = Timer_GetMs();
    bool ok = true;
    float sum_c = 0.0f, sum_a = 0.0f;
    uint32_t n_c = 0u, n_a = 0u;
    while (!App_IsMotionDone()) {
        // 並進の FB が足した電圧を、一定の速さの間と加速の間に分けて平均する(減速は使わない)
        if (d->target_mm_s > 0.0f) {
            if (fabsf(d->target_acc) < 1.0f) {
                sum_c += d->fb_s;
                n_c++;
            } else if (d->target_acc > 0.0f) {
                sum_a += d->fb_s;
                n_a++;
            }
        }
        Wait(1);
        if (Timer_GetMs() - t0 > TimeoutMs(v_max)) {
            printf("timeout\r\n");
            App_SetTargetVelocity(0.0f);
            ok = false;
            break;
        }
    }
    Wait(FAN_FF_SETTLE_MS);

    float fb_c = (n_c > 0u) ? sum_c / (float)n_c : NAN;
    float fb_a = (n_a > 0u) ? sum_a / (float)n_a : NAN;
    float angle_err = d->angle_ref_deg - d->angle_deg;
    Logger_Event(LOG_EV_FAN_RUN_END, (float)(i + 1u), fb_c, fb_a, d->along_err_mm, angle_err);
    printf("     fb_s cruise %.3f V (%lu), accel %.3f V (%lu), along err %.1f mm, angle err %.2f deg\r\n",
           fb_c, (unsigned long)n_c, fb_a, (unsigned long)n_a, d->along_err_mm, angle_err);
    if (s_done < FAN_FF_MAX_RUNS) {
        s_res[s_done] = (RunResult){ .v_max = v_max, .duty = duty, .fb_cruise = fb_c, .fb_accel = fb_a };
        s_done++;
    }

    if (duty > 0u) SetFan(0u);
    Wait(FAN_FF_SPINDOWN_MS);
    App_ControlLoop_SetEnabled(false);
    return ok;
}

// 速さごとに、吸引なし・ありの一定の速さの間の FB の平均と差を出し、差を ΔV0 + ΔA·v に合わせる
static void PrintSummary(void) {
    printf("FAN RUN: fb_s per run [V]\r\n");
    for (uint32_t i = 0; i < s_done; i++) {
        printf("  #%lu v %5.0f fan %3lu%%  cruise %7.3f  accel %7.3f\r\n", (unsigned long)(i + 1u),
               s_res[i].v_max, (unsigned long)s_res[i].duty, s_res[i].fb_cruise, s_res[i].fb_accel);
    }
    printf("  v      off_cruise on_cruise  diff   | off_accel on_accel  diff\r\n");
    float sx = 0.0f, sy = 0.0f, sxx = 0.0f, sxy = 0.0f;
    uint32_t np = 0u;
    for (uint32_t i = 0; i < s_done; i++) {
        float v = s_res[i].v_max;
        bool seen = false;
        for (uint32_t j = 0; j < i; j++) {
            if (s_res[j].v_max == v) seen = true;
        }
        if (seen) continue;
        float sum[2][2] = { { 0 } };
        uint32_t n[2][2] = { { 0 } };
        for (uint32_t j = 0; j < s_done; j++) {
            if (s_res[j].v_max != v) continue;
            uint32_t k = (s_res[j].duty > 0u) ? 1u : 0u;
            if (!isnan(s_res[j].fb_cruise)) { sum[k][0] += s_res[j].fb_cruise; n[k][0]++; }
            if (!isnan(s_res[j].fb_accel)) { sum[k][1] += s_res[j].fb_accel; n[k][1]++; }
        }
        float m[2][2];
        for (uint32_t k = 0; k < 2u; k++) {
            for (uint32_t c = 0; c < 2u; c++) m[k][c] = (n[k][c] > 0u) ? sum[k][c] / (float)n[k][c] : NAN;
        }
        float dc = m[1][0] - m[0][0];
        printf("  %5.0f  %7.3f   %7.3f  %7.3f  | %7.3f  %7.3f  %7.3f\r\n", v, m[0][0], m[1][0], dc,
               m[0][1], m[1][1], m[1][1] - m[0][1]);
        if (!isnan(dc)) {
            float x = v * 0.001f; // [m/s]
            sx += x; sy += dc; sxx += x * x; sxy += x * dc;
            np++;
        }
    }
    float den = (float)np * sxx - sx * sx;
    if (np >= 2u && fabsf(den) > 1e-6f) {
        float da = ((float)np * sxy - sx * sy) / den;
        float dv0 = (sy - da * sx) / (float)np;
        printf("  cruise diff = %.3f V + %.3f V/(m/s) * v  (fan on - off; MODEL_V0 %.3f, MODEL_A %.3f)\r\n", dv0, da,
               MODEL_V0, MODEL_A);
    }
}

// 終わり(全部走った・打ち切った)。ファンを止め、記録を閉じて、走った数を点滅で出し続ける(戻らない)
static void Finish(const char *why) {
    App_SetFanVoltage(0.0f);
    App_ControlLoop_SetEnabled(false);
    Logger_Event(LOG_EV_CLICK, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    Wait(FAN_FF_LOG_DECIMATION * 2u);
    bool saved = true;
    if (s_streaming) {
        saved = Logger_StreamEnd(NULL);
        s_streaming = false;
    } else {
        Logger_Stop();
    }
    printf("FAN RUN stopped (%s) after %lu runs, log %s\r\n", why, (unsigned long)s_done,
           saved ? "saved" : "save FAILED");
    PrintSummary();
    Indicator_SetStatus(saved ? IND_NONE : IND_LOG_ERROR);
    uint8_t no = (uint8_t)((s_done > 15u) ? 15u : s_done);
    while (1) {
        Indicator_ShowCount(no);
        Wait(500);
        Indicator_ClearNumber();
        Wait(300);
    }
}

// 選んだ値の番号を表から探す
static uint8_t IndexOf(const float *values, uint8_t count, float v) {
    for (uint8_t i = 0; i < count; i++) {
        if (values[i] == v) return i;
    }
    return 0;
}

void FanFfRun_Run(void) {
    const uint8_t nv = (uint8_t)(sizeof(kSpeeds) / sizeof(kSpeeds[0]));
    const uint8_t na = (uint8_t)(sizeof(kAccels) / sizeof(kAccels[0]));
    uint8_t v0 = IndexOf(kSpeeds, nv, ModeUI_SelectValue("SPEED FROM", "mm/s", kSpeeds, nv, kSpeeds[0]));
    uint8_t v1 = IndexOf(kSpeeds, nv, ModeUI_SelectValue("SPEED TO", "mm/s", kSpeeds, nv, 1000.0f));
    if (v1 < v0) v1 = v0;
    s_accel = ModeUI_SelectValue("ACCEL", "mm/s2", kAccels, na, 3000.0f);
    uint32_t pairs = (uint32_t)ModeUI_SelectValue("PAIRS", "", kPairs,
                                                  (uint8_t)(sizeof(kPairs) / sizeof(kPairs[0])), 1.0f);
    uint32_t per_speed = pairs * 2u;
    uint32_t runs = (uint32_t)(v1 - v0 + 1u) * per_speed;
    if (runs > FAN_FF_MAX_RUNS) runs = FAN_FF_MAX_RUNS;

    // 一定の速さの所ができる上限(加速と減速だけで 6 区画を使い切る速さ)
    float v_reach = sqrtf(s_accel * DistanceMm());
    printf("FAN RUN: %d sections with the velocity FB, fan off/on = 0/%u%%, v %.0f..%.0f mm/s, accel %.0f mm/s^2, "
           "%lu runs (%lu per speed, order: off on on off ...)\r\n",
           FAN_FF_SECTIONS, (unsigned)FAN_FF_DUTY_PCT, kSpeeds[v0], kSpeeds[v1], s_accel, (unsigned long)runs,
           (unsigned long)per_speed);
    if (kSpeeds[v1] >= v_reach) {
        printf("NOTE: no cruise above %.0f mm/s at this accel (only the accel part is measured)\r\n", v_reach);
    }
    printf("MODEL: a=%.3f V0=%.3f b=%.3f D=%.3f [V], VS: KP=%.2f KI=%.1f (I max %.2f V)\r\n", MODEL_A, MODEL_V0,
           MODEL_B, MODEL_D, DRIVE_VS_KP, DRIVE_VS_KI, DRIVE_VS_I_LIMIT_V);
    printf("put at an end cell of a corridor (%d cells), facing along it, with the tail on the end wall. hand: START\r\n",
           FAN_FF_SECTIONS + 1);
    if (FailSafe_IsTripped()) FailSafe_Halt();

    s_done = 0u;
    Indicator_ClearNumber();
    ModeUI_WaitHandStart();
    Timer_DelayMs(FAN_FF_START_DELAY_MS - GYRO_RECAL_MS); // 手を離す時間
    printf("gyro z offset: %.1f\r\n", App_RecalibrateGyroZ(GYRO_RECAL_MS));
    App_ResetGyroAngle(); // 置いた向きを 0° にする(往復の途中では決め直さない)

    RunLog_Setup("fan", "ffrun", FAN_FF_LOG_DECIMATION);
    char path[LOG_STORE_PATH_MAX];
    s_streaming = Logger_StreamBegin(path, sizeof(path));
    printf("log: %s\r\n", s_streaming ? path : "(no SD, not saved)");
    Logger_Start();
    Logger_Event(LOG_EV_MODE, (float)ModeUI_CurrentMode(), 0.0f, 0.0f, 0.0f, 0.0f);

    // 後ろの壁に付けて置いた所から、端の区画の真ん中へ進む(ファンなし)
    App_SetPositionHold(true);
    App_SetTargetVelocity(0.0f);
    App_ControlLoop_SetEnabled(true);
    if (!MazeRun_StartSequence()) Finish("start sequence");
    App_ControlLoop_SetEnabled(false);

    for (uint32_t i = 0; i < runs; i++) {
        float v_max = kSpeeds[v0 + i / per_speed];
        if (i > 0u) {
            if (!TurnAround()) Finish("turn around");
            Wait(FAN_FF_PAUSE_MS);
        }
        if (Pressed()) Finish("button");
        if (FailSafe_GetFilteredVoltage() < LONG_LOG_MIN_VBAT_V) Finish("low battery");
        Indicator_ShowCount((uint8_t)((i + 1u > 15u) ? 15u : i + 1u));
        if (!RunOne(i, v_max)) Finish("timeout");
    }
    Finish("all done");
}
