#include "app/fan_accel.h"

#include <math.h>
#include <stdio.h>
#include "interface/timer.h"
#include "interface/fan.h"
#include "interface/indicator.h"
#include "interface/log_store.h"
#include "app/mode_ui.h"
#include "app/control_loop.h"
#include "app/failsafe.h"
#include "app/logger.h"
#include "app/log_event.h"

// 吸引ありの加減速の限界(説明は app/fan_accel.h)。

#define FAN_ACCEL_DIST_MM        2700.0f // 台形の距離(16 区画 2880mm から止まる余白 180mm を引いた。計画の案)
// 距離の中止の線。2700 ちょうどだと、FF が効きすぎた日に減速の終わりの前に届き、急ブレーキで車輪がロックした
// (accel_0021〜0025)。2700mm で止まると鼻先から前の壁まで約 70mm(尾から中心 37.66、中心から鼻先 62.34)なので、
// 50mm の行き過ぎまでは許す(2026-12-12)
#define FAN_ACCEL_ABORT_DIST_MM  2750.0f
#define FAN_ACCEL_V_MAX          3000.0f // [mm/s]
// 吸引は電圧一定(SUCTION_FAN_V。accel_0034 までは 30% のデューティ固定)
#define FAN_ACCEL_ABORT_DEG      30.0f   // 向きのずれがこれを超えたら止める
#define FAN_ACCEL_LOG_DECIMATION 2u      // 記録の間隔[tick](29 列で 58 KB/s)
#define FAN_ACCEL_START_DELAY_MS 1000u   // 手を離してから動き出すまで
#define FAN_ACCEL_SPINUP_MS      2000u   // ファンを回してから走り出すまで(ユーザーの選択。ffrun と同じ)
#define FAN_ACCEL_SETTLE_MS      300u    // 台形が終わってから(FF だけで止まりきるまで)
#define FAN_ACCEL_HOLD_MS        500u    // 並進の FB を戻してから、ファンを止めるまで
#define FAN_ACCEL_SPINDOWN_MS    1000u   // ファンを止めてから、制御を切るまで

// 加速度は 10 m/s² に固定し、減速度だけを段にする(2026-12-12)。12-12 の 0011〜0019 で、加速は 15 m/s² まで
// すべらず、減速は 10 m/s² から車輪がすべったので、減速の限界を下から探す。5 は非吸引の限界(比べる用)
#define FAN_ACCEL_ACCEL          10000.0f // [mm/s²]
#define FAN_ACCEL_STEP_SHOW_MS   1000u    // 撮った後のボタンの後、次の段を棒グラフで見せる時間
static const float kDecels[] = { 5000.0f, 6000.0f, 7000.0f, 8000.0f, 9000.0f, 10000.0f };
#define FAN_ACCEL_STEPS ((uint8_t)(sizeof(kDecels) / sizeof(kDecels[0])))

static bool s_streaming = false;

// 走りの間だけ変える設定を元に戻す(並進の FB・FF・横のずれの FB)
static void RestoreControl(void) {
    App_SetStraightFF(false, 0.0f, 0.0f);
    App_SetVelocityFeedback(true);
    App_SetLateralControl(true);
}

// フェイルセーフが働いていたら、ファンを止めて記録を閉じてから止まる(戻らない)
static void CheckFailSafe(void) {
    if (!FailSafe_IsTripped()) return;
    App_SetFanVoltage(0.0f);
    RestoreControl();
    Logger_Event(LOG_EV_FAILSAFE, (float)FailSafe_GetCause(), FailSafe_GetFilteredVoltage(), 0.0f, 0.0f, 0.0f);
    Timer_DelayMs(FAN_ACCEL_LOG_DECIMATION * 2u); // イベントが記録の行に入るのを待つ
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

static void SetupLogger(void) {
    const ControlDebug *d = App_GetControlDebug();
    Logger_Init();
    Logger_SetDirName("fan");
    Logger_SetFileName("accel");
    Logger_AddField("target", &d->target_mm_s);
    Logger_AddField("target_acc", &d->target_acc);
    Logger_AddField("pos_ref", &d->pos_ref);
    Logger_AddField("dist", &d->dist_mm);
    Logger_AddField("vl", &d->vl);
    Logger_AddField("vr", &d->vr);
    Logger_AddField("pwm_l", &d->pwm_l);
    Logger_AddField("pwm_r", &d->pwm_r);
    Logger_AddField("ff_l", &d->ff_l);
    Logger_AddField("ff_r", &d->ff_r);
    Logger_AddField("fb_s", &d->fb_s);
    Logger_AddField("fb_d", &d->fb_d);
    Logger_AddField("sat_l", &d->sat_l);
    Logger_AddField("sat_r", &d->sat_r);
    Logger_AddField("gyro_z", &d->gyro_z_dps);
    Logger_AddField("angle_ref", &d->angle_ref_deg);
    Logger_AddField("angle", &d->angle_deg);
    Logger_AddField("vbat", &d->vbat);
    Logger_AddField("acc_x", &d->acc_x); // 機体の前後の加速度(車輪の速さの変わり方と比べて、すべりを見る)
    Logger_AddField("acc_y", &d->acc_y);
    // 前の壁のセンサー(止まった所で前の壁までの距離が分かる。車輪の距離と比べて減速のすべりを見る。2026-12-12。29 列)
    Logger_AddField("ad_fl", &d->ad_fl);
    Logger_AddField("ad_fr", &d->ad_fr);
    Logger_AddField("fan_duty", &d->fan_duty); // 吸引ファンのデューティ[%](電圧一定。2026-12-12。30 列)
    Logger_AddEventFields();
    Logger_SetDecimation(FAN_ACCEL_LOG_DECIMATION);
}

// 1 本走る(step は 0 から)。手かざしで始めた後に呼ぶ。ログを保存できたら true
static bool RunOne(uint8_t step) {
    const ControlDebug *d = App_GetControlDebug();
    float accel = FAN_ACCEL_ACCEL;
    float decel = kDecels[step];

    float ofs = App_RecalibrateGyroZ(GYRO_RECAL_MS); // ゼロ点はファンを止めて測る(12-12 に決めた)
    App_ResetGyroAngle(); // 置いた向きを 0° にする(1 本ごとに置き直すので毎回)

    SetupLogger();
    char path[LOG_STORE_PATH_MAX];
    s_streaming = Logger_StreamBegin(path, sizeof(path));
    printf("log: %s\r\n", s_streaming ? path : "(no SD, not saved)");
    Logger_Start();
    Logger_Event(LOG_EV_MODE, (float)ModeUI_CurrentMode(), 0.0f, 0.0f, 0.0f, 0.0f);

    App_SetLateralControl(false); // 目標の向きは 0 のまま(横のずれでずらさない)
    App_SetPositionHold(true);
    App_SetTargetVelocity(0.0f);
    App_ControlLoop_SetEnabled(true);
    App_SetFanVoltage(SUCTION_FAN_V);
    Logger_Event(LOG_EV_FAN_DUTY, (float)Fan_GetDutyPermille() * 0.1f, SUCTION_FAN_V, 0.0f, 0.0f, 0.0f);
    Wait(FAN_ACCEL_SPINUP_MS);

    float vbat = FailSafe_GetFilteredVoltage();
    printf("---- #%u: accel %.0f / decel %.0f mm/s^2, v %.0f mm/s, %.0f mm, fan %.1f V, vbat %.2f V, "
           "gyro z offset %.1f\r\n",
           (unsigned)(step + 1u), accel, decel, FAN_ACCEL_V_MAX, FAN_ACCEL_DIST_MM, SUCTION_FAN_V, vbat, ofs);
    Logger_Event(LOG_EV_FAN_ACCEL, (float)(step + 1u), accel, FAN_ACCEL_V_MAX, vbat, decel);

    // ここから並進は FF だけ(吸引ありの V0・B)
    App_SetStraightFF(true, MODEL_V0_SUCTION, MODEL_B_SUCTION);
    App_SetVelocityFeedback(false);
    App_StartStraightAD(FAN_ACCEL_DIST_MM, FAN_ACCEL_V_MAX, 0.0f, accel, decel);

    uint32_t timeout = (uint32_t)((FAN_ACCEL_DIST_MM / FAN_ACCEL_V_MAX + 0.5f * FAN_ACCEL_V_MAX / accel
                                   + 0.5f * FAN_ACCEL_V_MAX / decel) * 1500.0f) + 1000u;
    uint32_t t0 = Timer_GetMs();
    int reason = 0;
    while (!App_IsMotionDone()) {
        float angle_err = d->angle_ref_deg - d->angle_deg;
        if (fabsf(angle_err) > FAN_ACCEL_ABORT_DEG) reason = 1;
        else if (d->dist_mm > FAN_ACCEL_ABORT_DIST_MM) reason = 2;
        if (reason != 0) {
            // 中止: 並進の FB を戻して、目標の速さを 0 にする(台形は打ち切られる)
            RestoreControl();
            App_SetLateralControl(false);
            App_SetTargetVelocity(0.0f);
            float v = 0.5f * (d->vl + d->vr);
            Logger_Event(LOG_EV_FAN_ACCEL_ABORT, (float)reason, d->dist_mm, angle_err, v, 0.0f);
            printf("ABORT: %s (dist %.0f mm, angle err %.1f deg, v %.0f mm/s)\r\n",
                   (reason == 1) ? "angle" : "distance", d->dist_mm, angle_err, v);
            break;
        }
        Wait(1);
        if (Timer_GetMs() - t0 > timeout) {
            printf("timeout\r\n");
            break;
        }
    }
    Wait(FAN_ACCEL_SETTLE_MS);

    float angle_err = d->angle_ref_deg - d->angle_deg;
    Logger_Event(LOG_EV_FAN_ACCEL_END, (float)(step + 1u), d->sat_l, d->sat_r, d->dist_mm, angle_err);
    printf("     dist %.1f mm (profile %.0f), angle err %.2f deg, PWM saturated ticks L %.0f R %.0f, "
           "front wall FL %.0f FR %.0f\r\n",
           d->dist_mm, FAN_ACCEL_DIST_MM, angle_err, d->sat_l, d->sat_r, d->ad_fl, d->ad_fr);

    RestoreControl(); // 並進の FB を戻して、止まった所を保つ
    App_SetLateralControl(false);
    App_SetTargetVelocity(0.0f);
    Wait(FAN_ACCEL_HOLD_MS);
    App_SetFanVoltage(0.0f);
    Logger_Event(LOG_EV_FAN_DUTY, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    Wait(FAN_ACCEL_SPINDOWN_MS);
    App_ControlLoop_SetEnabled(false);
    App_SetLateralControl(true);

    Logger_Event(LOG_EV_CLICK, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    Wait(FAN_ACCEL_LOG_DECIMATION * 2u);
    bool saved = true;
    if (s_streaming) {
        saved = Logger_StreamEnd(NULL);
        s_streaming = false;
    } else {
        Logger_Stop();
    }
    printf("     log %s\r\n", saved ? "saved" : "save FAILED");
    return saved;
}

// 止まった所をカメラで真上から撮る間、直結の LED_1〜6 を全部点けてボタンを待つ(棒グラフは消す。
// camera-pose で位置・向きを測るときの点け方。SLIP の CAMERA・CAMERA_LED と同じ)。
// ボタンを押すまで手かざしを見ないので、持ち上げて運ぶ間に走り出すこともない(12-12 のボタン待ちを兼ねる)。
// ログの保存に失敗していたら、押した後に失敗のランプを点けたままにする
static void WaitPhoto(uint8_t step, bool saved) {
    printf("#%u: take a photo of the STOP from above (LEDs on), then press button\r\n", (unsigned)(step + 1u));
    Indicator_ClearNumber();
    Indicator_SetStatus(IND_ALL);
    ModeUI_WaitClick();
    Indicator_SetStatus(saved ? IND_NONE : IND_LOG_ERROR);
}

// 置いた所(走り出す所)も撮る: 手かざしを待つ間、直結の LED_1〜6 を全部点けておく(棒グラフは消す)。
// 置いて撮ってから手をかざす(手を見つけると ModeUI_WaitHandStart が LED を手の合図に変える)。2026-12-12
static void WaitStartPhotoAndHand(uint8_t step) {
    printf("clean the tires, put at the end of the 16-cell straight with the tail on the wall, "
           "take a photo of the START from above (LEDs on), then hand: START (#%u, decel %.0f mm/s^2)\r\n",
           (unsigned)(step + 1u), kDecels[step]);
    Indicator_ClearNumber();
    Indicator_SetStatus(IND_ALL);
    ModeUI_WaitHandStart();
    Indicator_SetStatus(IND_NONE);
}

void FanAccel_Run(void) {
    uint8_t step = 0u;
    float d0 = ModeUI_SelectValue("DECEL FROM", "mm/s2", kDecels, FAN_ACCEL_STEPS, 6000.0f);
    for (uint8_t i = 0; i < FAN_ACCEL_STEPS; i++) {
        if (kDecels[i] == d0) step = i;
    }
    printf("FAN ACCEL: feedforward only (V0 %.3f, B %.3f), fan %.1f V, 0 -> %.0f mm/s -> 0 in %.0f mm, "
           "accel %.0f, decel %.0f..%.0f mm/s^2 one run each\r\n",
           MODEL_V0_SUCTION, MODEL_B_SUCTION, SUCTION_FAN_V, FAN_ACCEL_V_MAX, FAN_ACCEL_DIST_MM,
           FAN_ACCEL_ACCEL, kDecels[step], kDecels[FAN_ACCEL_STEPS - 1u]);
    printf("abort: angle err > %.0f deg or beyond %.0f mm. velocity failsafe stays on\r\n", FAN_ACCEL_ABORT_DEG,
           FAN_ACCEL_ABORT_DIST_MM);
    if (FailSafe_IsTripped()) FailSafe_Halt();

    // 最後の段(10 m/s²)まで行ったら、その段をくり返す(同じ減速度を何本か取るため。DECEL FROM で 10 を選べば
    // 10 だけを続けて取れる。2026-12-12)。やめるときは電源を切る
    while (1) {
        Indicator_ShowCount((uint8_t)(step + 1u)); // 次の段を棒グラフで少し見せてから、撮るために LED を全部点ける
        Timer_DelayMs(FAN_ACCEL_STEP_SHOW_MS);
        WaitStartPhotoAndHand(step);
        Timer_DelayMs(FAN_ACCEL_START_DELAY_MS - GYRO_RECAL_MS); // 手を離す時間
        bool saved = RunOne(step);
        WaitPhoto(step, saved);
        if (step + 1u < FAN_ACCEL_STEPS) step++;
    }
}
