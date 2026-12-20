#include "app/party_mode.h"

#include <stddef.h>
#include <stdio.h>
#include "interface/timer.h"
#include "app/mode_ui.h"
#include "app/control_loop.h"
#include "app/failsafe.h"
#include "app/logger.h"
#include "app/run_log.h"
#include "interface/button.h"
#include "interface/fan.h"
#include "interface/log_store.h"

// 手を離してから向きを保ち始めるまでの待ち[ms](手を離す時間)。
#define PARTY_START_DELAY_MS 1000

// 記録の間隔[tick]。走りながら SD へ流すので、ボタンで止めるまで全部残る(探索と同じ 5ms ごと)。
#define PARTY_LOG_DECIMATION 5
// 途中経過(流したブロックの数・捨てた行の数)を UART に出す間隔
#define PARTY_REPORT_MS      10000u
#define PARTY_SAVED_LIGHT_MS 500u // 書けたときに直結の LED を全部点ける時間

// 全部の値 + イベント(app/run_log)
static void SetupLogger(void) {
    RunLog_Setup("party", "hold", PARTY_LOG_DECIMATION);
}

static bool Pressed(void) {
    if (!Button_IsPressed()) return false;
    Timer_DelayMs(20);
    return Button_IsPressed();
}

static void PrintStats(const char *head, uint32_t elapsed_ms) {
    LoggerStreamStats st;
    Logger_StreamGetStats(&st);
    printf("%s %.0f s: blocks %lu, dropped %lu rows, write avg %lu max %lu ms%s\r\n",
           head, (float)elapsed_ms / 1000.0f, (unsigned long)st.blocks, (unsigned long)st.dropped_rows,
           (unsigned long)st.write_avg_ms, (unsigned long)st.write_max_ms,
           Logger_StreamFailed() ? "  SD FAILED" : "");
}

// 向き・前後の位置を保つ本体。fan_duty_pct > 0 なら、向きを保ち始めるときに吸引ファンも回す
// (ジャイロのゼロ点を測り終えてから回す。羽根の振動がゼロ点に入らないように)。
static void RunHold(uint32_t fan_duty_pct) {
    printf("PARTY: keep heading (gyro) and position (encoders), log streamed to SD until STOP\r\n");
    printf("ANGULAR: %s K_THETA=%.3f V/rad K_OMEGA=%.3f V/(rad/s), limit %.1f V\r\n",
           ANGULAR_CONTROL_ENABLE ? "ON" : "OFF", DRIVE_VD_K_THETA, DRIVE_VD_K_OMEGA,
           DRIVE_VD_FB_LIMIT_V);

    if (fan_duty_pct > 0u) {
        printf("FAN: %lu%% while holding (params.h PARTY_FAN_DUTY_PCT). it stops on failsafe "
               "and when you press STOP, so it falls off a tilted board\r\n",
               (unsigned long)fan_duty_pct);
    }

    if (FailSafe_IsTripped()) FailSafe_Halt(); // 起動時の低電圧など

    App_SetPositionHold(true); // 向きに加えて、前後の位置も保つ(車輪で測った距離を、有効にした所に戻す)

    while (1) {
        printf("hold hand over front-left sensor to START\r\n");
        ModeUI_WaitHandStart();
        Timer_DelayMs(PARTY_START_DELAY_MS - GYRO_RECAL_MS); // 手を離す時間
        // 機体が止まっている間に、ジャイロのゼロ点を測り直す(向きがゆっくり回っていかないように)
        float gyro_offset = App_RecalibrateGyroZ(GYRO_RECAL_MS);
        printf("gyro z offset: %.1f\r\n", gyro_offset);
        App_ResetGyroAngle(); // 今の向きを 0° にする(保つ向きの基準)

        SetupLogger();
        char path[LOG_STORE_PATH_MAX];
        bool logging = Logger_StreamBegin(path, sizeof(path));
        printf("log: %s\r\n", logging ? path : "(no SD, not saved)");

        // 有効にした時点の向きを保つ(目標の角速度は0のまま)
        Logger_Start(); // ここから記録(手かざしで始めた走りの始まり)
        Logger_Event(LOG_EV_MODE, (float)ModeUI_CurrentMode(), 0.0f, 0.0f, 0.0f, 0.0f);
        Logger_Event(LOG_EV_HAND_START, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        Logger_Event(LOG_EV_GYRO_RECAL, gyro_offset, 0.0f, 0.0f, 0.0f, 0.0f);
        App_SetTargetVelocity(0.0f);
        App_ControlLoop_SetEnabled(true);
        if (fan_duty_pct > 0u) {
            Fan_SetDuty(fan_duty_pct); // ゼロ点を測り終えた後なので、羽根の振動はゼロ点に入らない
            Logger_Event(LOG_EV_FAN_DUTY, (float)fan_duty_pct, 0.0f, 0.0f, 0.0f, 0.0f);
        }
        printf("holding heading%s. press button to STOP\r\n",
               (fan_duty_pct > 0u) ? " with the fan" : "");

        uint32_t t0 = Timer_GetMs();
        uint32_t last_report = t0;
        while (1) {
            if (FailSafe_IsTripped()) {
                if (fan_duty_pct > 0u) { // FailSafe_Halt でも止まるが、待たずに止める
                    Fan_Stop();
                    Logger_Event(LOG_EV_FAN_DUTY, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
                }
                Logger_Event(LOG_EV_FAILSAFE, (float)FailSafe_GetCause(), FailSafe_GetFilteredVoltage(),
                             0.0f, 0.0f, 0.0f);
                Timer_DelayMs(PARTY_LOG_DECIMATION * 2u); // イベントが記録の行に入るのを待つ
                if (logging) Logger_StreamEnd(NULL); // ここまでのログは残す
                FailSafe_Halt();
            }
            if (logging) Logger_StreamPoll();
            uint32_t now = Timer_GetMs();
            if (logging && now - last_report >= PARTY_REPORT_MS) {
                last_report = now;
                PrintStats(" ", now - t0);
            }
            if (Pressed()) break;
        }
        if (fan_duty_pct > 0u) {
            Fan_Stop();
            Logger_Event(LOG_EV_FAN_DUTY, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }
        Logger_Event(LOG_EV_CLICK, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        App_ControlLoop_SetEnabled(false);
        Timer_DelayMs(PARTY_LOG_DECIMATION * 2u); // イベントが記録の行に入るのを待つ
        while (Button_IsPressed()) Timer_DelayMs(10);

        if (logging) {
            bool ok = Logger_StreamEnd(NULL);
            PrintStats(ok ? "stopped, log saved:" : "stopped, log save FAILED:", Timer_GetMs() - t0);
            Indicator_SetStatus(ok ? IND_ALL : IND_LOG_ERROR);
            Timer_DelayMs(PARTY_SAVED_LIGHT_MS);
            Indicator_SetStatus(ok ? IND_NONE : IND_LOG_ERROR);
        } else {
            Logger_Stop();
            printf("stopped\r\n");
        }
    }
}

void PartyMode_Run(void) {
    RunHold(0u); // 吸引なし
}

void PartyFan_Run(void) {
    RunHold(PARTY_FAN_DUTY_PCT);
}
