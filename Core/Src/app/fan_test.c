#include "app/fan_test.h"

#include <math.h>
#include <stdio.h>
#include "interface/timer.h"
#include "interface/button.h"
#include "interface/fan.h"
#include "interface/sound.h"
#include "interface/indicator.h"
#include "interface/log_store.h"
#include "app/mode_ui.h"
#include "app/control_loop.h"
#include "app/failsafe.h"
#include "app/logger.h"
#include "app/log_event.h"

// 吸引ファンの試験(一番上の階層の 12 FAN の 1)。止まったまま FAN_HOLD_DUTY_PCT で回し続けて、
// ジャイロ・加速度の振動を測る。モーターは回さない(制御は無効のまま。ドライバの STBY も Low のまま)。
// 2026-12-11 に、デューティを 10% ずつ上げる試験(2026-11-25)から作り替えた(前の形は git の履歴にある)。
//
// 流れ: ボタン → 0% の基準を測る → FAN_HOLD_DUTY_PCT で回す → ボタンで止める → 惰性で回る間も残して終わる。
// 生の値は 1kHz(間引かない)で SD へ流し続ける(PC でスペクトルを見る用)。
// 1 秒ごとのばらつき(標準偏差)は UART とイベント(LOG_EV_FAN_STEP / STEP2 / STEP3)に残す。
//
// ジャイロ・加速度は制御の ISR(1kHz)が読んだ値なので、500Hz より速い振動は折り返して低い周波数に見える
// (羽根の回転の速さはファンに検出がなく、まだ分かっていない)。
// 音は PWM の周期を変える(TIM3 を共有。interface/fan.h)ので、回している間は鳴らさない。

// 回し続けるデューティ[%](11-25 のスイープで確かめた上限)。2026-12-12 からは回す印にだけ使い、実際は電圧一定
// (SUCTION_FAN_V 2.4V。デューティは電池に合わせて動く。fan_hold_0015 までは 30% のデューティ固定)
#define FAN_HOLD_DUTY_PCT       30u
#define FAN_TEST_BASE_MS        1000u // 0%(止まった状態)の基準を測る長さ
#define FAN_TEST_SETTLE_MS      500u  // 回し始めてから測り始めるまで(回転が上がる間。この間も生の値は残る)
#define FAN_TEST_WINDOW_MS      1000u // ばらつきを 1 つにまとめる長さ
#define FAN_TEST_START_DELAY_MS 1500u // ボタンを離してから回し始めるまで(手を羽根から避ける時間)
#define FAN_TEST_SPINDOWN_MS    2000u // 止めてから記録を終えるまで(惰性で回っている間も残す)
#define FAN_TEST_REPORT_MS      10000u // SD へ流した量(ブロック・捨てた行)を UART に出す間隔

// KICK(2026-12-19。ユーザーの依頼): 始めに強く回してスカートを下ろし、その後はいつもの 2.4V で保つ
// (30% で回し始めるとスカートが下りないため)。最初は保つ方を 1.6V(20%)にしていたが、同じ日に 2.4V(30%)へ変えた。
// 電圧一定で回す(40% / 30% は 8V のときのデューティにあたる。電池が落ちてもデューティが追いかける)
#define FAN_KICK_V              SUCTION_KICK_V  // 始めの電圧[V](3.2V、40% 相当。最短走行と同じ値)
#define FAN_KICK_MS             SUCTION_KICK_MS // 始めの電圧で回す長さ(1 秒)
#define FAN_KICK_HOLD_V         SUCTION_FAN_V // その後の電圧[V](2.4V、30% 相当。吸引のモデルを合わせた電圧)

// ログの列にするデューティ[%](ISR が読む)
static volatile float s_duty_log = 0.0f;
// KICK を選んだか(FanTest_Run の始めに選ぶ)
static bool s_kick = false;
// SD へ流しているか(SD がなければ流さず、UART とイベントだけ)
static bool s_streaming = false;

// ---- 1 つの値のばらつき ----
// 平均と標準偏差は Welford の式で積む(電圧 8V・加速度 9.8m/s² のような、平均が大きくて
// ばらつきが小さい値では、二乗の和から引く式だと float の桁が足りないため)。
typedef struct {
    float mean;
    float m2; // (値 − 平均)² の和
    float min;
    float max;
    uint32_t n;
} FanStat;

static void StatReset(FanStat *s) {
    s->mean = 0.0f;
    s->m2 = 0.0f;
    s->min = INFINITY;
    s->max = -INFINITY;
    s->n = 0u;
}

static void StatAdd(FanStat *s, float v) {
    s->n++;
    float d = v - s->mean;
    s->mean += d / (float)s->n;
    s->m2 += d * (v - s->mean);
    if (v < s->min) s->min = v;
    if (v > s->max) s->max = v;
}

static float StatMean(const FanStat *s) {
    return (s->n > 0u) ? s->mean : 0.0f;
}

static float StatSd(const FanStat *s) {
    if (s->n < 2u || s->m2 <= 0.0f) return 0.0f;
    return sqrtf(s->m2 / (float)s->n);
}

// 1 つの窓で集める値
typedef struct {
    FanStat vbat;
    FanStat acc_x;
    FanStat acc_y;
    FanStat acc_z;
    FanStat gyro_x;
    FanStat gyro_y;
    FanStat gyro_z;
} FanSample;

// ---- 中断とフェイルセーフ ----

// duty_pct > 0 なら吸引の電圧一定(SUCTION_FAN_V。2026-12-12 から。それまでは duty_pct のデューティ固定)、0 なら止める。
// ログの列 duty とイベントには、回し始めの実際のデューティ[%]を入れる
static void SetVolt(float volt) {
    App_SetFanVoltage(volt);
    s_duty_log = (float)Fan_GetDutyPermille() * 0.1f;
    Logger_Event(LOG_EV_FAN_DUTY, s_duty_log, volt, 0.0f, 0.0f, 0.0f);
}

static void SetDuty(uint32_t duty_pct) {
    SetVolt((duty_pct > 0u) ? SUCTION_FAN_V : 0.0f);
}

// フェイルセーフが働いていたら、ファンを止めて記録を閉じてから FailSafe_Halt() へ入る(戻らない)。
// 回している間に電圧が落ちて止まることはありうる
static void CheckFailSafe(void) {
    if (!FailSafe_IsTripped()) return;
    SetDuty(0u);
    Logger_Event(LOG_EV_FAILSAFE, (float)FailSafe_GetCause(), FailSafe_GetFilteredVoltage(),
                 0.0f, 0.0f, 0.0f);
    Timer_DelayMs(5); // イベントが記録の行に入るのを待つ
    if (s_streaming) {
        Logger_StreamEnd(NULL); // ここまでのログは残す
        s_streaming = false;
    } else {
        Logger_Stop();
    }
    Indicator_ClearNumber();
    printf("FAILSAFE: %s (vbat=%.2f V)\r\n", FailSafe_CauseName(FailSafe_GetCause()),
           FailSafe_GetFilteredVoltage());
    FailSafe_Halt();
}

// 待ちのループで毎回呼ぶもの(フェイルセーフを見る・いっぱいになったブロックを SD へ送る)
static void Poll(void) {
    CheckFailSafe();
    if (s_streaming) Logger_StreamPoll();
}

// 中断のボタン(チャタリングを除いて押されていたら true)
static bool AbortPressed(void) {
    if (!Button_IsPressed()) return false;
    Timer_DelayMs(20);
    return Button_IsPressed();
}

// 止めた後、ボタンを離すまで待つ(次のボタン待ちが押されたままの中断を拾わないように)
static void WaitButtonRelease(void) {
    while (Button_IsPressed()) {
        Poll();
        Timer_DelayMs(10);
    }
    Timer_DelayMs(20);
}

// ms 待つ。途中でボタンが押されたら false(中断)
static bool WaitWatching(uint32_t ms) {
    uint32_t t0 = Timer_GetMs();
    while (Timer_GetMs() - t0 < ms) {
        Poll();
        if (AbortPressed()) return false;
        Timer_DelayMs(1);
    }
    return true;
}

// ms の間 1kHz で読んで、電圧と振動のばらつきを集める。途中でボタンが押されたら false(中断)
static bool Measure(uint32_t ms, FanSample *out) {
    const ControlDebug *d = App_GetControlDebug();
    StatReset(&out->vbat);
    StatReset(&out->acc_x);
    StatReset(&out->acc_y);
    StatReset(&out->acc_z);
    StatReset(&out->gyro_x);
    StatReset(&out->gyro_y);
    StatReset(&out->gyro_z);

    uint32_t t0 = Timer_GetMs();
    while (Timer_GetMs() - t0 < ms) {
        Poll();
        if (AbortPressed()) return false;
        StatAdd(&out->vbat, d->vbat);
        StatAdd(&out->acc_x, d->acc_x);
        StatAdd(&out->acc_y, d->acc_y);
        StatAdd(&out->acc_z, d->acc_z);
        StatAdd(&out->gyro_x, d->gyro_x_dps);
        StatAdd(&out->gyro_y, d->gyro_y_dps);
        StatAdd(&out->gyro_z, d->gyro_z_dps);
        Timer_DelayMs(1);
    }
    return true;
}

// ---- ログ ----

// 振動を見る値だけを、間引かずに残す(1kHz。15列なら 60 KB/s)
static void SetupLogger(void) {
    const ControlDebug *d = App_GetControlDebug();

    Logger_Init();
    Logger_SetDirName("fan");
    Logger_SetFileName(s_kick ? "fan_kick" : "fan_hold");
    Logger_AddField("duty", &s_duty_log);
    Logger_AddField("vbat", &d->vbat);
    Logger_AddField("gyro_x", &d->gyro_x_dps);
    Logger_AddField("gyro_y", &d->gyro_y_dps);
    Logger_AddField("gyro_z", &d->gyro_z_dps);
    Logger_AddField("acc_x", &d->acc_x);
    Logger_AddField("acc_y", &d->acc_y);
    Logger_AddField("acc_z", &d->acc_z);
    Logger_AddEventFields(); // 1 秒ごとのばらつきは LOG_EV_FAN_STEP / STEP2 / STEP3 に残す
    Logger_SetDecimation(1u);
}

static void PrintStreamStats(const char *head, uint32_t elapsed_ms) {
    LoggerStreamStats st;
    Logger_StreamGetStats(&st);
    printf("%s %.0f s: blocks %lu, dropped %lu rows, write avg %lu max %lu ms%s\r\n",
           head, (float)elapsed_ms / 1000.0f, (unsigned long)st.blocks, (unsigned long)st.dropped_rows,
           (unsigned long)st.write_avg_ms, (unsigned long)st.write_max_ms,
           Logger_StreamFailed() ? "  SD FAILED" : "");
}

// 1 つの窓の値を UART とイベントに残す。duty = 0 は基準(0% のとき)
static void ReportWindow(uint32_t duty, const FanSample *s, float v_base) {
    float v_mean = StatMean(&s->vbat);
    float drop = v_base - v_mean;
    printf("%3lu%%  vbat %.2f V (drop %.3f)  gyro sd x %.2f y %.2f z %.3f dps  "
           "acc sd x %.3f y %.3f z %.3f m/s2\r\n",
           (unsigned long)duty, v_mean, drop, StatSd(&s->gyro_x), StatSd(&s->gyro_y),
           StatSd(&s->gyro_z), StatSd(&s->acc_x), StatSd(&s->acc_y), StatSd(&s->acc_z));
    Logger_Event(LOG_EV_FAN_STEP, (float)duty, v_mean, s->vbat.min, drop, StatSd(&s->acc_z));
    Logger_Event(LOG_EV_FAN_STEP2, (float)duty, StatMean(&s->acc_z), StatSd(&s->gyro_x),
                 StatSd(&s->gyro_y), (float)s->vbat.n);
    Logger_Event(LOG_EV_FAN_STEP3, (float)duty, StatMean(&s->gyro_z), StatSd(&s->gyro_z),
                 StatSd(&s->acc_x), StatSd(&s->acc_y));
}

// 0% の基準を測り、FAN_HOLD_DUTY_PCT で回し続ける。ボタンで止める(必ずファンを止めて戻る)
static void RunHold(void) {
    FanSample s;
    SetupLogger();
    char path[LOG_STORE_PATH_MAX];
    s_streaming = Logger_StreamBegin(path, sizeof(path));
    printf("log: %s\r\n", s_streaming ? path : "(no SD, UART only)");
    s_duty_log = 0.0f;
    Logger_Start();
    Logger_Event(LOG_EV_MODE, (float)ModeUI_CurrentMode(), 0.0f, 0.0f, 0.0f, 0.0f);

    uint32_t t0 = Timer_GetMs();
    bool ok = Measure(FAN_TEST_BASE_MS, &s); // 0% の基準
    float v_base = StatMean(&s.vbat);
    if (ok) ReportWindow(0u, &s, v_base);

    uint32_t windows = 0u;
    // 窓のイベントに入れるデューティの印[%](KICK も保つ方は 30)
    uint32_t label = FAN_HOLD_DUTY_PCT;
    if (ok && s_kick) {
        // 始めに強く回してスカートを下ろす(この間の生の値も残る。窓のばらつきはまとめない)
        SetVolt(FAN_KICK_V);
        Indicator_ShowCount(4u);
        printf("fan KICK %.1f V for %lu ms\r\n", FAN_KICK_V, (unsigned long)FAN_KICK_MS);
        ok = WaitWatching(FAN_KICK_MS);
        if (ok) {
            SetVolt(FAN_KICK_HOLD_V);
            Indicator_ShowCount(3u);
            printf("fan HOLD %.1f V. press button to STOP\r\n", FAN_KICK_HOLD_V);
            ok = WaitWatching(FAN_TEST_SETTLE_MS);
        }
    } else if (ok) {
        SetDuty(FAN_HOLD_DUTY_PCT);
        Indicator_ShowCount((uint8_t)(FAN_HOLD_DUTY_PCT / 10u)); // 回している間は棒グラフでデューティを出す
        printf("fan %lu%%. press button to STOP\r\n", (unsigned long)FAN_HOLD_DUTY_PCT);
        ok = WaitWatching(FAN_TEST_SETTLE_MS);
    }
    if (ok) {
        uint32_t last_report = Timer_GetMs();
        while (ok) {
            ok = Measure(FAN_TEST_WINDOW_MS, &s);
            if (!ok) break; // 途中で止めた窓は残さない(長さが揃わないので)
            ReportWindow(label, &s, v_base);
            windows++;
            uint32_t now = Timer_GetMs();
            if (s_streaming && now - last_report >= FAN_TEST_REPORT_MS) {
                last_report = now;
                PrintStreamStats(" ", now - t0);
            }
        }
    }

    SetDuty(0u);
    Logger_Event(LOG_EV_CLICK, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    Indicator_ClearNumber();
    // 惰性で回っている間も記録する(止まるまでの振動の変わり方と、電圧が戻る所を残す)。
    // ここは中断のボタンを見ない(すでに止めているので)
    uint32_t ts = Timer_GetMs();
    while (Timer_GetMs() - ts < FAN_TEST_SPINDOWN_MS) {
        Poll();
        Timer_DelayMs(1);
    }

    if (s_streaming) {
        bool saved = Logger_StreamEnd(NULL);
        s_streaming = false;
        PrintStreamStats(saved ? "stopped, log saved:" : "stopped, log save FAILED:", Timer_GetMs() - t0);
        Indicator_SetStatus(saved ? IND_NONE : IND_LOG_ERROR);
    } else {
        Logger_Stop();
    }
    printf("held %lu%% for %lu windows of %lu ms\r\n", (unsigned long)label,
           (unsigned long)windows, (unsigned long)FAN_TEST_WINDOW_MS);
    WaitButtonRelease();
}

void FanTest_Run(void) {
    printf("FAN TEST: run the suction fan at %u%% while standing still and log the IMU at 1kHz "
           "(motors off)\r\n", (unsigned)FAN_HOLD_DUTY_PCT);
    // 回し方を選ぶ(2026-12-19)。回さずに決めると HOLD(今までどおり 2.4V 一定)。
    // KICK は 3.2V(40% 相当)を 1 秒 → 2.4V(30% 相当)で保つ。ログは fan/fan_kick_NNNN
    static const float kProfiles[] = { 1.0f, 2.0f };
    s_kick = (ModeUI_SelectValue("PROFILE(1 HOLD 2 KICK)", "", kProfiles, 2u, 1.0f) == 2.0f);
    printf("FAN TEST: %s\r\n", s_kick ? "KICK 3.2 V 1 s -> HOLD 2.4 V (log fan_kick)" : "HOLD 2.4 V (log fan_hold)");

    while (1) {
        if (FailSafe_IsTripped()) FailSafe_Halt();
        printf("press button to RUN (0%% for %lu ms, then %lu%% until you press the button)\r\n",
               (unsigned long)FAN_TEST_BASE_MS, (unsigned long)FAN_HOLD_DUTY_PCT);
        ModeUI_WaitClick();
        Sound_LogStart();
        Sound_Wait(); // 回している間は鳴らさない(音は PWM の周期を変える)
        Timer_DelayMs(FAN_TEST_START_DELAY_MS); // 羽根から手を避ける時間

        RunHold();
    }
}
