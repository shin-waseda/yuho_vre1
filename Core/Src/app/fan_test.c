#include "app/fan_test.h"

#include <math.h>
#include <stdio.h>
#include "interface/timer.h"
#include "interface/button.h"
#include "interface/fan.h"
#include "interface/sound.h"
#include "interface/indicator.h"
#include "app/mode_ui.h"
#include "app/control_loop.h"
#include "app/failsafe.h"
#include "app/logger.h"
#include "app/log_event.h"

// 吸引ファンの試験(一番上の階層の 12 FAN の 1)。デューティを段階的に上げて、1 段ごとに止まったまま測る。
// モーターは回さない(制御は無効のまま。ドライバの STBY も Low のまま)。
//
// 見るもの:
//   電池の電圧の下がり(0% のときからの差) … そのデューティでファンが引いている電流の目安
//   上下の加速度・左右の角速度のばらつき   … 羽根の釣り合い(偏心)と共振の目安
// ファンに回転の検出はないので、回転数そのものは測れない。
//
// 音は PWM の周期を変える(TIM3 を共有。interface/fan.h)ので、回している間は鳴らさない。

#define FAN_TEST_STEP_PCT       10u   // 1 段で上げるデューティ[%]
#define FAN_TEST_SETTLE_MS      500u  // 段を変えてから測り始めるまで(回転が上がる間)
#define FAN_TEST_RECORD_MS      1500u // 1 段で測る長さ
#define FAN_TEST_BASE_MS        1000u // 0%(止まった状態)の基準を測る長さ
#define FAN_TEST_START_DELAY_MS 1500u // ボタンを離してから回し始めるまで(手を羽根から避ける時間)
#define FAN_TEST_SPINDOWN_MS    2000u // 止めてから記録を終えるまで(惰性で回っている間も残す)

// ログの列にするデューティ[%](ISR が読む)
static volatile float s_duty_log = 0.0f;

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

// 1 段で集める値
typedef struct {
    FanStat vbat;
    FanStat acc_z;
    FanStat gyro_x;
    FanStat gyro_y;
} FanSample;

// ---- 中断とフェイルセーフ ----

// フェイルセーフが働いていたら、ファンを止めて記録を SD に保存してから FailSafe_Halt() へ入る(戻らない)。
// 電圧の低下で止まるのはこの試験では起こりうる(高いデューティで電圧が落ちる)
static void CheckFailSafe(void) {
    if (!FailSafe_IsTripped()) return;
    Fan_Stop();
    s_duty_log = 0.0f;
    Logger_Stop();
    Indicator_ClearNumber();
    printf("FAILSAFE: %s (vbat=%.2f V)\r\n", FailSafe_CauseName(FailSafe_GetCause()),
           FailSafe_GetFilteredVoltage());
    ModeUI_SaveLogToSD();
    FailSafe_Halt();
}

// 中断のボタン(チャタリングを除いて押されていたら true)
static bool AbortPressed(void) {
    if (!Button_IsPressed()) return false;
    Timer_DelayMs(20);
    return Button_IsPressed();
}

// 中断した後、ボタンを離すまで待つ(次のボタン待ちが押されたままの中断を拾わないように)
static void WaitButtonRelease(void) {
    while (Button_IsPressed()) {
        CheckFailSafe();
        Timer_DelayMs(10);
    }
    Timer_DelayMs(20);
}

static void SetDuty(uint32_t duty_pct) {
    Fan_SetDuty(duty_pct);
    s_duty_log = (float)duty_pct;
}

// ms 待つ。途中でボタンが押されたら false(中断)
static bool WaitWatching(uint32_t ms) {
    uint32_t t0 = Timer_GetMs();
    while (Timer_GetMs() - t0 < ms) {
        CheckFailSafe();
        if (AbortPressed()) return false;
        Timer_DelayMs(1);
    }
    return true;
}

// ms の間 1kHz で読んで、電圧と振動のばらつきを集める。途中でボタンが押されたら false(中断)
static bool Measure(uint32_t ms, FanSample *out) {
    const ControlDebug *d = App_GetControlDebug();
    StatReset(&out->vbat);
    StatReset(&out->acc_z);
    StatReset(&out->gyro_x);
    StatReset(&out->gyro_y);

    uint32_t t0 = Timer_GetMs();
    while (Timer_GetMs() - t0 < ms) {
        CheckFailSafe();
        if (AbortPressed()) return false;
        StatAdd(&out->vbat, d->vbat);
        StatAdd(&out->acc_z, d->acc_z);
        StatAdd(&out->gyro_x, d->gyro_x_dps);
        StatAdd(&out->gyro_y, d->gyro_y_dps);
        Timer_DelayMs(1);
    }
    return true;
}

// ---- ログ ----

static void SetupLogger(uint32_t steps) {
    const ControlDebug *d = App_GetControlDebug();

    Logger_Init();
    Logger_SetDirName("fan");
    Logger_SetFileName("fan_step");
    Logger_AddField("duty", &s_duty_log);
    Logger_AddField("vbat", &d->vbat);
    Logger_AddField("acc_z", &d->acc_z);
    Logger_AddEventFields(); // 1 段ごとの値は LOG_EV_FAN_STEP / STEP2 に残す
    // 全体(0% の基準 + 段の数 × 1 段 + 惰性で回る間)を間引いて残す。1 段ごとの細かい値は
    // イベントと UART にあるので、列は電圧の形が見える程度でよい
    Logger_SetDuration(FAN_TEST_BASE_MS + steps * (FAN_TEST_SETTLE_MS + FAN_TEST_RECORD_MS) +
                       FAN_TEST_SPINDOWN_MS + 500u);
}

// 1 段の値を UART とイベントに残す。duty = 0 は基準(0% のとき)
static void ReportStep(uint32_t duty, const FanSample *s, float v_base) {
    float v_mean = StatMean(&s->vbat);
    float drop = v_base - v_mean;
    float acc_sd = StatSd(&s->acc_z);
    printf("%3lu%%  vbat %.2f V (min %.2f, drop %.3f)  acc_z %.2f m/s2 (sd %.3f)  "
           "gyro sd x %.2f y %.2f dps\r\n",
           (unsigned long)duty, v_mean, s->vbat.min, drop, StatMean(&s->acc_z), acc_sd,
           StatSd(&s->gyro_x), StatSd(&s->gyro_y));
    Logger_Event(LOG_EV_FAN_STEP, (float)duty, v_mean, s->vbat.min, drop, acc_sd);
    Logger_Event(LOG_EV_FAN_STEP2, (float)duty, StatMean(&s->acc_z), StatSd(&s->gyro_x),
                 StatSd(&s->gyro_y), (float)s->vbat.n);
}

// 0% から上限まで上げて、1 段ごとに測る。中断・打ち切りでも必ずファンを止めて戻る
static void RunSweep(uint32_t steps) {
    FanSample s;
    SetupLogger(steps);
    SetDuty(0u);
    Logger_Start();

    printf("duty  battery / vibration (%u ms each after %u ms settle)\r\n",
           (unsigned)FAN_TEST_RECORD_MS, (unsigned)FAN_TEST_SETTLE_MS);
    bool ok = Measure(FAN_TEST_BASE_MS, &s); // 0% の基準
    float v_base = StatMean(&s.vbat);
    if (ok) ReportStep(0u, &s, v_base);

    uint32_t reached = 0u;
    for (uint32_t i = 1u; ok && i <= steps; i++) {
        uint32_t duty = i * FAN_TEST_STEP_PCT;
        SetDuty(duty);
        Indicator_ShowCount((uint8_t)i); // 今の段を棒グラフで出す
        ok = WaitWatching(FAN_TEST_SETTLE_MS) && Measure(FAN_TEST_RECORD_MS, &s);
        if (!ok) break;
        ReportStep(duty, &s, v_base);
        reached = duty;
    }

    SetDuty(0u);
    Indicator_ClearNumber();
    // 惰性で回っている間も記録する(止まるまでの様子と、電圧が戻る所を残す)。
    // ここは中断のボタンを見ない(すでに止めているので)
    uint32_t t0 = Timer_GetMs();
    while (Timer_GetMs() - t0 < FAN_TEST_SPINDOWN_MS) {
        CheckFailSafe();
        Timer_DelayMs(1);
    }
    Logger_Stop();

    if (ok) {
        printf("sweep done (up to %lu%%)\r\n", (unsigned long)reached);
    } else {
        printf("stopped by button (reached %lu%%)\r\n", (unsigned long)reached);
        WaitButtonRelease();
    }
}

void FanTest_Run(void) {
    static const float kMaxDuty[] = { 30.0f, 40.0f, 50.0f, 60.0f, 70.0f, 80.0f, 90.0f, 100.0f };
    printf("FAN TEST: step the suction fan up by %u%% and measure while standing still "
           "(motors off)\r\n", (unsigned)FAN_TEST_STEP_PCT);
    printf("press the button while it is running to stop the sweep\r\n");

    uint32_t max_duty = (uint32_t)ModeUI_SelectValue("FAN DUTY MAX", "%", kMaxDuty,
                                                     (uint8_t)(sizeof(kMaxDuty) / sizeof(kMaxDuty[0])),
                                                     100.0f);
    uint32_t steps = max_duty / FAN_TEST_STEP_PCT;

    while (1) {
        if (FailSafe_IsTripped()) FailSafe_Halt();
        printf("press button to RUN (0%% -> %lu%%, about %lu s)\r\n", (unsigned long)max_duty,
               (unsigned long)((FAN_TEST_BASE_MS + steps * (FAN_TEST_SETTLE_MS + FAN_TEST_RECORD_MS) +
                                FAN_TEST_SPINDOWN_MS) / 1000u));
        ModeUI_WaitClick();
        Sound_LogStart();
        Sound_Wait(); // 回している間は鳴らさない(音は PWM の周期を変える)
        Timer_DelayMs(FAN_TEST_START_DELAY_MS); // 羽根から手を避ける時間

        RunSweep(steps);

        printf("done: %lu samples x %lu fields\r\n", (unsigned long)Logger_SampleCount(),
               (unsigned long)Logger_FieldCount());
        SdSaveResult saved = ModeUI_SaveLogToSD(); // SDがあれば自動で保存

        printf("press button to DUMP\r\n");
        if (saved == SD_SAVE_FAILED) {
            ModeUI_WaitClickBlinking(IND_LOG_ERROR);
        } else {
            ModeUI_WaitClick();
        }
        Logger_Dump();
    }
}
