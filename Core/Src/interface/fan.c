#include "main.h"
#include "tim.h" // htim3 の宣言
#include "interface/fan.h"

// 吸引ファン(TIM3 CH1、PB4)。周期はブザー(CH2)と共有なので、デューティは % で覚えておき、
// 比較値は今の周期から毎回作る(interface/fan.h の説明)。
// Fan_ReapplyDuty() は ISR(SysTick の Sound_Tick → Sound_Tone)からも呼ばれる。s_duty_pct の読み書きは
// 32bit1回なので取り合っても壊れず、Fan_SetDuty は % を直してから比較値を入れるので、
// どちらの順で入っても最後に入るのは新しい % の比較値になる。

#define FAN_DUTY_MAX_PCT 100u

static uint32_t s_duty_pct = 0u;

// 今の TIM3 の周期から比較値を作って入れる。100% は周期と同じ値(いつも High)になる
static void ApplyDuty(void) {
    uint32_t period = (uint32_t)__HAL_TIM_GET_AUTORELOAD(&htim3) + 1u; // 周期 ≦ 65536 なので掛けても溢れない
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, period * s_duty_pct / 100u);
}

void Fan_Init(void) {
    s_duty_pct = 0u;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0u);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
}

void Fan_ResetPeriod(void) {
    // 周期を縮めるときは、数えている値が新しい周期より大きいことがある(低い音の後など)。
    // そのままだと 65535 まで数えてから折り返して1回だけ長い周期になるので、0 に戻す
    // (この関数を呼ぶのはブザーを止めるときだけなので、音には関係しない)
    __HAL_TIM_SET_AUTORELOAD(&htim3, FAN_PWM_PERIOD);
    __HAL_TIM_SET_COUNTER(&htim3, 0u);
    ApplyDuty();
}

void Fan_SetDuty(uint32_t duty_pct) {
    s_duty_pct = (duty_pct > FAN_DUTY_MAX_PCT) ? FAN_DUTY_MAX_PCT : duty_pct;
    ApplyDuty();
}

uint32_t Fan_GetDuty(void) {
    return s_duty_pct;
}

void Fan_Stop(void) {
    Fan_SetDuty(0u);
}

void Fan_ReapplyDuty(void) {
    ApplyDuty();
}
