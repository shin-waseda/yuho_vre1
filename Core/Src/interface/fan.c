#include "main.h"
#include "tim.h" // htim3 の宣言
#include "interface/fan.h"

// 吸引ファン(TIM3 CH1、PB4)。周期はブザー(CH2)と共有なので、デューティは覚えておき、
// 比較値は今の周期から毎回作る(interface/fan.h の説明)。
// Fan_ReapplyDuty() は ISR(SysTick の Sound_Tick → Sound_Tone)からも、Fan_SetDutyPermille() は制御の ISR
// (電圧を一定にするとき。app/control_loop)からも呼ばれる。s_duty_pm の読み書きは 32bit1回なので取り合っても壊れず、
// 比較値は s_duty_pm を直してから入れるので、どちらの順で入っても最後に入るのは新しい値の比較値になる。
// 2026-12-12: 電圧を一定にするため、覚えておく単位を % から 0.1%(‰)にした(2.4V ÷ 7.5V で 1% は 0.075V と粗いため)

#define FAN_DUTY_MAX_PM 1000u

static volatile uint32_t s_duty_pm = 0u;

// 今の TIM3 の周期から比較値を作って入れる。100% は周期と同じ値(いつも High)になる
static void ApplyDuty(void) {
    uint32_t period = (uint32_t)__HAL_TIM_GET_AUTORELOAD(&htim3) + 1u; // 周期 ≦ 65536、‰ ≦ 1000 なので溢れない
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, period * s_duty_pm / 1000u);
}

void Fan_Init(void) {
    s_duty_pm = 0u;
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
    Fan_SetDutyPermille((duty_pct > 100u) ? FAN_DUTY_MAX_PM : duty_pct * 10u);
}

uint32_t Fan_GetDuty(void) {
    return (s_duty_pm + 5u) / 10u;
}

void Fan_SetDutyPermille(uint32_t duty_pm) {
    s_duty_pm = (duty_pm > FAN_DUTY_MAX_PM) ? FAN_DUTY_MAX_PM : duty_pm;
    ApplyDuty();
}

uint32_t Fan_GetDutyPermille(void) {
    return s_duty_pm;
}

void Fan_Stop(void) {
    Fan_SetDutyPermille(0u);
}

void Fan_ReapplyDuty(void) {
    ApplyDuty();
}
