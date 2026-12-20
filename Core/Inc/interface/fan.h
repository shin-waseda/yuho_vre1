#ifndef INC_FAN_H_
#define INC_FAN_H_


#include "global.h"
#include "params.h"

// 吸引ファン(TIM3 CH1、PB4)。8520 モーターをローサイドの N-MOSFET(Q12)で回す。
// 向きは1つで、デューティ(0〜100%)が大きいほど強く回る。ブレーキはなく、0 にすると空転して止まる。
//
// TIM3 はブザー(CH2)と周期(ARR)を共有している。音を鳴らすと周期が音の高さで変わるので、
// デューティは % で覚えておき、周期が変わったら Fan_ReapplyDuty() で比較値を作り直す
// (interface/sound.c の Sound_Tone から呼んでいる)。回している間に音を鳴らすと、
// ファンの PWM の周波数が 20kHz からその音の高さ(2〜8kHz)へ変わる(デューティは保つ)。
// 音を止めている間は 20kHz(FAN_PWM_PERIOD)に戻る(Sound_Tone が Fan_ResetPeriod() を呼ぶ)。

// TIM3 の既定の周期(yuho.ioc の TIM3 の Period)。84MHz / 4200 = 20kHz
#define FAN_PWM_PERIOD 4199u

// TIM3 CH1 の PWM を始める(デューティ 0 = 止まったまま)。MX_TIM3_Init の後に1回呼ぶ。
void Fan_Init(void);

// デューティを決める[%]。0 で止まる。100 より大きい値は 100 に丸める。
void Fan_SetDuty(uint32_t duty_pct);
uint32_t Fan_GetDuty(void); // [%](0.1% 単位で覚えているものを丸めた値)

// デューティを 0.1% 単位(‰、0〜1000)で決める。ISR からも呼べる(電圧を一定にするとき、app/control_loop が毎 tick 呼ぶ)
void Fan_SetDutyPermille(uint32_t duty_pm);
uint32_t Fan_GetDutyPermille(void);

void Fan_Stop(void); // Fan_SetDuty(0) と同じ

// TIM3 の周期が変わった後に、同じ % になるよう比較値を作り直す(interface/sound.c から呼ぶ)。
void Fan_ReapplyDuty(void);

// TIM3 の周期をファンの 20kHz(FAN_PWM_PERIOD)に戻し、同じ % の比較値を入れる
// (音を止めるときに interface/sound.c から呼ぶ)。
void Fan_ResetPeriod(void);

#endif
