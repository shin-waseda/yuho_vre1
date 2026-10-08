#ifndef SIM_CLOCK_H_
#define SIM_CLOCK_H_

// 仮想の時計(記録 2 の案2)。
// ファームウェアのメインの処理が HAL_GetTick() を呼ぶたびに時計を SimClock_SetPollUs() の分だけ進め、
// 1ms の境目をまたいだら、その場で次の順に呼ぶ(実機の割り込みがメインの処理の途中に入るのと同じ形):
//   1. 機体のモデルを 1ms 進める(SimClock_SetPlantStep で渡した関数)
//   2. HAL の tick(HAL_GetTick の値)を 1 進める
//   3. TIM6 の割り込みが動いていれば Sensor_ReadAll → App_ControlTick → Logger_Sample
//   4. 終わりの条件を調べる(SimClock_SetAfterTick で渡した関数)
// 走らせ終えるときは SimClock_Stop() を呼ぶ。SimClock_Run() の呼び出し元へ longjmp で戻る。

#include <stdbool.h>
#include <stdint.h>

typedef void (*SimClockHook)(void);

void SimClock_Reset(void);
void SimClock_SetPollUs(uint32_t us);            // HAL_GetTick 1回で進める時間[us]
void SimClock_SetPlantStep(SimClockHook fn);     // 1ms ごとに機体のモデルを進める関数
void SimClock_SetAfterTick(SimClockHook fn);     // 1ms ごとの最後に呼ぶ関数(記録・終わりの判定)
void SimClock_StartTim6(void);                   // HAL_TIM_Base_Start_IT(&htim6) の代わり

uint64_t SimClock_NowUs(void);
uint32_t SimClock_NowMs(void);

// body() を走らせる。body が戻るか、SimClock_Stop() が呼ばれたら戻る。戻り値は SimClock_Stop の reason(戻ったときは 0)。
int SimClock_Run(void (*body)(void));
void SimClock_Stop(int reason) __attribute__((noreturn));

#endif
