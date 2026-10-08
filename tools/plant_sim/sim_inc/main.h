#ifndef __MAIN_H
#define __MAIN_H

// plant_sim 用の main.h。Core/Inc/main.h(CubeMX が作る HAL の宣言)の代わりに読ませる。
// build.sh で -I の先頭にこのディレクトリを置くので、ファームウェアの "main.h" はこちらになる。
// app/ と logic/ が HAL から使っているのは HAL_GetTick と HAL_Delay だけ(2026-10-09 に grep で確認)。

#include <stdio.h>
#include "global.h"

// 仮想の時計(sim_clock.c)。呼ぶたびに時計が進み、1ms の境目で割り込みの処理が走る。
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);

void Error_Handler(void);

// CMSIS の割り込みの許可・禁止(logger.c の Logger_Event が使う)。
// シミュでは割り込みが HAL_GetTick / HAL_Delay の中でしか入らないので、禁止の間に入ることはない。何もしない。
static inline uint32_t __get_PRIMASK(void) { return 0u; }
static inline void __set_PRIMASK(uint32_t primask) { (void)primask; }
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}

#endif
