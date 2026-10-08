#include "sim_clock.h"

#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include "main.h"
#include "interface/sensor.h"
#include "app/control_loop.h"
#include "app/logger.h"

static uint64_t s_now_us = 0;   // 仮想の時刻[us]
static uint32_t s_tick_ms = 0;  // HAL の tick(実機の uwTick)
static uint32_t s_poll_us = 10; // HAL_GetTick 1回で進める時間(メインの処理の1周の時間の目安。実機の値は未確認)
static bool s_tim6_on = false;
static bool s_in_tick = false;  // 1ms の処理の途中(割り込みの中から HAL_GetTick が呼ばれても時計を進めない)
static SimClockHook s_plant_step = NULL;
static SimClockHook s_after_tick = NULL;
static jmp_buf s_exit;
static bool s_running = false;

void SimClock_Reset(void) {
    s_now_us = 0;
    s_tick_ms = 0;
    s_tim6_on = false;
    s_in_tick = false;
}

void SimClock_SetPollUs(uint32_t us) {
    s_poll_us = (us == 0) ? 1 : us;
}

void SimClock_SetPlantStep(SimClockHook fn) {
    s_plant_step = fn;
}

void SimClock_SetAfterTick(SimClockHook fn) {
    s_after_tick = fn;
}

void SimClock_StartTim6(void) {
    s_tim6_on = true;
}

uint64_t SimClock_NowUs(void) {
    return s_now_us;
}

uint32_t SimClock_NowMs(void) {
    return s_tick_ms;
}

static void OneTick(void) {
    s_in_tick = true;
    if (s_plant_step != NULL) s_plant_step();
    s_tick_ms++;
    if (s_tim6_on) {
        // interface/timer.c の HAL_TIM_PeriodElapsedCallback と同じ順
        Sensor_ReadAll();
        App_ControlTick();
        Logger_Sample();
    }
    if (s_after_tick != NULL) s_after_tick();
    s_in_tick = false;
}

// 時計を t_us まで進める。途中の 1ms の境目ごとに OneTick を呼ぶ。
static void AdvanceTo(uint64_t t_us) {
    while (1) {
        uint64_t next = ((uint64_t)s_tick_ms + 1u) * 1000u;
        if (next > t_us) break;
        s_now_us = next;
        OneTick();
    }
    s_now_us = t_us;
}

uint32_t HAL_GetTick(void) {
    if (!s_in_tick) AdvanceTo(s_now_us + s_poll_us);
    return s_tick_ms;
}

// STM32 の HAL と同じく、1 足した時間を待つ(HAL_Delay(1) は 1〜2ms 待つ)。
// 待っている間はメインに何もないので、1回ずつ次の 1ms の境目まで飛ばす(結果は細かく回すのと同じ)。
void HAL_Delay(uint32_t ms) {
    uint32_t t0 = HAL_GetTick();
    uint32_t wait = ms;
    if (wait < 0xFFFFFFFFu) wait++;
    while (HAL_GetTick() - t0 < wait) {
        if (!s_in_tick) AdvanceTo(((uint64_t)s_tick_ms + 1u) * 1000u);
    }
}

void Error_Handler(void) {
    fprintf(stderr, "Error_Handler called\n");
    SimClock_Stop(-1);
}

int SimClock_Run(void (*body)(void)) {
    s_running = true;
    int r = setjmp(s_exit);
    if (r == 0) {
        body();
    }
    s_running = false;
    return r;
}

void SimClock_Stop(int reason) {
    if (!s_running) {
        fprintf(stderr, "SimClock_Stop(%d) outside SimClock_Run\n", reason);
        exit(1);
    }
    if (reason == 0) reason = 1;
    longjmp(s_exit, reason);
}
