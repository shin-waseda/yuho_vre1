#include "interface/indicator.h"
#include "interface/led.h"

// yuho: 状態のランプは直結の6個、数の表示はシフトレジスタの16個に出す。

void Indicator_SetStatus(IndStatus status) {
    if (status == IND_ALL) {
        LED_SetDirectPattern(LED_DIRECT_ALL);
        return;
    }
    uint8_t leds = 0x00u;
    if (status & IND_WALL_FRONT)     leds |= LED_FRONT_LEFT | LED_FRONT_RIGHT;
    if (status & IND_WALL_LEFT)      leds |= LED_LEFT;
    if (status & IND_WALL_RIGHT)     leds |= LED_RIGHT;
    if (status & IND_LOG_ERROR)      leds |= LED_REAR_LEFT;                               // LED_6
    if (status & IND_HAND)           leds |= LED_FRONT_LEFT;
    if (status & IND_STOPPED)        leds |= LED_REAR_LEFT | LED_REAR_RIGHT;
    if (status & IND_LOW_BATTERY)    leds |= LED_REAR_RIGHT;                              // LED_5
    if (status & IND_FAULT_VELOCITY) leds |= LED_FRONT_RIGHT | LED_LEFT;                  // LED_1,2
    if (status & IND_FAULT_GYRO)     leds |= LED_FRONT_RIGHT | LED_LEFT | LED_FRONT_LEFT; // LED_1〜3
    LED_SetDirectPattern(leds);
}

// 番号n(0 始まり)は LED n+1, n+2 の2個点灯。例: 0番→LED1,2 / 1番→LED2,3
void Indicator_ShowSelect(uint8_t index) {
    LED_SetShiftPattern((uint16_t)(0x3u << index));
}

void Indicator_ShowChoice(uint8_t index) {
    LED_SetShiftPattern((uint16_t)(1u << index));
}

void Indicator_ShowCount(uint8_t n) {
    if (n > LED_SHIFT_COUNT) n = LED_SHIFT_COUNT;
    LED_SetShiftPattern((uint16_t)((1u << n) - 1u));
}

void Indicator_ClearNumber(void) {
    LED_SetShiftPattern(0x0000u);
}
