#ifndef INC_FANTEST_H_
#define INC_FANTEST_H_


#include "global.h"
#include "params.h"

// 吸引ファンの試験(一番上の階層の 12 FAN の 1)。モーターは動かさない。
// ボタン → 0%(基準)を 1 秒測る → 30%(fan_test.c の FAN_HOLD_DUTY_PCT)で回し続ける → ボタンで止める、
// を繰り返す。ジャイロ 3 軸・加速度 3 軸・電圧を 1kHz で SD(fan/fan_hold_NNNN.bin)へ流し、
// 1 秒ごとのばらつきを UART とイベントに残す。電源を切るまで戻らない。
// 始めに PROFILE を選ぶ(2026-12-19): 1 HOLD = 2.4V 一定(上のとおり)、2 KICK = 3.2V(40% 相当)を 1 秒 → 2.4V(30% 相当)で保つ
// (ログは fan/fan_kick_NNNN.bin)。
void FanTest_Run(void);

#endif
