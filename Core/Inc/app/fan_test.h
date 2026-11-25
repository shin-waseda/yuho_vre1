#ifndef INC_FANTEST_H_
#define INC_FANTEST_H_


#include "global.h"
#include "params.h"

// 吸引ファンの試験(一番上の階層の 12 FAN の 1)。モーターは動かさない。
// 上限のデューティを選び、ボタン → 0%(基準)から上限まで 10% ずつ自動で上げ、
// 1 段ごとに電池の電圧(平均・最小・0% からの下がり)と振動(上下の加速度・左右の角速度のばらつき)を
// UART とログに残す → ファンを止めて SD に保存 → ボタン → PCへ送信、を繰り返す。
// 電源を切るまで戻らない。
void FanTest_Run(void);

#endif
