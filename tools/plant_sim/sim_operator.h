#ifndef SIM_OPERATOR_H_
#define SIM_OPERATOR_H_

// 機体を操作する人(記録 2 の案3、記録 14)。ファームウェアの UI(mode_ui.c)はそのまま動かし、
// この「人」が右の車輪を手で回す・ボタンを押す・FL のセンサーに手をかざす。
//
// 手順は ';' で区切った文字列:
//   sel N    右の車輪を N 段回して(1段 = MODE_SELECT_PULSES_PER_STEP)、ボタンを押す(メニュー・値を選ぶ)
//   turn N   右の車輪を N 段回す(負なら逆)
//   click    ボタンを押して離す
//   hand     手をかざして離す(SENSOR_START_HOLD_MS より長くかざす)
//   wait MS  MS[ms] 待つ
// 例: 探索(SEARCH_SPIN、直進 600、スラローム 500): "sel 0; sel 4; sel 3; sel 2; hand"
//
// 各操作の前に、ファームウェアが UI で待っている(ボタンを読み続けている)のを確かめてから始める。

#include <stdbool.h>
#include <stdint.h>

// 手順を読む。分からない言葉があれば false
bool Operator_SetScript(const char *script);
// 1ms ごとに呼ぶ
void Operator_Tick(void);
// 手順を全部やり終えた
bool Operator_Done(void);
// 最後の操作を終えた時刻[ms](手順が空なら 0)
uint32_t Operator_DoneAtMs(void);
// ファームウェアが UI で待っている(ボタンを読み続けて ms[ms] 経つ)
bool Operator_UiWaiting(uint32_t ms);

// sim_hw.c が使う
void Operator_NoteButtonPoll(void);   // Button_IsPressed が呼ばれた
bool Operator_Button(void);
bool Operator_Hand(void);
int32_t Operator_WheelPulses(void);   // 右の車輪を手で回した分(エンコーダーのカウンタの向き)

#endif
