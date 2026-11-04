#ifndef SIM_HW_H_
#define SIM_HW_H_

// interface 層の差し替え(記録 2 の案1、案5)。
// ファームウェアの Core/Src/interface/*.c の代わりにこれをリンクする(battery.c だけは実機のものを使う)。

#include <stdbool.h>
#include <stdint.h>
#include "plant.h"
#include "world.h"

extern PlantState g_plant;
extern PlantParams g_plant_params;

// 1ms ごとに呼ぶ(SimClock_SetPlantStep に渡す)。モーターの指令から電圧を作り、機体を 1ms 進める。
void SimHw_PlantTick(void);

// フラッシュ(探索の地図)を置くファイル。NULL ならその実行の間だけのメモリ
void SimHw_SetFlashFile(const char *path);

// 入力(シナリオから)
void SimHw_SetButton(bool pressed);
void SimHw_SetHand(bool on);     // 手かざし(FL のセンサーを大きくする)

// 出力の様子
int16_t SimHw_GetPwmL(void);
int16_t SimHw_GetPwmR(void);
bool SimHw_MotorEnabled(void);
ContactKind SimHw_LastContact(void);   // 直前の 1ms の接触
uint32_t SimHw_CrashCount(void);       // 後ろ以外が壁に当たった ms の数
uint8_t SimHw_GetLedDirect(void);

#endif
