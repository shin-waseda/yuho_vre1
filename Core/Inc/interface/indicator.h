#ifndef INC_INDICATOR_H_
#define INC_INDICATOR_H_

#include "global.h"
#include "params.h"

// LED での表示を，何を知らせるか(意味)で呼ぶ。app 層は led.h ではなくこれを使う。
// どの LED をどう光らせるかは機体ごとの interface/indicator.c が決める(LED の数が機体で違うため)。
// 表示は「状態のランプ」と「数の表示」の2つで、別々に変えられる(yuho は直結の6個とシフトレジスタの16個)。

// ---- 状態のランプ(| で組み合わせる) ----
typedef uint16_t IndStatus;
#define IND_NONE           ((IndStatus)0u)
#define IND_WALL_FRONT     ((IndStatus)(1u << 0)) // 前に壁が見えた
#define IND_WALL_LEFT      ((IndStatus)(1u << 1)) // 左に壁が見えた
#define IND_WALL_RIGHT     ((IndStatus)(1u << 2)) // 右に壁が見えた
#define IND_LOG_ERROR      ((IndStatus)(1u << 3)) // ログの保存に失敗した
#define IND_HAND           ((IndStatus)(1u << 4)) // 手かざしを見つけた(離すのを待っている)
#define IND_STOPPED        ((IndStatus)(1u << 5)) // 止まった(置き直しを待っている)
#define IND_LOW_BATTERY    ((IndStatus)(1u << 6)) // フェイルセーフ: 電池の電圧が下がった
#define IND_FAULT_VELOCITY ((IndStatus)(1u << 7)) // フェイルセーフ: 速さが目標から離れた
#define IND_FAULT_GYRO     ((IndStatus)(1u << 8)) // フェイルセーフ: 角速度が目標から離れた
#define IND_ALL            ((IndStatus)0xFFFFu)   // 全部点ける(保存できた合図・目立たせたいとき)

// 状態のランプをまとめて書き込む(含まれないものは消える)。
void Indicator_SetStatus(IndStatus status);

// ---- 数の表示 ----
// メニューで今選んでいる項目(0 始まり)。index は INDICATOR_SELECT_MAX(params.h)未満。
void Indicator_ShowSelect(uint8_t index);
// 少ない選択肢の中の番号(0 始まり)。
void Indicator_ShowChoice(uint8_t index);
// n を棒グラフで出す(0 なら全部消える。出せる数を超えたら一番上で止める)。
void Indicator_ShowCount(uint8_t n);
// 数の表示を消す。
void Indicator_ClearNumber(void);

#endif
