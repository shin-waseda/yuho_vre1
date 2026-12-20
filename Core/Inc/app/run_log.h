#ifndef INC_RUNLOG_H_
#define INC_RUNLOG_H_


#include "global.h"
#include "params.h"
#include "app/logger.h"
#include "app/log_event.h"

// 走りのログ(全部の値 + イベント)の列を Logger に登録する。探索・最短走行・宴会芸・流す試験で共通。
// 列: time_s、ControlDebug の値(目標・速度・PWM・FF・I 項・向き・ずれ・壁センサー・電圧・6軸など 34 列)、
//     イベントの 6 列(ev, ev_a〜ev_e。番号と中身の意味は app/log_event.h)。合わせて 42 列
//     (上限は LOGGER_MAX_FIELDS。2026-11-29 に along_err・lat_ofs を足して 39 → 41。前の 34 列の記述は古かった。
//     2026-12-12 に並進の FB 全体 fb_s を足して 42、吸引ファンのデューティ fan_duty を足して 43)。
// 記録の間隔は decimation tick に1回。SD へ流すとき(Logger_StreamBegin)に使う想定。
void RunLog_Setup(const char *dir, const char *file, uint32_t decimation);

#endif
