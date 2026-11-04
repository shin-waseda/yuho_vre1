#ifndef SIM_UI_HOOK_H_
#define SIM_UI_HOOK_H_

// mode_ui.c の値を選ぶ関数と手かざしの待ちを横取りする(記録 17)。
// ファームウェアのソースは変えない。build.sh で mode_ui.c だけを -D で *_fw の名前にしてコンパイルし、
// ここの同じ名前の関数がほかのファイルからの呼び出しを受けて、何を聞いているかを覚えてから本物(*_fw)を呼ぶ。
//
// 下見(plant_sim run --probe): 操作の手順を全部やった後、ファームウェアが次に UI で待ち始めたら、何を待っているかを
// stderr に1行出して止まる。GUI はこれを見て次の値の選び方を出す。
//   probe<TAB>value<TAB>名前<TAB>単位<TAB>始めの番号<TAB>数<TAB>値1,値2,...
//   probe<TAB>hand       手かざし(かクリック)で走り出すのを待っている
//   probe<TAB>other      それ以外(一番上のメニュー、クリック待ちなど)
// 値が決まるたびに  chose<TAB>名前<TAB>値<TAB>単位  も出す。

#include <stdbool.h>

bool SimUi_ProbeReady(void);
void SimUi_PrintProbe(void);

#endif
