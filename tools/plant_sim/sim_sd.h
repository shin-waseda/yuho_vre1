#ifndef SIM_SD_H_
#define SIM_SD_H_

// SD カードの差し替え(記録 2 の案9)。interface/sdcard.h の関数を、PC のフォルダへの読み書きにする。
// SimSd_SetRoot で決めたフォルダを SD カードの中身とみなす。決めなければ「SD カードなし」(SDCard_Mount が false)。
// ファイルの名前の付け方(dir/prefix_0001.bin、sent/ にある番号も使用済み)は interface/sdcard.c と同じ。

#include <stdint.h>

void SimSd_SetRoot(const char *dir);
// 流す方式の1回の書き込みにかかる時間[ms](SDCard_StreamPoll が「送っている」を返す時間)。既定 16(実機の平均の下の端)。
void SimSd_SetWriteMs(uint32_t ms);
// 開いているファイルを、書いた所までで閉じる(シミュを途中で打ち切ったとき。時計を進めない)
void SimSd_Abort(void);

#endif
