#ifndef INC_LOG_STORE_H_
#define INC_LOG_STORE_H_

#include "global.h"
#include "params.h"

// ログの保存先。app 層(logger など)は sdcard.h ではなくこれを使う。
// yuho は microSD(FatFs、interface/sdcard.h)、宵桜は SPI フラッシュ。
// 失敗しても止めず false を返す(保存先がなくても機体は動かす)。
// 同時に開けるログは1つだけ。メインループから呼ぶこと(ISR からは呼ばない)。

// ログの名前(path_out)の最大長(終端含む)
#define LOG_STORE_PATH_MAX 64

// 使える状態か(yuho: SD をマウントできたか)
bool LogStore_IsReady(void);

// dir/prefix_NNNN.ext を、まだ使っていない番号で新しく作って開く。
// 開いた名前を path_out(NULL可)へ書く。
bool LogStore_OpenNew(const char *dir, const char *prefix, const char *ext,
                      char *path_out, uint32_t path_len);
// 開いたログの終わりに書き足す。
bool LogStore_Write(const void *data, uint32_t len);
// LogStore_OpenNew で開いたログを閉じる。
bool LogStore_Close(void);

// ---- 待たない書き込み(走りながらログを流す用) ----
// LogStore_StreamOpen: 新しく作り、reserve バイトの領域を先に確保する(時間がかかることがある。走る前に呼ぶ)。
// LogStore_StreamWrite: offset から len バイトを書き始めて、すぐ戻る(offset と len は 512 の倍数)。
//   data は書き終わるまで変えないこと(4バイト境界にそろえる)。前の書き込みが終わっていなければ false。
// LogStore_StreamPoll: 進める。0 = 書き終わった(次を書ける)、1 = 書いている、-1 = 失敗。何度呼んでもよい。待たない。
// LogStore_StreamClose: 書き終わるのを待ち(止まっているとき用)、final_size バイトにして閉じる。
// 流している間は、ほかの LogStore の関数を呼ばないこと。
bool LogStore_StreamOpen(const char *dir, const char *prefix, const char *ext, uint32_t reserve,
                         char *path_out, uint32_t path_len);
bool LogStore_StreamWrite(uint32_t offset, const void *data, uint32_t len);
int LogStore_StreamPoll(void);
bool LogStore_StreamClose(uint32_t final_size);

#endif
