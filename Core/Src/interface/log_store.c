#include "interface/log_store.h"
#include "interface/sdcard.h"

// yuho: ログは microSD に置く(interface/sdcard.c にそのまま渡す)。

_Static_assert(LOG_STORE_PATH_MAX == SDCARD_PATH_MAX, "LOG_STORE_PATH_MAX must match SDCARD_PATH_MAX");

bool LogStore_IsReady(void) {
    return SDCard_IsMounted();
}

bool LogStore_OpenNew(const char *dir, const char *prefix, const char *ext,
                      char *path_out, uint32_t path_len) {
    return SDCard_OpenNewSequential(dir, prefix, ext, path_out, path_len);
}

bool LogStore_Write(const void *data, uint32_t len) {
    return SDCard_Write(data, len);
}

bool LogStore_Close(void) {
    return SDCard_Close();
}

bool LogStore_StreamOpen(const char *dir, const char *prefix, const char *ext, uint32_t reserve,
                         char *path_out, uint32_t path_len) {
    return SDCard_StreamOpen(dir, prefix, ext, reserve, path_out, path_len);
}

bool LogStore_StreamWrite(uint32_t offset, const void *data, uint32_t len) {
    return SDCard_StreamWrite(offset, data, len);
}

int LogStore_StreamPoll(void) {
    return SDCard_StreamPoll();
}

bool LogStore_StreamClose(uint32_t final_size) {
    return SDCard_StreamClose(final_size);
}
