#include "sim_sd.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#ifdef _WIN32
#include <direct.h>
#endif
#include "main.h"
#include "interface/sdcard.h"

#define PC_PATH_MAX 512

static char s_root[PC_PATH_MAX] = "";
static bool s_mounted = false;
// 実機の SD で 1 ブロック(24KB)を書くのにかかった時間は平均 16〜30ms、最大 234ms(development_log.md の PARTY の試験)。
// 既定はその下の端。記録の間隔(探索は 5ms)より短くすると logger.c の競合が出る(docs/plant_sim_design.md 記録 8)。
static uint32_t s_write_ms = 16;

static FILE *s_file = NULL;          // 開いているファイル(1つだけ。実機と同じ)
static bool s_stream_open = false;
static uint32_t s_stream_reserve = 0;
static bool s_stream_busy = false;   // 書き込みを受けて、まだ「送っている」間
static uint32_t s_stream_done_ms = 0;

void SimSd_SetRoot(const char *dir) {
    snprintf(s_root, sizeof(s_root), "%s", (dir != NULL) ? dir : "");
}

void SimSd_SetWriteMs(uint32_t ms) {
    s_write_ms = ms;
}

// SD の中のパス → PC のパス
static void PcPath(char *out, size_t n, const char *sd_path) {
    snprintf(out, n, "%s/%s", s_root, sd_path);
}

static int MakeDir(const char *path) {
#ifdef _WIN32
    return _mkdir(path);
#else
    return mkdir(path, 0777);
#endif
}

// a/b/c のように途中も作る。ドライブ名(C:)と先頭の区切りは作らない(Windows では mkdir("C:") が EEXIST 以外で
// 失敗するので、C:/... や M:\... の絶対パスを渡すと「SD カードなし」になっていた。2026-10-10)
static bool EnsurePcDir(const char *pc_dir) {
    char buf[PC_PATH_MAX];
    snprintf(buf, sizeof(buf), "%s", pc_dir);
    char *start = buf;
    if (((start[0] >= 'A' && start[0] <= 'Z') || (start[0] >= 'a' && start[0] <= 'z')) && start[1] == ':') start += 2;
    while (*start == '/' || *start == '\\') start++;
    if (*start == '\0') return true; // ドライブやルートそのもの
    for (char *p = start + 1; *p != '\0'; p++) {
        if (*p == '/' || *p == '\\') {
            char c = *p;
            *p = '\0';
            if (MakeDir(buf) != 0 && errno != EEXIST) return false;
            *p = c;
        }
    }
    if (MakeDir(buf) != 0 && errno != EEXIST) return false;
    return true;
}

static bool Exists(const char *sd_path) {
    char pc[PC_PATH_MAX];
    PcPath(pc, sizeof(pc), sd_path);
    struct stat st;
    return stat(pc, &st) == 0;
}

bool SDCard_Mount(void) {
    s_mounted = (s_root[0] != '\0') && EnsurePcDir(s_root);
    return s_mounted;
}

bool SDCard_IsMounted(void) {
    return s_mounted;
}

// interface/sdcard.c の NumberUsed と同じ(拡張子が違っても、sent/ にあっても使用済み)
static bool NumberUsed(const char *dir, const char *prefix, uint32_t i) {
    static const char *const kExts[] = { "bin", "csv" };
    char path[SDCARD_PATH_MAX];
    char sent_path[SDCARD_PATH_MAX * 2];
    for (uint32_t e = 0; e < sizeof(kExts) / sizeof(kExts[0]); e++) {
        snprintf(path, sizeof(path), "%s/%s_%04lu.%s", dir, prefix, (unsigned long)i, kExts[e]);
        snprintf(sent_path, sizeof(sent_path), "%s/%s", SDCARD_SENT_DIR, path);
        if (Exists(path) || Exists(sent_path)) return true;
    }
    return false;
}

bool SDCard_OpenNewSequential(const char *dir, const char *prefix, const char *ext,
                              char *path_out, uint32_t path_len) {
    if (!s_mounted || s_file != NULL) return false;
    char pc_dir[PC_PATH_MAX];
    PcPath(pc_dir, sizeof(pc_dir), dir);
    if (!EnsurePcDir(pc_dir)) return false;

    char path[SDCARD_PATH_MAX];
    for (uint32_t i = 1; i <= 9999; i++) {
        if (NumberUsed(dir, prefix, i)) continue;
        snprintf(path, sizeof(path), "%s/%s_%04lu.%s", dir, prefix, (unsigned long)i, ext);
        char pc[PC_PATH_MAX];
        PcPath(pc, sizeof(pc), path);
        s_file = fopen(pc, "w+b");
        if (s_file == NULL) {
            printf("SD(sim): open %s failed\r\n", pc);
            return false;
        }
        if (path_out != NULL && path_len > 0) snprintf(path_out, path_len, "%s", path);
        return true;
    }
    printf("SD(sim): no free number in %s/%s_####.%s\r\n", dir, prefix, ext);
    return false;
}

bool SDCard_Write(const void *data, uint32_t len) {
    if (s_file == NULL) return false;
    return fwrite(data, 1, len, s_file) == len;
}

bool SDCard_OpenRead(const char *path, uint32_t *size_out) {
    if (!s_mounted || s_file != NULL) return false;
    char pc[PC_PATH_MAX];
    PcPath(pc, sizeof(pc), path);
    s_file = fopen(pc, "rb");
    if (s_file == NULL) return false;
    fseek(s_file, 0, SEEK_END);
    long n = ftell(s_file);
    fseek(s_file, 0, SEEK_SET);
    if (size_out != NULL) *size_out = (n > 0) ? (uint32_t)n : 0u;
    return true;
}

bool SDCard_Read(void *buf, uint32_t len, uint32_t *got_out) {
    if (s_file == NULL) return false;
    size_t got = fread(buf, 1, len, s_file);
    if (got_out != NULL) *got_out = (uint32_t)got;
    return !ferror(s_file);
}

bool SDCard_Sync(void) {
    if (s_file == NULL) return false;
    return fflush(s_file) == 0;
}

bool SDCard_Close(void) {
    if (s_file == NULL) return false;
    bool ok = fclose(s_file) == 0;
    s_file = NULL;
    return ok;
}

// ---- 流す方式 ----
// 実機は先に reserve まで伸ばして領域を確保し、閉じるときに final_size へ縮める。
// PC では書いた所までしか伸びないので、確保はせず、上限の確かめだけ同じにする。

bool SDCard_StreamOpen(const char *dir, const char *prefix, const char *ext, uint32_t reserve,
                       char *path_out, uint32_t path_len) {
    if (s_stream_open) return false;
    if (!SDCard_OpenNewSequential(dir, prefix, ext, path_out, path_len)) return false;
    s_stream_open = true;
    s_stream_reserve = reserve;
    s_stream_busy = false;
    return true;
}

bool SDCard_StreamWrite(uint32_t offset, const void *data, uint32_t len) {
    if (!s_stream_open || s_stream_busy) return false;
    if ((offset % 512u) != 0 || (len % 512u) != 0 || len == 0) return false;
    if (offset + len > s_stream_reserve) return false;
    // 実機は DMA で後から送るが、logger.c は送り終わるまでそのバッファに書かないので、ここで書いてしまってよい
    if (fseek(s_file, (long)offset, SEEK_SET) != 0) return false;
    if (fwrite(data, 1, len, s_file) != len) return false;
    s_stream_busy = true;
    s_stream_done_ms = HAL_GetTick() + s_write_ms;
    return true;
}

int SDCard_StreamPoll(void) {
    if (!s_stream_busy) return 0;
    if ((int32_t)(HAL_GetTick() - s_stream_done_ms) < 0) return 1; // まだ送っている(とみなす)
    s_stream_busy = false;
    return 0;
}

bool SDCard_StreamClose(uint32_t final_size) {
    if (!s_stream_open) return false;
    s_stream_busy = false;
    s_stream_open = false;
    if (final_size > s_stream_reserve) final_size = s_stream_reserve;
    bool ok = fflush(s_file) == 0;
    if (ok) ok = ftruncate(fileno(s_file), (off_t)final_size) == 0;
    bool closed = SDCard_Close();
    return ok && closed;
}

void SimSd_Abort(void) {
    s_stream_busy = false;
    s_stream_open = false;
    if (s_file != NULL) SDCard_Close();
}

// ---- 一覧・送信済みへの移動(sd_dump.c などが使う。シミュでは使わないので空を返す) ----
int SDCard_ListCsv(const char *base, int skip, char (*paths)[SDCARD_PATH_MAX], int max) {
    (void)base; (void)skip; (void)paths; (void)max;
    return 0;
}

int SDCard_ListUnsent(char (*paths)[SDCARD_PATH_MAX], int max) {
    (void)paths; (void)max;
    return 0;
}

bool SDCard_MoveToSent(const char *path) {
    (void)path;
    return false;
}
