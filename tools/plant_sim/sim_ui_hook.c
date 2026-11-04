#include "sim_ui_hook.h"

#include <stdio.h>
#include "app/mode_ui.h"
#include "sim_clock.h"
#include "sim_operator.h"

// mode_ui.c はこれらの関数を *_fw の名前でコンパイルする(build.sh の -D)。ほかのファイルからの呼び出しはここへ来る。
float ModeUI_SelectValueFrom_fw(const char *name, const char *unit, const float *values, uint8_t count, uint8_t start,
                                float def);
bool ModeUI_WaitHandStartOrClick_fw(void);
void ModeUI_WaitHandStart_fw(void);

typedef enum { WAIT_NONE, WAIT_VALUE, WAIT_HAND } WaitKind;

static WaitKind s_kind = WAIT_NONE;
static uint32_t s_since = 0;
static const char *s_name = "";
static const char *s_unit = "";
static const float *s_values = NULL;
static uint8_t s_count = 0;
static uint8_t s_start = 0;

static void Enter(WaitKind k) {
    s_kind = k;
    s_since = SimClock_NowMs();
}

float ModeUI_SelectValueFrom(const char *name, const char *unit, const float *values, uint8_t count, uint8_t start,
                             float def) {
    WaitKind prev = s_kind;
    s_name = name;
    s_unit = unit;
    s_values = values;
    s_count = count;
    s_start = start;
    Enter(WAIT_VALUE);
    float v = ModeUI_SelectValueFrom_fw(name, unit, values, count, start, def);
    s_kind = prev;
    fprintf(stderr, "chose\t%s\t%g\t%s\n", name, v, unit);
    return v;
}

float ModeUI_SelectValue(const char *name, const char *unit, const float *values, uint8_t count, float def) {
    // mode_ui.c の ModeUI_SelectValue と同じ(0 番目から始める)
    return ModeUI_SelectValueFrom(name, unit, values, count, 0u, def);
}

bool ModeUI_WaitHandStartOrClick(void) {
    Enter(WAIT_HAND);
    bool r = ModeUI_WaitHandStartOrClick_fw();
    s_kind = WAIT_NONE;
    return r;
}

void ModeUI_WaitHandStart(void) {
    Enter(WAIT_HAND);
    ModeUI_WaitHandStart_fw();
    s_kind = WAIT_NONE;
}

bool SimUi_ProbeReady(void) {
    uint32_t now = SimClock_NowMs();
    // 最後の操作の直後は、まだ前の選択の中でボタンが離されるのを待っている(ボタンを読み続けている)ので、少し置く
    if (now - Operator_DoneAtMs() < 400u) return false;
    switch (s_kind) {
        case WAIT_VALUE:
            // ショートカットの値で聞かれずに進むこともあるので、本当にボタンを読み続けているのを確かめる
            return now - s_since >= 300u && Operator_UiWaiting(200u);
        case WAIT_HAND:
            return now - s_since >= 300u; // ModeUI_WaitHandStart はボタンを読まない
        default:
            return Operator_UiWaiting(500u); // 一番上のメニューやクリック待ちなど
    }
}

void SimUi_PrintProbe(void) {
    if (s_kind == WAIT_VALUE) {
        fprintf(stderr, "probe\tvalue\t%s\t%s\t%u\t%u\t", s_name, s_unit, (unsigned)s_start, (unsigned)s_count);
        for (uint8_t i = 0; i < s_count; i++) fprintf(stderr, "%s%g", (i > 0) ? "," : "", s_values[i]);
        fprintf(stderr, "\n");
    } else if (s_kind == WAIT_HAND) {
        fprintf(stderr, "probe\thand\n");
    } else {
        fprintf(stderr, "probe\tother\n");
    }
}
