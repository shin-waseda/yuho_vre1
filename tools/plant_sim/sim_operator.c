#include "sim_operator.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "params.h"
#include "sim_clock.h"

typedef enum { OP_TURN, OP_CLICK, OP_HAND, OP_WAIT } OpKind;

typedef struct {
    OpKind kind;
    int32_t arg;
} Op;

#define OP_MAX 64
static Op s_ops[OP_MAX];
static int s_op_count = 0;
static int s_op_index = 0;

// 今の操作の進み具合
static bool s_started = false;
static uint32_t s_t0 = 0;
static bool s_button = false;
static bool s_hand = false;
static double s_wheel = 0.0;      // 手で回したパルス(小数も持つ)
static double s_wheel_from = 0.0; // 今の turn を始めたときの値

// UI で待っているかを見る: Button_IsPressed が呼ばれた最後の時刻と、続けて呼ばれ始めた時刻
static uint32_t s_last_poll = 0;
static uint32_t s_poll_since = 0;
static bool s_polled = false;
static uint32_t s_released_at = 0; // 最後にボタンを離した時刻
static uint32_t s_done_at = 0;     // 最後の操作を終えた時刻

// 1段を回す時間と、段の間の休み[ms]
#define TURN_STEP_MS   100u
#define TURN_PAUSE_MS  50u
#define TURN_SETTLE_MS 100u
#define CLICK_MS       100u
#define HAND_MS        300u
// 前の操作の後、ボタンを離してから次の操作を始めるまで(SelectIndex が新しく数え始めるのを待つ)
#define READY_AFTER_RELEASE_MS 300u
#define READY_POLL_MS          200u

static bool Add(OpKind k, int32_t a) {
    if (s_op_count >= OP_MAX) return false;
    s_ops[s_op_count++] = (Op){ k, a };
    return true;
}

bool Operator_SetScript(const char *script) {
    s_op_count = 0;
    s_op_index = 0;
    s_started = false;
    char buf[1024];
    snprintf(buf, sizeof(buf), "%s", script);
    for (char *tok = strtok(buf, ";"); tok != NULL; tok = strtok(NULL, ";")) {
        while (isspace((unsigned char)*tok)) tok++;
        if (*tok == '\0') continue;
        char word[16] = "";
        int32_t arg = 0;
        int n = sscanf(tok, "%15s %d", word, &arg);
        bool ok;
        if (strcmp(word, "sel") == 0 && n == 2) ok = Add(OP_TURN, arg) && Add(OP_CLICK, 0);
        else if (strcmp(word, "turn") == 0 && n == 2) ok = Add(OP_TURN, arg);
        else if (strcmp(word, "click") == 0) ok = Add(OP_CLICK, 0);
        else if (strcmp(word, "hand") == 0) ok = Add(OP_HAND, 0);
        else if (strcmp(word, "wait") == 0 && n == 2) ok = Add(OP_WAIT, arg);
        else ok = false;
        if (!ok) {
            fprintf(stderr, "operator: cannot read '%s'\n", tok);
            return false;
        }
    }
    return true;
}

bool Operator_Done(void) {
    return s_op_index >= s_op_count;
}

uint32_t Operator_DoneAtMs(void) {
    return s_done_at;
}

void Operator_NoteButtonPoll(void) {
    uint32_t now = SimClock_NowMs();
    if (!s_polled || now - s_last_poll > 50u) s_poll_since = now; // 50ms 以上あいたら、続けて読んでいないとみなす
    s_last_poll = now;
    s_polled = true;
}

bool Operator_UiWaiting(uint32_t ms) {
    uint32_t now = SimClock_NowMs();
    return s_polled && now - s_last_poll <= 30u && now - s_poll_since >= ms;
}

bool Operator_Button(void) { return s_button; }
bool Operator_Hand(void) { return s_hand; }
int32_t Operator_WheelPulses(void) { return (int32_t)s_wheel; }

// 次の操作を始めてよいか
static bool Ready(const Op *op) {
    uint32_t now = SimClock_NowMs();
    if (now - s_released_at < READY_AFTER_RELEASE_MS) return false;
    if (op->kind == OP_WAIT) return true;
    return Operator_UiWaiting(READY_POLL_MS);
}

void Operator_Tick(void) {
    if (Operator_Done()) return;
    const Op *op = &s_ops[s_op_index];
    uint32_t now = SimClock_NowMs();
    if (!s_started) {
        if (!Ready(op)) return;
        s_started = true;
        s_t0 = now;
        s_wheel_from = s_wheel;
    }
    uint32_t el = now - s_t0;
    bool finished = false;
    switch (op->kind) {
        case OP_TURN: {
            // 1段ずつ回して休む。最後の段は 0.3 段だけ多く回す(1段のパルス数は整数でないので、ちょうど N 段では
            // 届かないことがある。人は表示が変わるまで回す。次に選ぶときは SelectIndex が数え直すので残っても困らない)。
            // 回し終えたら TURN_SETTLE_MS 置いてから次へ(UI が最後の回転を読む前にボタンを押さないように)
            int32_t steps = abs(op->arg);
            double dir = (op->arg >= 0) ? 1.0 : -1.0;
            uint32_t per = TURN_STEP_MS + TURN_PAUSE_MS;
            uint32_t k = el / per, in = el % per;
            double done_steps;
            if ((int32_t)k >= steps) {
                done_steps = (steps > 0) ? steps + 0.3 : 0.0;
                finished = el >= (uint32_t)steps * per + TURN_SETTLE_MS;
            } else {
                double frac = (in < TURN_STEP_MS) ? (double)in / TURN_STEP_MS : 1.0;
                if ((int32_t)k == steps - 1) frac *= 1.3;
                done_steps = (double)k + frac;
            }
            s_wheel = s_wheel_from + dir * done_steps * MODE_SELECT_PULSES_PER_STEP;
            break;
        }
        case OP_CLICK:
            s_button = el < CLICK_MS;
            if (!s_button) {
                s_released_at = s_t0 + CLICK_MS;
                finished = true;
            }
            break;
        case OP_HAND:
            s_hand = el < HAND_MS;
            if (!s_hand) {
                s_released_at = s_t0 + HAND_MS;
                finished = true;
            }
            break;
        case OP_WAIT:
            finished = el >= (uint32_t)op->arg;
            break;
    }
    if (finished) {
        static const char *const kNames[] = { "turn", "click", "hand", "wait" };
        fprintf(stderr, "operator: %u ms  %s %d\n", (unsigned)now, kNames[op->kind], (int)op->arg);
        s_op_index++;
        s_started = false;
        s_done_at = now;
    }
}
