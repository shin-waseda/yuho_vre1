#include "app/mode_ui.h"

#include <math.h>
#include <stdio.h>
#include "interface/timer.h"
#include "interface/encoder.h"
#include "interface/button.h"
#include "app/test_mode.h"
#include "app/vel_pid_test.h"
#include "app/led_test.h"
#include "app/straight_test.h"
#include "app/sd_dump.h"
#include "app/pivot_test.h"
#include "app/party_mode.h"
#include "app/sensor_log.h"
#include "app/search_run.h"
#include "app/slalom_test.h"
#include "app/stream_test.h"
#include "app/sensor_spin.h"
#include "app/gyro_scale_test.h"
#include "app/front_wall_test.h"
#include "app/slip_turn_test.h"
#include "app/lat_ruler_test.h"
#include "app/fan_test.h"
#include "app/fan_ff_run.h"
#include "app/fan_accel.h"
#include "app/failsafe.h"
#include "app/control_loop.h"
#include "app/logger.h"
#include "interface/log_store.h"
#include "interface/sound.h"

static const char *ModeName(RobotMode mode) {
    switch (mode) {
        case MODE_SENSOR:        return "SENSOR";
        case MODE_SENSOR_LOG:    return "SENSOR_LOG";
        case MODE_VEL_PID:       return "VEL_PID";
        case MODE_STRAIGHT_TEST: return "STRAIGHT";
        case MODE_PIVOT_TEST:    return "PIVOT";
        case MODE_SLALOM_TEST:   return "SLALOM";
        case MODE_LED_TEST:      return "LED_TEST";
        case MODE_PARTY:         return "PARTY";
        case MODE_SEARCH:        return "SEARCH";
        case MODE_SEARCH_ADACHI: return "SEARCH_ADACHI";
        case MODE_FAST_RUN:      return "FAST_RUN";
        case MODE_SD_DUMP:       return "SD_DUMP";
        case MODE_SD_DUMP_ALL:   return "SD_DUMP_ALL";
        case MODE_STREAM_TEST:   return "STREAM_TEST";
        case MODE_LONG_LOG:      return "LONG_LOG";
        case MODE_SLALOM_SWEEP:  return "SLALOM_SWEEP";
        case MODE_STRAIGHT_SWEEP: return "STRAIGHT_SWEEP";
        case MODE_FAST_SWEEP:    return "FAST_SWEEP";
        case MODE_SENSOR_SPIN:   return "SENSOR_SPIN";
        case MODE_SEARCH_SPIN:   return "SEARCH_SPIN";
        case MODE_FAST_BANDS:    return "FAST_BANDS";
        case MODE_RUN_TEST:      return "TEST";
        case MODE_AUTONOMOUS:    return "AUTO";
        case MODE_CAMERA_LED:    return "CAMERA_LED";
        case MODE_GYRO_SCALE_TEST: return "GYRO_SCALE";
        case MODE_FRONT_WALL_TEST: return "FRONT_WALL";
        case MODE_SLIP_TURN_TEST: return "SLIP";
        case MODE_DIAG_TEST:     return "DIAG";
        case MODE_PLAN_BENCH:    return "PLAN";
        case MODE_FAST_TEST:     return "FAST_TEST";
        case MODE_LAT_RULER_TEST: return "LAT_RULER";
        case MODE_FAN_TEST:      return "FAN";
        case MODE_PARTY_FAN:     return "PARTY_FAN";
        case MODE_FAN_FF_RUN:    return "FAN_FF_RUN";
        case MODE_FAN_ACCEL:     return "FAN_ACCEL";
        case MODE_CIRCUIT:       return "CIRCUIT";
        default:               return "UNKNOWN";
    }
}

// ---- メニューの階層 ----
// 一番上の階層の各項目が、その中のモードの一覧を持つ。並び順がエンコーダで送る順になる。
static const RobotMode s_test_modes[] = {
    MODE_SENSOR, MODE_SENSOR_LOG, MODE_VEL_PID, MODE_STRAIGHT_TEST, MODE_PIVOT_TEST, MODE_SLALOM_TEST, MODE_LED_TEST, MODE_PARTY,
    MODE_LONG_LOG, MODE_SLALOM_SWEEP, MODE_STRAIGHT_SWEEP, MODE_SENSOR_SPIN, MODE_CAMERA_LED, MODE_GYRO_SCALE_TEST,
    MODE_FRONT_WALL_TEST, // シフトレジスタの LED で出せる上限(15)。SLIP は RUN の TEST に入れた
};
static const RobotMode s_run_modes[] = {
    // SEARCH は地図・行き先・アルゴリズムなどを中で選ぶ(SearchMenu_Run)。ログ取りの走行は TEST の中で選ぶ(RunTest_Run)
    // 5 FAST_TEST は今回の試験の枠(params.h の FAST_TEST_* で走るだけ。選ぶものはない)。
    // 2026-11-07 に最短走行の制御全部乗せ(FAST_ALL)として足し、2026-11-30 に試験の枠へ作り替えた(番号はそのまま)
    // 6 CIRCUIT は支部サーキット(迷路の外周を時計回りに周回する。2026-12-20。前からの番号を変えないよう最後に足した)
    MODE_SEARCH, MODE_FAST_RUN, MODE_RUN_TEST, MODE_AUTONOMOUS, MODE_FAST_TEST, MODE_CIRCUIT,
};
static const RobotMode s_sd_modes[] = {
    MODE_SD_DUMP, MODE_SD_DUMP_ALL, MODE_STREAM_TEST,
};
// ログ取りのモードへのショートカット(一番上の階層で選ぶとすぐ決まる。TEST / RUN の中にも残してある)。
// preset があれば、そのモードで値を選ぶ所(ModeUI_SelectValue)を、選ぶ順に preset の値で埋めて飛ばす(値は params.h の SHORTCUT_*)
static const RobotMode s_long_log_mode[] = { MODE_LONG_LOG };
static const RobotMode s_slalom_sweep_mode[] = { MODE_SLALOM_SWEEP };
static const RobotMode s_straight_sweep_mode[] = { MODE_STRAIGHT_SWEEP };
static const RobotMode s_fast_sweep_mode[] = { MODE_FAST_SWEEP };
static const RobotMode s_sensor_spin_mode[] = { MODE_SENSOR_SPIN };
// 吸引(TEST の一覧は上限(15)なので、一番上の階層に置いた。2026-11-25)。
// 1 FAN: 30% で回し続けて振動を測る試験(2026-12-11 までは、デューティを上げていく試験)、2 PARTY_FAN: 宴会芸を吸引ありで、
// 3 FAN_FF_RUN: 6 区画を吸引なし・ありで交互に走り、並進の FB が足した電圧を測る(2026-12-12)、
// 4 FAN_ACCEL: 吸引ありで並進を FF だけにして、加速 10 m/s² 固定・減速 5〜10 m/s² のどこからすべるかを見る(2026-12-12)
static const RobotMode s_fan_modes[] = { MODE_FAN_TEST, MODE_PARTY_FAN, MODE_FAN_FF_RUN, MODE_FAN_ACCEL };
static const float s_preset_straight_v[] = SHORTCUT_STRAIGHT_V;
static const float s_preset_straight_acc[] = SHORTCUT_STRAIGHT_ACC;
static const float s_preset_slalom_low[] = SHORTCUT_SLALOM_LOW;
static const float s_preset_slalom_high[] = SHORTCUT_SLALOM_HIGH;
static const float s_preset_long_log[] = SHORTCUT_LONG_LOG;
static const float s_preset_straight_long[] = SHORTCUT_STRAIGHT_LONG;

typedef struct {
    const char *name;
    const RobotMode *modes;
    uint8_t count;
    const float *preset;  // NULL なら値を選ぶ
    uint8_t preset_count;
} ModeMenu;

#define MENU_COUNT_OF(a) ((uint8_t)(sizeof(a) / sizeof((a)[0])))

static const ModeMenu s_menus[] = {
    { "RUN",  s_run_modes,  MENU_COUNT_OF(s_run_modes),  NULL, 0u },
    { "TEST", s_test_modes, MENU_COUNT_OF(s_test_modes), NULL, 0u },
    { "SD",   s_sd_modes,   MENU_COUNT_OF(s_sd_modes),   NULL, 0u },
    { "STRAIGHT_SWEEP(v)",   s_straight_sweep_mode, 1u, s_preset_straight_v,   MENU_COUNT_OF(s_preset_straight_v) },
    { "STRAIGHT_SWEEP(acc)", s_straight_sweep_mode, 1u, s_preset_straight_acc, MENU_COUNT_OF(s_preset_straight_acc) },
    { "SLALOM_SWEEP(low)",   s_slalom_sweep_mode,   1u, s_preset_slalom_low,   MENU_COUNT_OF(s_preset_slalom_low) },
    { "SLALOM_SWEEP(high)",  s_slalom_sweep_mode,   1u, s_preset_slalom_high,  MENU_COUNT_OF(s_preset_slalom_high) },
    { "FAST_SWEEP",          s_fast_sweep_mode,     1u, NULL, 0u }, // 範囲は解析の後で決めるので選ぶ
    { "LONG_LOG",            s_long_log_mode,       1u, s_preset_long_log,     MENU_COUNT_OF(s_preset_long_log) },
    { "SENSOR_SPIN",         s_sensor_spin_mode,    1u, NULL, 0u }, // 値を選ぶ所はない
    // 長い通路で 2000〜3000mm/s(2026-11-17。前からの番号を変えないよう最後に足した)
    { "STRAIGHT_SWEEP(long)", s_straight_sweep_mode, 1u, s_preset_straight_long, MENU_COUNT_OF(s_preset_straight_long) },
    // 吸引(2026-11-25。前からの番号を変えないよう最後に足した)。中で 1 FAN(試験)/ 2 PARTY_FAN(宴会芸)を選ぶ
    { "FAN",                  s_fan_modes,           MENU_COUNT_OF(s_fan_modes), NULL, 0u },
};

// 選んだショートカットの値と、次に使う番号
static const float *s_preset = NULL;
static uint8_t s_preset_count = 0u;
static uint8_t s_preset_next = 0u;
#define MENU_TOP_COUNT MENU_COUNT_OF(s_menus)

static void WaitButtonRelease(void) {
    while (Button_IsPressed()) {
        Timer_DelayMs(10);
    }
    Timer_DelayMs(20); // 離した直後のチャタリングを読まない
}

#define SD_SAVE_OK_LIGHT_MS   500 // 保存できたときに全部点灯する時間
#define ERROR_BLINK_HALF_MS   50  // エラーの点滅の半周期(0.1秒周期)

SdSaveResult ModeUI_SaveLogToSD(void) {
    if (!LogStore_IsReady()) {
        printf("SD: not mounted, skip saving\r\n");
        return SD_SAVE_SKIPPED;
    }
    char path[64];
    if (!Logger_SaveFile(path, sizeof(path))) {
        printf("SD: save failed\r\n");
        Sound_Error();
        return SD_SAVE_FAILED;
    }
    printf("SD: saved %s\r\n", path);
    Sound_LogSaved();
    Indicator_SetStatus(IND_ALL);
    Timer_DelayMs(SD_SAVE_OK_LIGHT_MS);
    Indicator_SetStatus(IND_NONE);
    return SD_SAVE_OK;
}

// ボタンが押されたら(チャタリングを除いて)true
static bool ButtonClicked(void) {
    if (!Button_IsPressed()) return false;
    Timer_DelayMs(20);
    return Button_IsPressed();
}

void ModeUI_WaitClick(void) {
    while (1) {
        if (FailSafe_IsTripped()) FailSafe_Halt();
        if (ButtonClicked()) break;
        Timer_DelayMs(10);
    }
    WaitButtonRelease();
}

void ModeUI_WaitClickBlinking(IndStatus leds) {
    bool on = false;
    uint32_t last_toggle = Timer_GetMs() - ERROR_BLINK_HALF_MS; // すぐ1回目を点ける
    while (1) {
        if (FailSafe_IsTripped()) FailSafe_Halt(); // フェイルセーフの表示に切り替わる
        if (ButtonClicked()) break;
        if (Timer_GetMs() - last_toggle >= ERROR_BLINK_HALF_MS) {
            last_toggle += ERROR_BLINK_HALF_MS;
            on = !on;
            Indicator_SetStatus(on ? leds : IND_NONE);
        }
        Timer_DelayMs(1);
    }
    Indicator_SetStatus(IND_NONE);
    WaitButtonRelease();
}

bool ModeUI_WaitHandStartOrClick(void) {
    uint32_t above_since = Timer_GetMs();
    while (1) {
        if (FailSafe_IsTripped()) FailSafe_Halt();
        if (ButtonClicked()) {
            WaitButtonRelease();
            return true;
        }
        if (ad_fl <= SENSOR_START_THRESHOLD) {
            above_since = Timer_GetMs();
        } else if (Timer_GetMs() - above_since >= SENSOR_START_HOLD_MS) {
            break;
        }
        Timer_DelayMs(1);
    }
    // 手をかざした: 離すまで待つ(ModeUI_WaitHandStart と同じ)
    printf("hand detected (FL:%u)\r\n", ad_fl);
    Indicator_SetStatus(IND_HAND);
    while (ad_fl > SENSOR_START_THRESHOLD) {
        if (FailSafe_IsTripped()) FailSafe_Halt();
        Timer_DelayMs(1);
    }
    Indicator_SetStatus(IND_NONE);
    return false;
}

void ModeUI_WaitHandStart(void) {
    // かざす: 左前のセンサーがしきい値を続けて超えるまで待つ
    uint32_t above_since = Timer_GetMs();
    while (1) {
        if (FailSafe_IsTripped()) FailSafe_Halt();
        if (ad_fl <= SENSOR_START_THRESHOLD) {
            above_since = Timer_GetMs();
        } else if (Timer_GetMs() - above_since >= SENSOR_START_HOLD_MS) {
            break;
        }
        Timer_DelayMs(1);
    }
    printf("hand detected (FL:%u)\r\n", ad_fl); // しきい値を見直すときの目安
    Indicator_SetStatus(IND_HAND);

    // 離す: しきい値を下回るまで待つ
    while (ad_fl > SENSOR_START_THRESHOLD) {
        if (FailSafe_IsTripped()) FailSafe_Halt();
        Timer_DelayMs(1);
    }
    Indicator_SetStatus(IND_NONE);
}

// 項目の数は、Indicator_ShowSelect で出せる数(INDICATOR_SELECT_MAX、params.h)までにする。
#define SELECT_MAX_ITEMS INDICATOR_SELECT_MAX
_Static_assert(MENU_COUNT_OF(s_menus) <= SELECT_MAX_ITEMS, "too many top menus for shift LED display");
_Static_assert(MENU_COUNT_OF(s_test_modes) <= SELECT_MAX_ITEMS, "too many TEST modes for shift LED display");
_Static_assert(MENU_COUNT_OF(s_sd_modes) <= SELECT_MAX_ITEMS, "too many SD modes for shift LED display");
_Static_assert(MENU_COUNT_OF(s_run_modes) <= SELECT_MAX_ITEMS, "too many RUN modes for shift LED display");

// 今選んでいる項目をLEDで示す(index 0 が 1番。yuho は番号n をLED n, n+1 の2個点灯で出す)。
static void ShowIndex(uint8_t index) {
    Indicator_ShowSelect(index);
}

// 値(速さなど)を選んでいるときの表示: 番号n なら LED1〜n を点ける棒グラフ(1番が一番遅い値)。
static void ShowValueIndex(uint8_t index) {
    Indicator_ShowCount((uint8_t)(index + 1u));
}

void ModeUI_ShowBattery(float vbat, uint32_t hold_ms) {
    float ratio = (vbat - FAILSAFE_LOW_VOLTAGE_V) / (BATTERY_FULL_V - FAILSAFE_LOW_VOLTAGE_V);
    int n;
    if (ratio <= 0.0f) {
        n = 0;
    } else if (ratio >= 1.0f) {
        n = MODE_UI_BAR_LED_COUNT;
    } else {
        n = (int)(ratio * MODE_UI_BAR_LED_COUNT) + 1; // しきい値を少しでも超えていれば1個は点ける
        if (n > MODE_UI_BAR_LED_COUNT) n = MODE_UI_BAR_LED_COUNT;
    }

    Indicator_ShowCount((uint8_t)n);
    Timer_DelayMs(hold_ms);
}

// 選んでいる項目の表示(UART と LED と音)。番号は1始まりで出す(音は 1 番がド、2 番がレ、…)。
// s_show_values があれば値(ModeUI_SelectValue)、なければ s_show_menu が NULL なら一番上の階層、
// そうでなければその中のモードを選んでいる。
static const ModeMenu *s_show_menu = NULL;
static const float *s_show_values = NULL;
static const char *s_show_name = "";
static const char *s_show_unit = "";

static void ShowItem(uint8_t i) {
    Sound_Mode(i);
    if (s_show_values != NULL) {
        printf("%s %d: %.0f %s\r\n", s_show_name, (int)i + 1, s_show_values[i], s_show_unit);
        ShowValueIndex(i);
        return;
    } else if (s_show_menu == NULL) {
        printf("MENU %d: %s\r\n", (int)i + 1, s_menus[i].name);
    } else {
        printf("%s %d: %s\r\n", s_show_menu->name, (int)i + 1, ModeName(s_show_menu->modes[i]));
    }
    ShowIndex(i);
}

// 右エンコーダの回転で 0〜count-1 を送り(start から始める)、ボタンで確定した番号を返す。
// 回転はカウンタの値を直接読み、ここで差を取る(Encoder_GetDeltaR は使わない)。モードを決めた後は
// 1kHz の制御の割り込みが Encoder_GetDeltaR で差分を持っていくので、それを使うと回しても動かなかった。
static uint8_t SelectIndex(uint8_t count, uint8_t start) {
    uint8_t index = start;
    float accumulated = 0.0f;

    uint16_t last = Encoder_GetCountR(); // ここから数える(前の階層で決定するまでに回った分は数えない)
    ShowItem(index);

    while (1) {
        if (Button_IsPressed()) {
            Timer_DelayMs(20);
            if (Button_IsPressed()) {
                break;
            }
        }

        uint16_t now = Encoder_GetCountR();
        int16_t delta_r = (int16_t)(now - last); // 16bit の折り返しを使った差
        last = now;
        accumulated += (float)delta_r;

        while (accumulated >= MODE_SELECT_PULSES_PER_STEP) {
            accumulated -= MODE_SELECT_PULSES_PER_STEP;
            index = (uint8_t)((index + 1u) % count);
            ShowItem(index);
        }
        while (accumulated <= -MODE_SELECT_PULSES_PER_STEP) {
            accumulated += MODE_SELECT_PULSES_PER_STEP;
            index = (uint8_t)((index + count - 1u) % count);
            ShowItem(index);
        }

        Timer_DelayMs(10);
    }

    // 決定のボタンを離すまで待つ。でないと次の階層や各モードの最初のボタン待ちが、
    // 押されたままの決定ボタンを拾ってしまう。
    WaitButtonRelease();
    return index;
}

static RobotMode s_current_mode = MODE_SENSOR;

RobotMode ModeUI_CurrentMode(void) {
    return s_current_mode;
}

RobotMode ModeUI_Select(void) {
    s_show_values = NULL;
    s_show_menu = NULL;
    const ModeMenu *menu = &s_menus[SelectIndex(MENU_TOP_COUNT, 0)];
    // 中のモードが1つだけなら、もう一度選ばせずにそれに決める
    s_show_menu = menu;
    RobotMode mode = (menu->count == 1) ? menu->modes[0] : menu->modes[SelectIndex(menu->count, 0)];
    printf("MODE: %s / %s\r\n", menu->name, ModeName(mode));
    s_current_mode = mode;
    s_preset = menu->preset;
    s_preset_count = menu->preset_count;
    s_preset_next = 0u;
    return mode;
}

float ModeUI_SelectValue(const char *name, const char *unit, const float *values, uint8_t count, float def) {
    return ModeUI_SelectValueFrom(name, unit, values, count, 0u, def);
}

float ModeUI_SelectValueFrom(const char *name, const char *unit, const float *values, uint8_t count, uint8_t start,
                             float def) {
    if (count == 0u) return def;
    if (count > SELECT_MAX_ITEMS) count = SELECT_MAX_ITEMS;
    // ショートカットの値があれば、選ばずにそれを使う(表にない値なら、ふつうに選ぶ)
    if (s_preset != NULL && s_preset_next < s_preset_count) {
        float v = s_preset[s_preset_next++];
        for (uint8_t k = 0; k < count; k++) {
            if (values[k] == v) {
                printf("%s: %.0f %s (shortcut)\r\n", name, v, unit);
                return v;
            }
        }
        printf("shortcut value %.0f is not in the list of %s: select it\r\n", v, name);
    }
    printf("select %s (turn right wheel, press button to set)\r\n", name);
    s_show_values = values;
    s_show_name = name;
    s_show_unit = unit;
    if (start >= count) start = 0u;
    uint8_t i = SelectIndex(count, start); // ModeUI_SelectValue は1番(一番遅い値)から始める
    s_show_values = NULL;
    Indicator_ClearNumber();
    printf("%s: %.0f %s\r\n", name, values[i], unit);
    return values[i];
}

// RUN の中の TEST: ログ取りの走行を、値を選ぶのと同じ画面(棒グラフ)で選んで始める
static void RunTest_Run(void) {
    // SLIP は TEST の一覧が上限(15)で入らないので、ここに入れた(2026-11-06)
    // LAT_RULER(横の物差し)も同じ理由でここに足した(2026-11-17)
    static const RobotMode kTests[] = { MODE_FAST_SWEEP, MODE_SEARCH_SPIN, MODE_FAST_BANDS, MODE_LONG_LOG,
                                        MODE_SLIP_TURN_TEST, MODE_LAT_RULER_TEST, MODE_DIAG_TEST, MODE_PLAN_BENCH };
    static const float kValues[] = { 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f };
    printf("RUN TEST: 1 FAST_SWEEP, 2 SEARCH_SPIN, 3 FAST_BANDS, 4 LONG_LOG, 5 SLIP, 6 LAT_RULER, 7 DIAG, 8 PLAN\r\n");
    uint8_t n = (uint8_t)ModeUI_SelectValue("TEST(1 FAST_SWEEP 2 SEARCH_SPIN 3 FAST_BANDS 4 LONG_LOG 5 SLIP 6 LAT_RULER 7 DIAG 8 PLAN)", "",
                                            kValues, MENU_COUNT_OF(kValues), 1.0f);
    RobotMode mode = kTests[n - 1u];
    printf("MODE: RUN / TEST / %s\r\n", ModeName(mode));
    s_current_mode = mode; // ログの MODE に、選んだ走行を残す
    ModeUI_Run(mode);
}

void ModeUI_Run(RobotMode mode) {
    // 横のずれの FB を曲線の最中も効かせる選び(最短走行の LAT IN TURN)は、そのモードの中だけのもの。
    // 探索・最短走行は走り出す前に選んだ値を入れ直す(StartRunBegin)。ここで戻しておかないと、最短走行の後に
    // スラローム・スリップの試験を走らせたときに効いたまま残り、滑りの測り方が変わってしまう(2026-11-29)
    App_SetLateralInTurn(false);
    // 並進の速度の FB はいつも使う(切る口は 12-12 の FAN_FF_RUN の初めの形で使った。今はどのモードも切らない)。
    // 切るモードを作っても、途中で止まって次のモードに残らないように戻しておく
    App_SetVelocityFeedback(true);
    App_SetStraightFF(false, 0.0f, 0.0f); // 吸引ありの FF も同じ(FAN の 4 FAN_ACCEL の中だけ。2026-12-12)
    App_SetSuctionModel(false);            // 吸引ありのモデル(最短走行で SUCTION を選んだときだけ。2026-12-12)

    switch (mode) {
        case MODE_SENSOR:
            TestMode_Run();
            break;
        case MODE_SENSOR_LOG:
            SensorLog_Run();
            break;
        case MODE_VEL_PID:
            VelPIDTest_Run();
            break;
        case MODE_LED_TEST:
            LEDTest_Run();
            break;
        case MODE_CAMERA_LED:
            CameraLED_Run();
            break;
        case MODE_STRAIGHT_TEST:
            StraightTest_Run();
            break;
        case MODE_SEARCH:
            SearchMenu_Run();
            break;
        case MODE_SEARCH_ADACHI:
            SearchRun_Run(SEARCH_ALGO_ADACHI);
            break;
        case MODE_FAST_RUN:
            FastRun_Run();
            break;
        case MODE_FAST_TEST:
            FastTest_Run();
            break;
        case MODE_PARTY:
            PartyMode_Run();
            break;
        case MODE_SD_DUMP:
            SdDump_Run();
            break;
        case MODE_SD_DUMP_ALL:
            SdDumpAll_Run();
            break;
        case MODE_STREAM_TEST:
            StreamTest_Run();
            break;
        case MODE_PIVOT_TEST:
            PivotTest_Run();
            break;
        case MODE_SLALOM_TEST:
            SlalomTest_Run();
            break;
        case MODE_LONG_LOG:
            LongLogRun_Run();
            break;
        case MODE_SLALOM_SWEEP:
            SlalomSweep_Run();
            break;
        case MODE_STRAIGHT_SWEEP:
            StraightSweep_Run();
            break;
        case MODE_FAST_SWEEP:
            FastSweep_Run();
            break;
        case MODE_SENSOR_SPIN:
            SensorSpin_Run();
            break;
        case MODE_SEARCH_SPIN:
            SearchSpin_Run();
            break;
        case MODE_FAST_BANDS:
            FastBands_Run();
            break;
        case MODE_RUN_TEST:
            RunTest_Run();
            break;
        case MODE_AUTONOMOUS:
            AutonomousRun_Run();
            break;
        case MODE_GYRO_SCALE_TEST:
            GyroScaleTest_Run();
            break;
        case MODE_FRONT_WALL_TEST:
            FrontWallTest_Run();
            break;
        case MODE_SLIP_TURN_TEST:
            SlipTurnTest_Run();
            break;
        case MODE_LAT_RULER_TEST:
            LatRulerTest_Run();
            break;
        case MODE_DIAG_TEST:
            DiagTest_Run();
            break;
        case MODE_PLAN_BENCH:
            PlanBench_Run();
            break;
        case MODE_FAN_TEST:
            FanTest_Run();
            break;
        case MODE_PARTY_FAN:
            PartyFan_Run();
            break;
        case MODE_FAN_FF_RUN:
            FanFfRun_Run();
            break;
        case MODE_FAN_ACCEL:
            FanAccel_Run();
            break;
        case MODE_CIRCUIT:
            CircuitRun_Run();
            break;
        default:
            break;
    }
}
