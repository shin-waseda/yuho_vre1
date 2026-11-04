// plant_sim の CLI(記録 2 の案10)。
// シナリオ:
//   straight  起動して直進を1本走らせる(UI を通らない)
//   run       main.c と同じ順に起動し、モードを選んで走らせる。操作は --ops で与える(sim_operator.h。記録 14)
//             例: 探索(SEARCH_SPIN、直進 600、スラローム 500)  --ops "sel 0; sel 4; sel 3; sel 2; hand"
//             手順を全部やり終え、モーターが 2 秒止まり、UI で待ち始めたら終わる
// どちらも、本当の状態を1ms ごとに CSV に書ける(--out)。
// --sd-dir を付けると、そのフォルダを SD カードとみなし、実機と同じ形式のログ(.bin)を書く(記録 2 の案9)。
// --maze で迷路のファイル(maze_sim と同じ classic 形式)を読む。なければ外周の壁だけ。
// 機体はスタートの区画の真ん中に北向きで置く(--start-dx/--start-dy[mm]、--start-deg でずらせる)。
// 後ろ以外が壁に当たったら止める(--no-crash-stop で止めない)。
// --flash でフラッシュ(探索の地図)をファイルに置く。探索の後、別の実行で最短走行を走らせられる。
//
//   plant_sim straight [--dist 540] [--vmax 500] [--vend 0] [--acc 2000] [--out truth.csv] [--poll-us 10]
//                      [--sd-dir dir] [--sd-write-ms 16] [--log-dec 5] [--maze file] [--seed 1]
//                      [--start-dx 0] [--start-dy 0] [--start-deg 0] [--no-crash-stop] [--set 名前=値 ...]
//   plant_sim run --ops "..." [straight と同じオプション(--dist など以外)]
//
// --set で本当の機体の値(PlantParams)を変えられる。名前は下の SetParam の names を参照。

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "main.h"
#include "params.h"
#include "app/control_loop.h"
#include "app/logger.h"
#include "app/run_log.h"
#include "app/mode_ui.h"
#include "app/failsafe.h"
#include "interface/battery.h"
#include "interface/gyro.h"
#include "interface/motor.h"
#include "interface/encoder.h"
#include "interface/sdcard.h"
#include "sim_clock.h"
#include "sim_hw.h"
#include "sim_sd.h"
#include "world.h"
#include "sensor_model.h"
#include "sim_operator.h"
#include "sim_ui_hook.h"
#include "../maze_sim/sim_core.h"

#define RAD_TO_DEG (180.0 / 3.14159265358979)

#ifndef SIM_FW_DESC
#define SIM_FW_DESC "unknown" // build.sh がコンパイルしたファームウェアの場所と版を入れる
#endif

static FILE *s_out = NULL;
static uint32_t s_out_every = 1; // 本当の状態を何 ms ごとに書くか(--out-every)
static uint32_t s_time_limit_ms = 60000;
static bool s_crash_stop = true;

static bool s_use_operator = false;
static uint32_t s_motor_off_since = 0;
static bool s_ran_after_script = false;

// 終わった理由(SimClock_Stop の reason)
enum { STOP_TIME_LIMIT = 3, STOP_CRASH = 4, STOP_SCRIPT_DONE = 5, STOP_PROBE = 6 };

// 下見(--probe): 手順を全部やった後、ファームウェアが UI で待ち始めたら、何を待っているかを出して止まる(記録 17)
static bool s_probe = false;

// ---- 本当の状態の記録(1ms ごと) ----
static void WriteHeader(void) {
    if (s_out == NULL) return;
    fprintf(s_out, "t_ms,x_mm,y_mm,theta_deg,beta_deg,v_wheel_l,v_wheel_r,v_mm_s,omega_dps,"
                   "volt_l,volt_r,pwm_l,pwm_r,driving,target_mm_s,target_omega_dps,"
                   "fw_vl,fw_vr,fw_angle_deg,fw_dist_mm,ad_l,ad_fl,ad_fr,ad_r,contact,"
                   "ray_l,ray_fl,ray_fr,ray_r\n");
}

static void AfterTick(void) {
    uint32_t now = SimClock_NowMs();
    if (s_out != NULL && now % s_out_every == 0u) {
        const ControlDebug *d = App_GetControlDebug();
        fprintf(s_out, "%u,%.4f,%.4f,%.5f,%.5f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.5f,%.4f,"
                       "%u,%u,%u,%u,%d,%.1f,%.1f,%.1f,%.1f\n",
                now, g_plant.x_mm, g_plant.y_mm, g_plant.theta_rad * RAD_TO_DEG, g_plant.beta_rad * RAD_TO_DEG,
                g_plant.v_wheel[0], g_plant.v_wheel[1], g_plant.v_mm_s, g_plant.omega_rad_s * RAD_TO_DEG,
                g_plant.driving ? g_plant.volt[0] : 0.0f, g_plant.driving ? g_plant.volt[1] : 0.0f,
                SimHw_GetPwmL(), SimHw_GetPwmR(), g_plant.driving ? 1 : 0,
                d->target_mm_s, d->target_omega_dps, d->vl, d->vr, d->angle_deg, d->dist_mm,
                ad_l, ad_fl, ad_fr, ad_r, (int)SimHw_LastContact(),
                g_sensor_ray_mm[SENSOR_L], g_sensor_ray_mm[SENSOR_FL], g_sensor_ray_mm[SENSOR_FR], g_sensor_ray_mm[SENSOR_R]);
    }
    if (s_crash_stop && SimHw_LastContact() == CONTACT_OTHER) SimClock_Stop(STOP_CRASH);
    if (now >= s_time_limit_ms) SimClock_Stop(STOP_TIME_LIMIT);
    if (s_use_operator) {
        Operator_Tick();
        if (s_probe && Operator_Done() && SimUi_ProbeReady()) {
            SimUi_PrintProbe();
            SimClock_Stop(STOP_PROBE);
        }
        if (SimHw_MotorEnabled()) {
            s_motor_off_since = now;
            if (Operator_Done()) s_ran_after_script = true;
        }
        // 手順を全部やり終えた後に一度走り、モーターが 2 秒止まっていて、UI で 1 秒待っている → 走り終わった
        if (s_ran_after_script && now - s_motor_off_since >= 2000u && Operator_UiWaiting(1000u)) {
            SimClock_Stop(STOP_SCRIPT_DONE);
        }
        // 手順の後に走らないまま UI で 10 秒待っている(手順が違う、など) → 止める
        if (Operator_Done() && !s_ran_after_script && Operator_UiWaiting(10000u)) {
            fprintf(stderr, "operator: script finished but the robot did not run\n");
            SimClock_Stop(STOP_SCRIPT_DONE);
        }
    }
}

// ---- 起動(main.c の USER CODE BEGIN 2 と同じ順。表示・モード選択は除く) ----
static void Boot(void) {
    HAL_Delay(100);
    ICM_Init();
    ICM_CalibrateBlocking(1000);
    Motor_Init();
    Encoder_Init();
    App_ControlLoop_Init();
    SDCard_Mount(); // --sd-dir がなければ失敗する(実機で SD カードがないときと同じ)
    Encoder_SyncDelta();
    SimClock_StartTim6();
}

// ---- シナリオ: main.c と同じ順に起動して、モードを選んで走らせる ----
static void ScenarioRun(void) {
    HAL_Delay(100);
    ICM_Init();
    ICM_CalibrateBlocking(1000);
    Motor_Init();
    Encoder_Init();
    App_ControlLoop_Init();
    float vbat = Battery_MeasureVoltageBlocking(16);
    ModeUI_ShowBattery(vbat, 1500);
    SDCard_Mount(); // --sd-dir がなければ失敗する(実機で SD カードがないときと同じ)
    RobotMode mode = ModeUI_Select(); // TIM6 を始める前に選ぶ(main.c と同じ)
    Encoder_SyncDelta();
    SimClock_StartTim6();
    ModeUI_Run(mode); // 今あるモードはどれも戻らない
    // main.c の while(1) と同じ。ただし HAL を呼ばないとシミュの時計が進まないので HAL_Delay(1) を入れる
    while (1) {
        if (FailSafe_IsTripped()) FailSafe_Halt();
        HAL_Delay(1);
    }
}

// ---- シナリオ: 直進 ----
static float s_dist = 540.0f, s_vmax = 500.0f, s_vend = 0.0f, s_acc = 2000.0f;
static uint32_t s_log_dec = SEARCH_LOG_DECIMATION;
static bool s_log_open = false;

// 探索と同じ順でログを始める(RunLog_Setup → Logger_StreamBegin → Logger_Start)
static void LogBegin(const char *name) {
    if (!SDCard_IsMounted()) return;
    RunLog_Setup(name, name, s_log_dec);
    char path[SDCARD_PATH_MAX];
    s_log_open = Logger_StreamBegin(path, sizeof(path));
    if (s_log_open) {
        Logger_Start();
        fprintf(stderr, "log: %s\n", path);
    } else {
        fprintf(stderr, "log: Logger_StreamBegin failed\n");
    }
}

static void LogEnd(void) {
    if (!s_log_open) return;
    HAL_Delay(s_log_dec * 2u); // イベントが記録の行に入るのを待つ(探索と同じ)
    uint32_t dropped = 0;
    bool saved = Logger_StreamEnd(&dropped);
    s_log_open = false;
    fprintf(stderr, "log %s (dropped %lu rows)\n", saved ? "saved" : "save failed", (unsigned long)dropped);
}

// 待ちの間にログを SD へ流す(探索の PollLog と同じ)
static void WaitMs(uint32_t ms) {
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < ms) {
        Logger_StreamPoll();
        HAL_Delay(1);
    }
}

static void ScenarioStraight(void) {
    Boot();
    LogBegin("straight");
    App_ControlLoop_SetEnabled(true);
    WaitMs(100);
    App_StartStraight(s_dist, s_vmax, s_vend, s_acc);
    while (!App_IsMotionDone()) {
        Logger_StreamPoll();
        HAL_Delay(1);
    }
    WaitMs(500);
    App_ControlLoop_SetEnabled(false);
    WaitMs(100);
    LogEnd();
}

// ---- 本当の機体の値を --set で変える ----
typedef struct {
    const char *name;
    float *ptr;
} ParamName;

static int SetParam(const char *arg) {
    PlantParams *p = &g_plant_params;
    const ParamName names[] = {
        { "fric_l", &p->fric_v[0] }, { "fric_r", &p->fric_v[1] },
        { "gain_l", &p->gain_v[0] }, { "gain_r", &p->gain_v[1] },
        { "acc_l", &p->acc_v[0] },   { "acc_r", &p->acc_v[1] },
        { "pivot_ccw_l", &p->pivot_fric_ccw_v[0] }, { "pivot_ccw_r", &p->pivot_fric_ccw_v[1] },
        { "pivot_cw_l", &p->pivot_fric_cw_v[0] },   { "pivot_cw_r", &p->pivot_fric_cw_v[1] },
        { "tread", &p->tread_mm }, { "wheel_d", &p->wheel_diameter_mm },
        { "slip_k", &p->slip_k }, { "slip_c", &p->slip_c_s },
        { "vbat", &p->vbat_v }, { "gyro_off", &p->gyro_offset_lsb },
        // 回転の応答とばらつき(記録 21)
        { "rot_acc_scale", &p->rot_acc_scale }, { "rot_wheel_frac", &p->rot_wheel_frac },
        { "yaw_k0", &p->yaw_k0 }, { "yaw_k1", &p->yaw_k1 },
        { "yaw_wn", &p->yaw_wn }, { "yaw_zeta", &p->yaw_zeta },
        { "yaw_noise", &p->yaw_noise }, { "yaw_noise_tau", &p->yaw_noise_tau_s },
        // 横のずれのばらつきと、横・前の面の当たり(記録 22)
        { "slip_noise", &p->slip_noise }, { "slip_noise_tau", &p->slip_noise_tau_s },
        { "contact_e", &p->contact_e }, { "contact_mu", &p->contact_mu },
    };
    const char *eq = strchr(arg, '=');
    if (eq == NULL) return -1;
    size_t n = (size_t)(eq - arg);
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        if (strlen(names[i].name) == n && strncmp(names[i].name, arg, n) == 0) {
            *names[i].ptr = (float)atof(eq + 1);
            return 0;
        }
    }
    return -1;
}

static void Usage(void) {
    fprintf(stderr, "usage: plant_sim straight [--dist mm] [--vmax mm/s] [--vend mm/s] [--acc mm/s^2]\n"
                    "                          [--out truth.csv] [--poll-us us] [--limit-ms ms]\n"
                    "                          [--sd-dir dir] [--sd-write-ms ms] [--log-dec ticks]\n"
                    "                          [--maze file] [--seed n] [--start-dx mm] [--start-dy mm] [--start-deg deg]\n"
                    "                          [--no-crash-stop] [--out-every ms] [--flash file] [--set name=value ...]\n"
                    "       plant_sim run --ops \"sel 0; sel 0; ...; hand\" [same options] [--probe]\n"
                    "       plant_sim geometry     (robot outline and sensor poses, for the GUI)\n");
}

// 外周の壁だけの迷路(内側の壁はすべて「なし」として分かっている)
static void OpenMaze(WallMap *m) {
    WallMap_Init(m);
    for (uint8_t y = 0; y < MAZE_SIZE; y++) {
        for (uint8_t x = 0; x < MAZE_SIZE; x++) {
            MazePos p = { x, y };
            WallMap_SetWall(m, p, DIR_NORTH, false);
            WallMap_SetWall(m, p, DIR_EAST, false);
        }
    }
}

int main(int argc, char **argv) {
    // 表示用の寸法(GUI が読む): 機体の外形の点と、センサーの位置・向き(機体の座標。x 前、y 左)
    if (argc >= 2 && strcmp(argv[1], "geometry") == 0) {
        const double (*pts)[2];
        int n = World_RobotOutline(&pts);
        for (int i = 0; i < n; i++) printf("outline,%.3f,%.3f\n", pts[i][0], pts[i][1]);
        SensorModel_Init(1);
        static const char *const kNames[SENSOR_COUNT] = { "l", "fl", "fr", "r" };
        for (int i = 0; i < SENSOR_COUNT; i++) {
            printf("sensor,%s,%.3f,%.3f,%.3f\n", kNames[i], g_sensor_params[i].x_mm, g_sensor_params[i].y_mm,
                   g_sensor_params[i].angle_deg);
        }
        printf("start,%d,%d\n", MAZE_START_X, MAZE_START_Y);
        return 0;
    }
    // 壁センサーの光線(壁センサーのモデルを合わせる解析用。記録 21): plant_sim rays <迷路ファイル>
    // 標準入力の1行 "x_mm y_mm theta_deg"(迷路の座標の機体の位置と向き)ごとに、4つのセンサー(L FL FR R)の
    // "距離 cos 当たったか" を1行に出す(当たらなければ距離は届く距離、cos は 0)。光線は SensorModel_Read と同じ
    if (argc >= 3 && strcmp(argv[1], "rays") == 0) {
        static WallMap maze;
        MazePos goals[MAZE_GOAL_MAX];
        uint8_t goal_count = 0;
        if (!SimCore_LoadMazeFile(argv[2], &maze, goals, &goal_count)) return 1;
        World_SetTruth(&maze);
        SensorModel_Init(1);
        double x, y, th;
        while (scanf("%lf %lf %lf", &x, &y, &th) == 3) {
            double t = th / RAD_TO_DEG, c = cos(t), sn = sin(t);
            for (int i = 0; i < SENSOR_COUNT; i++) {
                const SensorParams *p = &g_sensor_params[i];
                double ox = x + c * p->x_mm - sn * p->y_mm, oy = y + sn * p->x_mm + c * p->y_mm;
                double d = p->max_mm, ci = 0.0;
                bool hit = World_Raycast(ox, oy, t + p->angle_deg / RAD_TO_DEG, p->max_mm, &d, &ci);
                if (!hit) { d = p->max_mm; ci = 0.0; }
                printf("%s%.3f %.5f %d", (i == 0) ? "" : " ", d, ci, hit ? 1 : 0);
            }
            printf("\n");
        }
        return 0;
    }
    bool run = (argc >= 2 && strcmp(argv[1], "run") == 0);
    if (argc < 2 || (!run && strcmp(argv[1], "straight") != 0)) {
        Usage();
        return 2;
    }
    if (run) s_time_limit_ms = 600000; // 探索は数分かかる
    Plant_DefaultParams(&g_plant_params);
    const char *ops = NULL;
    const char *out_path = NULL;
    const char *maze_path = NULL;
    uint32_t poll_us = 10;
    uint32_t seed = 1;
    double start_dx = 0.0, start_dy = 0.0, start_deg = 0.0;
    for (int i = 2; i < argc; i++) {
        const char *a = argv[i];
        if (strcmp(a, "--no-crash-stop") == 0) {
            s_crash_stop = false;
            continue;
        }
        if (strcmp(a, "--probe") == 0) {
            s_probe = true;
            continue;
        }
        const char *v = (i + 1 < argc) ? argv[i + 1] : NULL;
        if (v == NULL) { Usage(); return 2; }
        if (strcmp(a, "--dist") == 0) s_dist = (float)atof(v);
        else if (strcmp(a, "--vmax") == 0) s_vmax = (float)atof(v);
        else if (strcmp(a, "--vend") == 0) s_vend = (float)atof(v);
        else if (strcmp(a, "--acc") == 0) s_acc = (float)atof(v);
        else if (strcmp(a, "--out") == 0) out_path = v;
        else if (strcmp(a, "--poll-us") == 0) poll_us = (uint32_t)atoi(v);
        else if (strcmp(a, "--limit-ms") == 0) s_time_limit_ms = (uint32_t)atoi(v);
        else if (strcmp(a, "--sd-dir") == 0) SimSd_SetRoot(v);
        else if (strcmp(a, "--sd-write-ms") == 0) SimSd_SetWriteMs((uint32_t)atoi(v));
        else if (strcmp(a, "--log-dec") == 0) s_log_dec = (uint32_t)atoi(v);
        else if (strcmp(a, "--maze") == 0) maze_path = v;
        else if (strcmp(a, "--seed") == 0) seed = (uint32_t)strtoul(v, NULL, 10);
        else if (strcmp(a, "--start-dx") == 0) start_dx = atof(v);
        else if (strcmp(a, "--start-dy") == 0) start_dy = atof(v);
        else if (strcmp(a, "--start-deg") == 0) start_deg = atof(v);
        else if (strcmp(a, "--ops") == 0) ops = v;
        else if (strcmp(a, "--out-every") == 0) s_out_every = (atoi(v) > 0) ? (uint32_t)atoi(v) : 1u;
        else if (strcmp(a, "--flash") == 0) SimHw_SetFlashFile(v);
        else if (strcmp(a, "--set") == 0) {
            if (SetParam(v) != 0) { fprintf(stderr, "unknown --set %s\n", v); return 2; }
        } else { Usage(); return 2; }
        i++;
    }

    if (run) {
        if (ops == NULL && s_probe) ops = "";
        if (ops == NULL) {
            fprintf(stderr, "run needs --ops (例: --ops \"sel 0; sel 4; sel 3; sel 2; hand\")\n");
            return 2;
        }
        if (!Operator_SetScript(ops)) return 2;
        s_use_operator = true;
    }

    if (out_path != NULL) {
        s_out = fopen(out_path, "w");
        if (s_out == NULL) { perror(out_path); return 1; }
    }
    WriteHeader();

    // 迷路(本当の地図)と壁センサーのモデル
    WallMap truth;
    OpenMaze(&truth);
    World_SetTruth(&truth);
    if (maze_path != NULL) {
        MazePos goals[MAZE_GOAL_MAX];
        uint8_t goal_count = 0;
        if (!SimCore_LoadMazeFile(maze_path, &truth, goals, &goal_count)) return 1;
        World_SetTruth(&truth);
    }
    SensorModel_Init(seed);

    // スタートの区画の真ん中に北向き(ずらす量は迷路の座標。x 東、y 北)
    Plant_Reset(&g_plant, MAZE_START_X * WORLD_SECTION_MM + 90.0 + start_dx,
                MAZE_START_Y * WORLD_SECTION_MM + 90.0 + start_dy, (90.0 + start_deg) / RAD_TO_DEG);
    Plant_Seed(&g_plant, seed); // 機体のばらつき(記録 21)も同じ --seed で決まる
    SimClock_Reset();
    SimClock_SetPollUs(poll_us);
    SimClock_SetPlantStep(SimHw_PlantTick);
    SimClock_SetAfterTick(AfterTick);

    fprintf(stderr, "firmware: %s\n", SIM_FW_DESC);
    int r = SimClock_Run(run ? ScenarioRun : ScenarioStraight);

    if (s_out != NULL) fclose(s_out);
    // 途中で打ち切ったときは、開いているログのファイルを書いた所までで閉じる(読めるように)
    if (r != 0 && r != STOP_SCRIPT_DONE) {
        SimSd_Abort();
        if (s_log_open) fprintf(stderr, "log: closed without Logger_StreamEnd (run was stopped)\n");
    }
    const char *why = (r == 0) ? "done" : (r == STOP_TIME_LIMIT) ? "time limit" : (r == STOP_CRASH) ? "CRASH"
                    : (r == STOP_SCRIPT_DONE) ? "done (script)" : (r == STOP_PROBE) ? "probe" : "stopped";
    fprintf(stderr, "end: %s (reason %d), t %u ms, x %.2f mm, y %.2f mm, theta %.3f deg, crash %lu ms\n",
            why, r, SimClock_NowMs(), g_plant.x_mm, g_plant.y_mm, g_plant.theta_rad * RAD_TO_DEG,
            (unsigned long)SimHw_CrashCount());
    return (r == 0 || r == STOP_SCRIPT_DONE || r == STOP_PROBE) ? 0 : 1;
}
