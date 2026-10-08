// plant_sim の CLI(記録 2 の案10)。
// 今できること: 迷路なしで直進を1本走らせ、本当の状態を1ms ごとに CSV に書く。
//
//   plant_sim straight [--dist 540] [--vmax 500] [--vend 0] [--acc 2000] [--out truth.csv] [--poll-us 10]
//                      [--set 名前=値 ...]
//
// --set で本当の機体の値(PlantParams)を変えられる。名前は下の SetParam の names を参照。

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "main.h"
#include "params.h"
#include "app/control_loop.h"
#include "interface/gyro.h"
#include "interface/motor.h"
#include "interface/encoder.h"
#include "sim_clock.h"
#include "sim_hw.h"

#define RAD_TO_DEG (180.0 / 3.14159265358979)

#ifndef SIM_FW_DESC
#define SIM_FW_DESC "unknown" // build.sh がコンパイルしたファームウェアの場所と版を入れる
#endif

static FILE *s_out = NULL;
static uint32_t s_time_limit_ms = 60000;

// ---- 本当の状態の記録(1ms ごと) ----
static void WriteHeader(void) {
    if (s_out == NULL) return;
    fprintf(s_out, "t_ms,x_mm,y_mm,theta_deg,beta_deg,v_wheel_l,v_wheel_r,v_mm_s,omega_dps,"
                   "volt_l,volt_r,pwm_l,pwm_r,driving,target_mm_s,target_omega_dps,"
                   "fw_vl,fw_vr,fw_angle_deg,fw_dist_mm\n");
}

static void AfterTick(void) {
    uint32_t now = SimClock_NowMs();
    if (s_out != NULL) {
        const ControlDebug *d = App_GetControlDebug();
        fprintf(s_out, "%u,%.4f,%.4f,%.5f,%.5f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.5f,%.4f\n",
                now, g_plant.x_mm, g_plant.y_mm, g_plant.theta_rad * RAD_TO_DEG, g_plant.beta_rad * RAD_TO_DEG,
                g_plant.v_wheel[0], g_plant.v_wheel[1], g_plant.v_mm_s, g_plant.omega_rad_s * RAD_TO_DEG,
                g_plant.driving ? g_plant.volt[0] : 0.0f, g_plant.driving ? g_plant.volt[1] : 0.0f,
                SimHw_GetPwmL(), SimHw_GetPwmR(), g_plant.driving ? 1 : 0,
                d->target_mm_s, d->target_omega_dps, d->vl, d->vr, d->angle_deg, d->dist_mm);
    }
    if (now >= s_time_limit_ms) SimClock_Stop(3);
}

// ---- 起動(main.c の USER CODE BEGIN 2 と同じ順。表示・SD・モード選択は除く) ----
static void Boot(void) {
    HAL_Delay(100);
    ICM_Init();
    ICM_CalibrateBlocking(1000);
    Motor_Init();
    Encoder_Init();
    App_ControlLoop_Init();
    Encoder_SyncDelta();
    SimClock_StartTim6();
}

// ---- シナリオ: 直進 ----
static float s_dist = 540.0f, s_vmax = 500.0f, s_vend = 0.0f, s_acc = 2000.0f;

static void ScenarioStraight(void) {
    Boot();
    App_ControlLoop_SetEnabled(true);
    HAL_Delay(100);
    App_StartStraight(s_dist, s_vmax, s_vend, s_acc);
    while (!App_IsMotionDone()) HAL_Delay(1);
    HAL_Delay(500);
    App_ControlLoop_SetEnabled(false);
    HAL_Delay(100);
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
                    "                          [--out truth.csv] [--poll-us us] [--limit-ms ms] [--set name=value ...]\n");
}

int main(int argc, char **argv) {
    if (argc < 2 || strcmp(argv[1], "straight") != 0) {
        Usage();
        return 2;
    }
    Plant_DefaultParams(&g_plant_params);
    const char *out_path = NULL;
    uint32_t poll_us = 10;
    for (int i = 2; i < argc; i++) {
        const char *a = argv[i];
        const char *v = (i + 1 < argc) ? argv[i + 1] : NULL;
        if (v == NULL) { Usage(); return 2; }
        if (strcmp(a, "--dist") == 0) s_dist = (float)atof(v);
        else if (strcmp(a, "--vmax") == 0) s_vmax = (float)atof(v);
        else if (strcmp(a, "--vend") == 0) s_vend = (float)atof(v);
        else if (strcmp(a, "--acc") == 0) s_acc = (float)atof(v);
        else if (strcmp(a, "--out") == 0) out_path = v;
        else if (strcmp(a, "--poll-us") == 0) poll_us = (uint32_t)atoi(v);
        else if (strcmp(a, "--limit-ms") == 0) s_time_limit_ms = (uint32_t)atoi(v);
        else if (strcmp(a, "--set") == 0) {
            if (SetParam(v) != 0) { fprintf(stderr, "unknown --set %s\n", v); return 2; }
        } else { Usage(); return 2; }
        i++;
    }

    if (out_path != NULL) {
        s_out = fopen(out_path, "w");
        if (s_out == NULL) { perror(out_path); return 1; }
    }
    WriteHeader();

    Plant_Reset(&g_plant, 0.0, 0.0, 0.0);
    SimClock_Reset();
    SimClock_SetPollUs(poll_us);
    SimClock_SetPlantStep(SimHw_PlantTick);
    SimClock_SetAfterTick(AfterTick);

    fprintf(stderr, "firmware: %s\n", SIM_FW_DESC);
    int r = SimClock_Run(ScenarioStraight);

    if (s_out != NULL) fclose(s_out);
    fprintf(stderr, "end: reason %d, t %u ms, x %.2f mm, y %.2f mm, theta %.3f deg\n",
            r, SimClock_NowMs(), g_plant.x_mm, g_plant.y_mm, g_plant.theta_rad * RAD_TO_DEG);
    return (r == 0) ? 0 : 1;
}
