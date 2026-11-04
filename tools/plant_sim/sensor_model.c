#include "sensor_model.h"

#include <math.h>
#include "world.h"

#define PI 3.14159265358979

SensorParams g_sensor_params[SENSOR_COUNT];
double g_sensor_ray_mm[SENSOR_COUNT];

static uint32_t s_rng = 1;

// 乱数(環境に依らず同じ列になるよう自前。xorshift32)と、Box-Muller の正規分布
static double Uniform(void) {
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return ((double)s_rng + 1.0) / 4294967297.0;
}

static double Gauss(void) {
    return sqrt(-2.0 * log(Uniform())) * cos(2.0 * PI * Uniform());
}

void SensorModel_Init(uint32_t seed) {
    s_rng = (seed == 0) ? 1u : seed;
    // 位置と向き: docs/plant_sim_design.md 1.6(CAD の値)
    // b, k, λ: 2026-10-10 16:46 以降の機体(FR が前より約 2.5 倍強く見える。記録 21)の探索のログ 12 本で、
    //   位置がほぼ分かる時点(直進の後に境界の 12mm 手前で読んだ時点、真ん中で止まった時点。360 点)に合わせた
    //   (scratchpad の sensor_calib.py。光線は plant_sim rays)。m は SPIN の値のまま(角度の情報が少ないため)
    // 雑音: logs/sensor の止まった状態の標準偏差(0.7〜1.3)
    // 前の値(10-09 の SPIN に合わせた。記録 13): L 49.0, 1879.7, 67.6 / FL 14.2, 1294.2, 75.0 / FR 13.8, 388.8, 97.5 /
    //   R 40.5, 1737.8, 68.2
    SensorParams *p = g_sensor_params;
    //                             x       y       向き    b      k       λ     m     雑音  届く距離
    p[SENSOR_L]  = (SensorParams){ 56.16, -15.29,  60.0, 29.2, 5282.6, 43.8, 1.82, 1.3, 600.0 };
    p[SENSOR_FL] = (SensorParams){ 38.59,  30.17,   7.0, 18.8, 2104.9, 66.5, 1.61, 0.8, 600.0 };
    p[SENSOR_FR] = (SensorParams){ 38.59, -30.17,  -7.0, 20.2, 1184.3, 83.7, 1.60, 1.0, 600.0 };
    p[SENSOR_R]  = (SensorParams){ 56.16,  15.29, -60.0, 14.4, 5252.9, 41.6, 1.95, 1.1, 600.0 };
}

void SensorModel_Read(const PlantState *s, uint16_t out[SENSOR_COUNT]) {
    double c = cos(s->theta_rad), sn = sin(s->theta_rad);
    for (int i = 0; i < SENSOR_COUNT; i++) {
        const SensorParams *p = &g_sensor_params[i];
        double ox = s->x_mm + c * p->x_mm - sn * p->y_mm;
        double oy = s->y_mm + sn * p->x_mm + c * p->y_mm;
        double d = 0.0, ci = 1.0;
        double v = p->b;
        g_sensor_ray_mm[i] = p->max_mm;
        if (World_Raycast(ox, oy, s->theta_rad + p->angle_deg * PI / 180.0, p->max_mm, &d, &ci)) {
            v += p->k * exp(-d / p->lambda_mm) * pow(ci, p->m);
            g_sensor_ray_mm[i] = d;
        }
        v += p->noise_sd * Gauss();
        if (v < 0.0) v = 0.0;
        if (v > 4095.0) v = 4095.0;
        out[i] = (uint16_t)lround(v);
    }
}
