#include "plant.h"

#include <math.h>
#include <string.h>
#include "params.h"

void Plant_DefaultParams(PlantParams *p) {
    memset(p, 0, sizeof(*p));
    p->fric_v[0] = VELOCITY_FF_FRIC_L;
    p->fric_v[1] = VELOCITY_FF_FRIC_R;
    p->gain_v[0] = VELOCITY_FF_GAIN_L;
    p->gain_v[1] = VELOCITY_FF_GAIN_R;
    p->acc_v[0] = VELOCITY_FF_ACC_L;
    p->acc_v[1] = VELOCITY_FF_ACC_R;
    p->pivot_fric_ccw_v[0] = PIVOT_FF_FRIC_CCW_L;
    p->pivot_fric_ccw_v[1] = PIVOT_FF_FRIC_CCW_R;
    p->pivot_fric_cw_v[0] = PIVOT_FF_FRIC_CW_L;
    p->pivot_fric_cw_v[1] = PIVOT_FF_FRIC_CW_R;
    p->tread_mm = TREAD_WIDTH_MM;
    p->wheel_diameter_mm = WHEEL_DIAMETER_MM;
    p->slip_k = SLALOM_SLIP_K;
    p->slip_c_s = SLALOM_SLIP_C_S;
    p->vbat_v = 8.0f;
    p->gyro_offset_lsb = 0.0f;
    p->substeps = 10;
}

void Plant_Reset(PlantState *s, double x_mm, double y_mm, double theta_rad) {
    memset(s, 0, sizeof(*s));
    s->x_mm = x_mm;
    s->y_mm = y_mm;
    s->theta_rad = theta_rad;
}

static double Sign(double v) {
    return (v > 0.0) ? 1.0 : ((v < 0.0) ? -1.0 : 0.0);
}

// 車輪1つを dt 進める。摩擦 fric は動きを止める向きにだけ働く(止まっていて電圧が摩擦より小さければ動かない)。
static double StepWheel(double v, double volt, double fric, double gain, double acc, double dt) {
    if (v == 0.0 && fabs(volt) <= fric) return 0.0;
    double dir = (v != 0.0) ? Sign(v) : Sign(volt);
    double a = (volt - fric * dir - gain * v) / acc;
    double v_new = v + a * dt;
    // 摩擦で減って向きが変わる所では止める(次の刻みで、電圧が摩擦を超えていれば動き出す)
    if (v != 0.0 && Sign(v_new) != Sign(v) && fabs(volt) <= fric) return 0.0;
    return v_new;
}

void Plant_Step(PlantState *s, const PlantParams *p, double dt_s) {
    uint32_t n = (p->substeps == 0) ? 1 : p->substeps;
    double h = dt_s / (double)n;
    double half = 0.5 * p->tread_mm;

    for (uint32_t k = 0; k < n; k++) {
        double vl = s->v_wheel[0], vr = s->v_wheel[1];
        double v = 0.5 * (vl + vr);
        double rot = 0.5 * (vr - vl); // 回る成分(右の車輪の分)

        // 回る成分の割合(超信地旋回で 1、直進で 0)。横にこする摩擦はこの割合で効くと仮定する(未確認)
        double frac = 0.0;
        if (fabs(v) + fabs(rot) > 1e-9) frac = fabs(rot) / (fabs(v) + fabs(rot));

        double fric[2];
        for (int i = 0; i < 2; i++) fric[i] = p->fric_v[i];
        if (frac > 0.0) {
            const float *pf = (rot > 0.0) ? p->pivot_fric_ccw_v : p->pivot_fric_cw_v;
            fric[0] += frac * pf[0];
            fric[1] += frac * pf[1];
        }

        double volt[2] = { 0.0, 0.0 };
        if (s->driving) {
            volt[0] = s->volt[0];
            volt[1] = s->volt[1];
        }
        // ドライバが止まっている間も、同じ式で電圧 0 として扱う(空転かブレーキかは未確認)
        for (int i = 0; i < 2; i++) {
            s->v_wheel[i] = StepWheel(s->v_wheel[i], volt[i], fric[i], p->gain_v[i], p->acc_v[i], h);
            s->wheel_dist_mm[i] += s->v_wheel[i] * h;
        }

        // 機体の動き(車輪の速さ → 並進と回転)
        s->v_mm_s = 0.5 * (s->v_wheel[0] + s->v_wheel[1]);
        s->omega_rad_s = (s->v_wheel[1] - s->v_wheel[0]) / (2.0 * half);

        // スリップ角(docs/plant_model.md 2.5)
        double beta_ss = p->slip_k * (s->v_mm_s * 1e-3) * s->omega_rad_s;
        if (p->slip_c_s > 0.0f) {
            s->beta_rad += (beta_ss - s->beta_rad) / p->slip_c_s * h;
        } else {
            s->beta_rad = beta_ss;
        }

        double dir = s->theta_rad - s->beta_rad;
        s->x_mm += s->v_mm_s * cos(dir) * h;
        s->y_mm += s->v_mm_s * sin(dir) * h;
        s->theta_rad += s->omega_rad_s * h;
    }
}
