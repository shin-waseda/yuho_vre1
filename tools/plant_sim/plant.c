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
    // 回転の応答とばらつき(記録 21): 実機の全面探索 search_0030・0031(スラローム 600・700)と同じ迷路・設定で plant_sim を
    // 走らせ、曲がりごとの平均の応答(ジャイロ − 目標、向きのずれ、外側・内側の車輪 − 目標)・揺れの大きさ・ばらつきが合うように
    // 閉ループのまま合わせた(scratchpad の fit_rot.py / fit_noise.py)。前のモデル(機体は車輪とそろって回る)に戻すなら
    // --set rot_acc_scale=1 --set rot_wheel_frac=1 --set yaw_k0=1 --set yaw_k1=0 --set yaw_wn=0 --set yaw_noise=0
    p->rot_acc_scale = 1.587f;   // 回転の重さ ÷ 並進の重さ(ファームの ANGULAR_FF_ACC_SCALE 1.5 とほぼ同じ)
    p->rot_wheel_frac = 0.092f;  // そのうち車輪側(モーター・ギア・タイヤ)の割合
    p->yaw_k0 = 0.981f;          // 定常の ω_b / ω_w(止まっているとき。超信地旋回でトレッドを決めたときとほぼ同じ 1)
    p->yaw_k1 = 0.179f;          // 速さによる減り[1/(m/s)](600mm/s で 0.874)
    p->yaw_wn = 71.1f;           // タイヤのたわみによる機体の回転の固有角振動数[rad/s](約 11Hz)
    p->yaw_zeta = 0.036f;        // その減衰比
    p->yaw_noise = 0.113f;       // ばらつき ε の標準偏差(機体の回り方の約 11%)
    p->yaw_noise_tau_s = 0.055f; // ε の時定数[s]
    // 横のずれのばらつきと、横・前の面の当たり(記録 22)。曲がった後の横の位置は、場所ごとに実機とシミュで −23〜+21mm 違い
    // (曲がる向きでは決まらない)、地図からは理由が分からないので、ばらつきとして入れた。大きさは、小回りの区画の横のセンサーの最大の
    // 分布(90% 点 実機 938〜995)と、壁に当たる回数(実機は 1 本に 1 回くらい)が合うように選んだ。
    // 前のモデルに戻すなら --set slip_noise=0 --set contact_mu=0(contact_e は 0 のまま)
    p->slip_noise = 0.4f;          // ε_β の標準偏差(スリップ角の 40%)
    p->slip_noise_tau_s = 0.055f;  // ε_β の時定数[s](回転のばらつきと同じ)
    p->contact_e = 0.0f;           // 跳ね返り係数(樹脂と壁なので跳ねないとした。合わせていない)
    p->contact_mu = 0.3f;          // 壁に沿ってこする摩擦係数(樹脂と木の目安。合わせていない)
}

double Plant_YawRadius2(const PlantParams *p) {
    double rw = (p->rot_wheel_frac < 1.0f) ? p->rot_wheel_frac : 0.0;
    double half = 0.5 * p->tread_mm;
    double r2 = p->rot_acc_scale * (1.0 - rw) * half * half;
    return (r2 > 1.0) ? r2 : 1.0;
}

void Plant_AddYawRate(PlantState *s, const PlantParams *p, double d_omega) {
    // ω_b = k(v) (1 + ε) u_b / (トレッド/2) なので、u_b を変える
    double kv = (p->yaw_k0 - p->yaw_k1 * fabs(s->v_mm_s) * 1e-3) * (1.0 + s->yaw_eps);
    if (fabs(kv) < 1e-6) return;
    s->u_body += d_omega * (0.5 * p->tread_mm) / kv;
    s->omega_rad_s += d_omega;
}

void Plant_Reset(PlantState *s, double x_mm, double y_mm, double theta_rad) {
    memset(s, 0, sizeof(*s));
    s->x_mm = x_mm;
    s->y_mm = y_mm;
    s->theta_rad = theta_rad;
    s->rng = 1;
}

void Plant_Seed(PlantState *s, uint32_t seed) {
    s->rng = seed * 2654435761u + 12345u; // 壁センサーの雑音(同じ種)とは別の列にする
    if (s->rng == 0) s->rng = 1;
}

// 乱数(xorshift32。環境に依らず同じ列)と正規分布(Box-Muller)
static double Uniform(uint32_t *r) {
    *r ^= *r << 13;
    *r ^= *r >> 17;
    *r ^= *r << 5;
    return ((double)*r + 1.0) / 4294967297.0;
}

static double Gauss(uint32_t *r) {
    return sqrt(-2.0 * log(Uniform(r))) * cos(2.0 * 3.14159265358979 * Uniform(r));
}

static double Sign(double v) {
    return (v > 0.0) ? 1.0 : ((v < 0.0) ? -1.0 : 0.0);
}

void Plant_Step(PlantState *s, const PlantParams *p, double dt_s) {
    uint32_t n = (p->substeps == 0) ? 1 : p->substeps;
    double h = dt_s / (double)n;
    double half = 0.5 * p->tread_mm;
    double rot_scale = (p->rot_acc_scale > 0.0f) ? p->rot_acc_scale : 1.0;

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

        // 車輪ごとの正味の電圧を加速度に直す。摩擦は動きを止める向きにだけ働く(止まっていて電圧が摩擦より小さければ動かない)。
        // ドライバが止まっている間も、同じ式で電圧 0 として扱う(空転かブレーキかは未確認)
        double acc[2];
        bool stuck[2];
        for (int i = 0; i < 2; i++) {
            double vi = s->v_wheel[i];
            stuck[i] = (vi == 0.0 && fabs(volt[i]) <= fric[i]);
            double dir = (vi != 0.0) ? Sign(vi) : Sign(volt[i]);
            double net = stuck[i] ? 0.0 : (volt[i] - fric[i] * dir - p->gain_v[i] * vi);
            acc[i] = net / p->acc_v[i];
        }
        // 並進と回転のモードに分ける。回転のモードは2慣性系(車輪側と機体を、タイヤのばね・減衰でつなぐ)
        double a_c = 0.5 * (acc[0] + acc[1]);
        double q = 0.5 * (acc[1] - acc[0]);
        double a_d, du_b;
        bool two_mass = (p->yaw_wn > 0.0f && p->rot_wheel_frac < 0.999f);
        if (two_mass) {
            double rw = (p->rot_wheel_frac > 0.02f) ? p->rot_wheel_frac : 0.02; // 車輪側が軽すぎると刻みが足りない
            double ib = (1.0 - rw) * rot_scale;
            double wn = p->yaw_wn;
            double f = wn * wn * ib * s->tire_defl_mm + 2.0 * p->yaw_zeta * wn * ib * (rot - s->u_body); // rot はこの刻みの初めの車輪側の回る成分
            a_d = (q - f) / (rw * rot_scale);
            du_b = f / ib;
        } else {
            a_d = q / rot_scale; // 機体は車輪とそろって回る
            du_b = 0.0;
        }
        double a_w[2] = { a_c - a_d, a_c + a_d };
        for (int i = 0; i < 2; i++) {
            double vi = s->v_wheel[i];
            if (stuck[i]) {
                s->v_wheel[i] = 0.0;
                continue;
            }
            double v_new = vi + a_w[i] * h;
            // 摩擦で減って向きが変わる所では止める(次の刻みで、電圧が摩擦を超えていれば動き出す)
            if (vi != 0.0 && Sign(v_new) != Sign(vi) && fabs(volt[i]) <= fric[i]) v_new = 0.0;
            s->v_wheel[i] = v_new;
            s->wheel_dist_mm[i] += s->v_wheel[i] * h;
        }

        // 機体の動き
        s->v_mm_s = 0.5 * (s->v_wheel[0] + s->v_wheel[1]);
        s->omega_wheel_rad_s = (s->v_wheel[1] - s->v_wheel[0]) / (2.0 * half);

        // ばらつき ε(1次遅れの雑音。定常の標準偏差が yaw_noise になるように)
        if (p->yaw_noise > 0.0f && p->yaw_noise_tau_s > 0.0f) {
            double a = h / p->yaw_noise_tau_s;
            s->yaw_eps += -a * s->yaw_eps + p->yaw_noise * sqrt(2.0 * a) * Gauss(&s->rng);
        } else {
            s->yaw_eps = 0.0;
        }

        // 機体の回転(車輪の速さに直したもの)とタイヤのたわみ。車輪の速さを先に進めたので半陰的
        double rot_new = 0.5 * (s->v_wheel[1] - s->v_wheel[0]);
        if (two_mass) {
            s->u_body += du_b * h;
            s->tire_defl_mm += (rot_new - s->u_body) * h;
        } else {
            s->u_body = rot_new;
            s->tire_defl_mm = 0.0;
        }
        // 機体の回る速さ(ジャイロが測る): 定常の滑り k(v) とばらつき ε
        double kv = p->yaw_k0 - p->yaw_k1 * fabs(s->v_mm_s) * 1e-3;
        s->omega_rad_s = kv * (1.0 + s->yaw_eps) * s->u_body / half;

        // スリップ角(docs/plant_model.md 2.5)。横のずれのばらつき ε_β(記録 22)
        if (p->slip_noise > 0.0f && p->slip_noise_tau_s > 0.0f) {
            double a = h / p->slip_noise_tau_s;
            s->slip_eps += -a * s->slip_eps + p->slip_noise * sqrt(2.0 * a) * Gauss(&s->rng);
        } else {
            s->slip_eps = 0.0;
        }
        double beta_ss = p->slip_k * (s->v_mm_s * 1e-3) * s->omega_rad_s * (1.0 + s->slip_eps);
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
