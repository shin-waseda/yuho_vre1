#ifndef PLANT_H_
#define PLANT_H_

// 本当の機体のモデル(記録 2 の案4、記録 21)。
// 値は params.h と別に持つ(params.h は「制御が思っている機体」)。最初は params.h と同じ値から始める。
// 座標: 原点は4輪の接地点の真ん中。x 前、y 左、θ 反時計回り(docs/plant_sim_design.md 1.6)。
// 迷路の上の位置(x_mm, y_mm, theta_rad)は「迷路の座標」で持つ(原点は Plant_Reset で決める)。
//
// 式(記録 21。docs/plant_sim_design.md の第1部 1.9):
//   車輪(電圧 → 車輪の速さ): 車輪ごとの「正味の電圧」 n_i = 電圧 − FRIC sign(v_i) − GAIN v_i を加速度に直し
//   (n_i / ACC_i)、並進と回転のモードに分ける
//     並進  a_c = (n_L/ACC_L + n_R/ACC_R) / 2          (今までと同じ)
//     回転  q   = (n_R/ACC_R − n_L/ACC_L) / 2          (モーターが回そうとする分)
//   回転のモードは2慣性系(車輪側の慣性と機体の回転の慣性を、タイヤのたわみ(ばね・減衰)でつなぐ)。単位は車輪の周りの速さ[mm/s]:
//     rot = (v_R − v_L)/2(車輪側)、u_b(機体の回転を車輪の速さに直したもの)、δ' = rot − u_b(タイヤのたわみ)
//     F = K δ + C δ'                                  K = ω_n² (1 − r_w) s、C = 2 ζ ω_n (1 − r_w) s
//     車輪側  r_w s  d(rot)/dt = q − F
//     機体側  (1 − r_w) s  du_b/dt = F
//     s = rot_acc_scale(回転の重さ ÷ 並進の重さ)、r_w = rot_wheel_frac(回転の重さのうち車輪側の割合)
//     ばねが硬ければ s d(rot)/dt = q。ω_n = 0 か r_w ≥ 1 なら機体は車輪とそろって回る(u_b = rot)。
//     s = 1 で機体がそろって回るなら、車輪ごとの1次遅れ+摩擦(今までの形)と同じ。
//   機体の回る速さ(ジャイロが測る): ω_b = 2 k(v) (1 + ε) u_b / トレッド      k(v) = yaw_k0 − yaw_k1 |v|[m/s](定常の滑り)
//     ε: ばらつき(タイヤと床のつき方の揺らぎ)。標準偏差 yaw_noise、時定数 yaw_noise_tau_s の1次遅れの雑音
//   向き θ は ω_b を積分する。スリップ角 β は ω_b から。

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    // 車輪ごとの1次遅れ+クーロン摩擦: ACC dv/dt = 電圧 − FRIC sign(v) − GAIN v
    float fric_v[2];      // [V]        [0] 左、[1] 右
    float gain_v[2];      // [V/(mm/s)]
    float acc_v[2];       // [V/(mm/s^2)]
    // 回るときに横にこする摩擦[V](超信地旋回のとき全部かかる。回る成分の割合で減らす。この減らし方は仮定)
    float pivot_fric_ccw_v[2];
    float pivot_fric_cw_v[2];
    float tread_mm;       // 実効のトレッド(車輪から見た回る速さ = (v_R − v_L) / tread)
    float wheel_diameter_mm; // 実際のタイヤの直径(エンコーダのパルスへの換算)
    float slip_k;         // スリップ角 β = K v[m/s] ω[rad/s](1次遅れ)
    float slip_c_s;       // スリップ角の時定数[s](0 なら遅れなし)
    float vbat_v;         // 電池の電圧[V](一定)
    float gyro_offset_lsb; // ジャイロの Z のゼロ点[LSB]
    uint32_t substeps;    // 1ms を何回に分けて積分するか
    // 回転の応答(記録 21)。Plant_DefaultParams の値は今までと同じ(s = 1、k = 1、ω_n = 0、ばらつきなし)
    float rot_acc_scale;  // s: 回転のモードの重さ ÷ 並進のモードの重さ
    float rot_wheel_frac; // r_w: 回転の重さのうち車輪側の割合(1 なら機体は車輪とそろって回る)
    float yaw_k0;         // 定常で ω_b / ω_w(止まっているとき)
    float yaw_k1;         // その速さによる減り[1/(m/s)]
    float yaw_wn;         // ω_n[rad/s]: 車輪を止めたときの機体の回転の固有角振動数(0 なら機体は車輪とそろって回る)
    float yaw_zeta;       // ζ: その減衰比
    float yaw_noise;      // ε の標準偏差(ω_w に対する割合)
    float yaw_noise_tau_s; // ε の時定数[s]
    // 横のずれのばらつき(記録 22): スリップ角の目標を β_ss = K v ω (1 + ε_β) にする。ε_β は ε と別の1次遅れの雑音
    float slip_noise;      // ε_β の標準偏差
    float slip_noise_tau_s; // ε_β の時定数[s]
    // 横・前の面が壁や柱に当たったとき(記録 22): 当たった点が壁に食い込む向きの速さを、機体の回転への力積で止める
    float contact_e;       // 跳ね返り係数(0 なら食い込む速さを 0 にするだけ)
    float contact_mu;      // 壁に沿ってこする摩擦係数(当たった点の横すべりを止める向きの力積。法線の力積の μ 倍まで)
} PlantParams;

typedef struct {
    // 迷路の上の本当の状態
    double x_mm, y_mm, theta_rad;
    double beta_rad;        // スリップ角(外へ + 。進む向き = θ − β)
    double v_wheel[2];      // 車輪の周りの速さ[mm/s]
    double v_mm_s;          // 機体の並進の速さ
    double omega_rad_s;     // 機体の回転の速さ ω_b(ジャイロが測る)
    double u_body;          // 機体の回転を車輪の速さに直したもの u_b[mm/s]
    double tire_defl_mm;    // タイヤのたわみ δ[mm]
    double omega_wheel_rad_s; // 車輪から見た回る速さ ω_w = (v_R − v_L)/tread
    double yaw_eps;         // ばらつき ε
    double slip_eps;        // 横のずれのばらつき ε_β
    uint32_t rng;           // ばらつきの乱数の状態(Plant_Seed)
    double wheel_dist_mm[2]; // 車輪が回った距離(エンコーダの元)
    // 入力
    float volt[2];          // モーターにかかっている電圧[V]
    bool driving;           // ドライバが有効で、電圧をかけている
} PlantState;

void Plant_DefaultParams(PlantParams *p);
void Plant_Reset(PlantState *s, double x_mm, double y_mm, double theta_rad);
// ばらつきの乱数の種(同じ種なら同じ走り)。Plant_Reset の後に呼ぶ
void Plant_Seed(PlantState *s, uint32_t seed);
// dt_s だけ進める(電圧は s->volt のまま)
void Plant_Step(PlantState *s, const PlantParams *p, double dt_s);
// 機体の回転の慣性の半径の2乗[mm²](並進の重さ 1 あたり。ρ² = s (1 − r_w) (トレッド/2)²。接触の力積に使う)
double Plant_YawRadius2(const PlantParams *p);
// 機体の回る速さ ω_b を d_omega[rad/s] だけ変える(接触の力積。タイヤのたわみはそのまま = 車輪には後からばねで伝わる)
void Plant_AddYawRate(PlantState *s, const PlantParams *p, double d_omega);

#endif
