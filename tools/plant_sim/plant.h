#ifndef PLANT_H_
#define PLANT_H_

// 本当の機体のモデル(記録 2 の案4)。
// 値は params.h と別に持つ(params.h は「制御が思っている機体」)。最初は params.h と同じ値から始める。
// 座標: 原点は4輪の接地点の真ん中。x 前、y 左、θ 反時計回り(docs/plant_sim_design.md 1.6)。
// 迷路の上の位置(x_mm, y_mm, theta_rad)は「迷路の座標」で持つ(原点は Plant_Reset で決める)。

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
    float tread_mm;       // 実効のトレッド(回転の速さ = (v_R − v_L) / tread)
    float wheel_diameter_mm; // 実際のタイヤの直径(エンコーダのパルスへの換算)
    float slip_k;         // スリップ角 β = K v[m/s] ω[rad/s](1次遅れ)
    float slip_c_s;       // スリップ角の時定数[s](0 なら遅れなし)
    float vbat_v;         // 電池の電圧[V](一定)
    float gyro_offset_lsb; // ジャイロの Z のゼロ点[LSB]
    uint32_t substeps;    // 1ms を何回に分けて積分するか
} PlantParams;

typedef struct {
    // 迷路の上の本当の状態
    double x_mm, y_mm, theta_rad;
    double beta_rad;        // スリップ角(外へ + 。進む向き = θ − β)
    double v_wheel[2];      // 車輪の周りの速さ[mm/s]
    double v_mm_s;          // 機体の並進の速さ
    double omega_rad_s;     // 機体の回転の速さ
    double wheel_dist_mm[2]; // 車輪が回った距離(エンコーダの元)
    // 入力
    float volt[2];          // モーターにかかっている電圧[V]
    bool driving;           // ドライバが有効で、電圧をかけている
} PlantState;

void Plant_DefaultParams(PlantParams *p);
void Plant_Reset(PlantState *s, double x_mm, double y_mm, double theta_rad);
// dt_s だけ進める(電圧は s->volt のまま)
void Plant_Step(PlantState *s, const PlantParams *p, double dt_s);

#endif
