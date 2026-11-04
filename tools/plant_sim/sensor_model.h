#ifndef SENSOR_MODEL_H_
#define SENSOR_MODEL_H_

// 壁センサーのモデル(記録 2 の案5。記録 13 で実機の SEARCH_SPIN のログに合わせた)。
// 発光部と受光部は上下に重なっているので、受光部の位置から光線を1本飛ばす(docs/plant_sim_design.md 1.6)。
//
//   AD = b + k × exp(−d / λ) × (cos φ)^m + 雑音
//     d: 壁・柱の面までの距離[mm]、φ: 面の法線と光線のなす角
//     b: 壁が見えないときの値
//
// 係数は、最初は logs/search/spin_0001.bin(17 区画で左右に 360° ずつ回ったログ)に合わせた(記録 13)。
// 2026-10-10 16:46 以降に FR の見え方が変わったので、その後の探索のログで b, k, λ を合わせ直した(記録 21)。
// 光線1本なので、光の広がり(柱の横・壁の切れ目)は入っていない。

#include <stdint.h>
#include "plant.h"

enum { SENSOR_L = 0, SENSOR_FL, SENSOR_FR, SENSOR_R, SENSOR_COUNT };

typedef struct {
    double x_mm, y_mm;   // 受光部の位置(機体の座標。x 前、y 左)
    double angle_deg;    // 光軸の向き(前 0°、反時計回り +)
    double b;            // 壁が見えないときの値
    double k;            // 大きさ
    double lambda_mm;    // 距離の減り方(この距離で 1/e になる)
    double m;            // 角度の指数
    double noise_sd;     // 雑音の標準偏差[AD]
    double max_mm;       // これより遠い壁は見えない(b になる)
} SensorParams;

extern SensorParams g_sensor_params[SENSOR_COUNT];
// 最後に SensorModel_Read したときの光線の長さ[mm](当たらなければ max_mm)。表示用
extern double g_sensor_ray_mm[SENSOR_COUNT];

// 既定の値を入れる。seed は雑音の乱数の種
void SensorModel_Init(uint32_t seed);
// 機体の状態から4つの AD 値を出す
void SensorModel_Read(const PlantState *s, uint16_t out[SENSOR_COUNT]);

#endif
