#ifndef INC_GYRO_H_
#define INC_GYRO_H_

#include "global.h"
#include "params.h"



typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} GyroData;

// X/Y/Zの生値をバースト読み出しで1回のSPI通信にまとめて取得する。
// TIM6割り込み開始後はISR(App_ControlTick)だけが呼ぶこと。
// メインループから同時に呼ぶとSPIを取り合う(値はApp_GetGyroRaw()で読む)。
GyroData Gyro_ReadGyro(void);

// 加速度とジャイロの生値(センサーの軸)
typedef struct {
    GyroData accel; // [LSB](ACCEL_SENSITIVITY_LSB_PER_G で g に直す)
    GyroData gyro;  // [LSB]
} ImuData;

// 加速度 X/Y/Z とジャイロ X/Y/Z を、ACCEL_DATA_X1 から 12byte の1回のバースト読み出しで取得する。
// 呼んでよい所は Gyro_ReadGyro と同じ(TIM6割り込み開始後は ISR だけ)。
ImuData Gyro_ReadImu(void);

// 静止時の生値の平均(ゼロ点オフセット)[LSB]。
typedef struct {
    float x;
    float y;
    float z;
} GyroOffset;

// 静止状態でsamples回(1ms間隔)読んで平均し、オフセットとして保持する。
// 機体を動かさないこと。TIM6割り込み開始前(Gyro_Init()直後)専用。
void Gyro_CalibrateBlocking(uint16_t samples);
GyroOffset Gyro_GetOffset(void);

void Gyro_Init(void);
// WHO_AM_I の値(つながっているかの確かめ用。値は部品による)
uint8_t Gyro_WhoAmI(void);

#endif
