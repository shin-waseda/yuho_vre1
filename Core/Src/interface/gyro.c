#include "main.h"
#include "spi.h" // hspi2 の宣言
#include "interface/gyro.h"

// ICM-42605 のレジスタ
#define ICM_WHO_AM_I     0x75
#define ICM_PWR_MGMT0    0x4E
#define ICM_GYRO_CONFIG0 0x4F
#define ICM_ACCEL_CONFIG0 0x50
#define ICM_ACCEL_X_H    0x1F // ACCEL_DATA_X1。続けて Y・Z、そのあと GYRO_DATA_X1(0x25)が並ぶ
#define ICM_GYRO_X_H     0x25
#define ICM_GYRO_Y_H     0x27
#define ICM_GYRO_Z_H     0x29

static void ICM_Write(uint8_t reg, uint8_t data);
static uint8_t ICM_Read(uint8_t reg);

static GyroOffset s_offset = { 0.0f, 0.0f, 0.0f };

// 設定変更直後の出力が安定するまでの待ち[ms](データシート値は未確認、余裕を持たせた値)
#define ICM_CALIB_SETTLE_MS 100

void Gyro_Init(void) {
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
    HAL_Delay(10);

    // ソフトリセット
    ICM_Write(0x11, 0x01);
    HAL_Delay(10);

    // ジャイロ+加速度 有効化
    ICM_Write(ICM_PWR_MGMT0, 0x0F);
    HAL_Delay(10);

    // ジャイロ ±2000dps / ODR 4kHz (divergence_v3と同じ設定値)
    ICM_Write(ICM_GYRO_CONFIG0, 0x04);
    HAL_Delay(1);

    // 加速度 ±8g / ODR 1kHz(ACCEL_FS_SEL = 001、ACCEL_ODR = 0110。1kHz で読むので ODR も 1kHz にした)。
    // 部品は ICM-42605(WHO_AM_I = 0x42、2026-10-30 に実機で確かめた)。値の意味は ICM-42688-P と同じ並びという記憶から決めた
    // (ICM-42605 のデータシートの ACCEL_CONFIG0 と、実機の読み返しでは確かめていない)。yuho-sysid から写した(2026-11-04)
    ICM_Write(ICM_ACCEL_CONFIG0, 0x26);
    HAL_Delay(1);
}

static void ICM_Write(uint8_t reg, uint8_t data) {
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
    uint8_t buf[2] = {reg & 0x7F, data};
    HAL_SPI_Transmit(&hspi2, buf, 2, 10);
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
}

static uint8_t ICM_Read(uint8_t reg) {
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
    uint8_t tx = reg | 0x80;
    uint8_t rx = 0;
    HAL_SPI_Transmit(&hspi2, &tx, 1, 10);
    HAL_SPI_Receive(&hspi2, &rx, 1, 10);
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);
    return rx;
}

uint8_t Gyro_WhoAmI(void) {
    return ICM_Read(ICM_WHO_AM_I);
}

// 先頭アドレス(GYRO_DATA_X1)から6byte連続で読む(アドレス自動インクリメント)。
GyroData Gyro_ReadGyro(void) {
    uint8_t tx = ICM_GYRO_X_H | 0x80;
    uint8_t rx[6] = {0};

    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi2, &tx, 1, 10);
    HAL_SPI_Receive(&hspi2, rx, 6, 10);
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);

    GyroData g;
    g.x = (int16_t)((uint16_t)rx[0] << 8 | rx[1]);
    g.y = (int16_t)((uint16_t)rx[2] << 8 | rx[3]);
    g.z = (int16_t)((uint16_t)rx[4] << 8 | rx[5]);
    return g;
}

// ACCEL_DATA_X1 から 12byte(加速度 X/Y/Z、ジャイロ X/Y/Z)を連続で読む
ImuData Gyro_ReadImu(void) {
    uint8_t tx = ICM_ACCEL_X_H | 0x80;
    uint8_t rx[12] = {0};

    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi2, &tx, 1, 10);
    HAL_SPI_Receive(&hspi2, rx, 12, 10);
    HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);

    ImuData d;
    d.accel.x = (int16_t)((uint16_t)rx[0] << 8 | rx[1]);
    d.accel.y = (int16_t)((uint16_t)rx[2] << 8 | rx[3]);
    d.accel.z = (int16_t)((uint16_t)rx[4] << 8 | rx[5]);
    d.gyro.x = (int16_t)((uint16_t)rx[6] << 8 | rx[7]);
    d.gyro.y = (int16_t)((uint16_t)rx[8] << 8 | rx[9]);
    d.gyro.z = (int16_t)((uint16_t)rx[10] << 8 | rx[11]);
    return d;
}

void Gyro_CalibrateBlocking(uint16_t samples) {
    if (samples == 0) samples = 1;

    HAL_Delay(ICM_CALIB_SETTLE_MS);

    int32_t sum_x = 0, sum_y = 0, sum_z = 0;
    for (uint16_t i = 0; i < samples; i++) {
        GyroData g = Gyro_ReadGyro();
        sum_x += g.x;
        sum_y += g.y;
        sum_z += g.z;
        HAL_Delay(1);
    }

    s_offset.x = (float)sum_x / samples;
    s_offset.y = (float)sum_y / samples;
    s_offset.z = (float)sum_z / samples;
}

GyroOffset Gyro_GetOffset(void) {
    return s_offset;
}
