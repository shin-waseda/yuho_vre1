#include "sim_hw.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "main.h"
#include "params.h"
#include "interface/encoder.h"
#include "interface/motor.h"
#include "interface/gyro.h"
#include "interface/sensor.h"
#include "interface/button.h"
#include "interface/led.h"
#include "interface/uart.h"
#include "interface/flash.h"
#include "interface/fault_diag.h"
#include "sim_clock.h"
#include "sensor_model.h"
#include "sim_operator.h"

PlantState g_plant;
PlantParams g_plant_params;

static ContactKind s_contact = CONTACT_NONE;
static uint32_t s_crash_count = 0;

// ---- 壁センサーと電池(interface/sensor.c の代わり) ----
volatile uint16_t ad_r, ad_fr, ad_fl, ad_l, vabt;

static bool s_hand = false;

static uint16_t BatteryRaw(void) {
    double raw = g_plant_params.vbat_v / BATTERY_DIVIDER_RATIO / ADC_VREF_V * ADC_FULL_SCALE;
    if (raw < 0.0) raw = 0.0;
    if (raw > ADC_FULL_SCALE) raw = ADC_FULL_SCALE;
    return (uint16_t)(raw + 0.5);
}

void Sensor_ReadAll(void) {
    // 壁センサー(sensor_model.c。光線で壁までの距離を求める)。手かざしは FL を大きくする。
    uint16_t v[SENSOR_COUNT];
    SensorModel_Read(&g_plant, v);
    ad_l = v[SENSOR_L];
    ad_fl = v[SENSOR_FL];
    ad_fr = v[SENSOR_FR];
    ad_r = v[SENSOR_R];
    bool hand = s_hand || Operator_Hand();
    if (hand && ad_fl < SENSOR_START_THRESHOLD + 200) ad_fl = (uint16_t)(SENSOR_START_THRESHOLD + 200);
    vabt = BatteryRaw();
}

uint16_t Sensor_ReadBatteryRawBlocking(void) {
    return BatteryRaw();
}

void SimHw_SetHand(bool on) {
    s_hand = on;
}

// ---- モーター(interface/motor.c の代わり) ----
static bool s_stby = false;
static int16_t s_pwm_l = 0, s_pwm_r = 0;
static bool s_drive = false; // 方向のピンが立っている(Motor_Stop で下りる)

void Motor_Init(void) {}

void Motor_Enable(void) {
    s_stby = true;
}

void Motor_Disable(void) {
    s_stby = false;
}

static int16_t ClampPwm(int16_t v) {
    if (v > PWM_MAX) return PWM_MAX;
    if (v < -PWM_MAX) return -PWM_MAX;
    return v;
}

void Motor_Drive(int16_t left, int16_t right) {
    s_pwm_l = ClampPwm(left);
    s_pwm_r = ClampPwm(right);
    s_drive = true;
}

void Motor_Stop(void) {
    s_pwm_l = 0;
    s_pwm_r = 0;
    s_drive = false;
}

int16_t SimHw_GetPwmL(void) { return s_pwm_l; }
int16_t SimHw_GetPwmR(void) { return s_pwm_r; }
bool SimHw_MotorEnabled(void) { return s_stby && s_drive; }

void SimHw_PlantTick(void) {
    // duty × 電池電圧 = モーターの電圧(docs/plant_model.md 2.1)。正の PWM で車輪が前へ回ると仮定(実機の配線と同じはず)
    g_plant.driving = s_stby && s_drive;
    g_plant.volt[0] = (float)s_pwm_l / (float)PWM_MAX * g_plant_params.vbat_v;
    g_plant.volt[1] = (float)s_pwm_r / (float)PWM_MAX * g_plant_params.vbat_v;
    Plant_Step(&g_plant, &g_plant_params, CONTROL_DT_S);
    // 壁にめり込んだら押し戻す(車輪はそのまま回るので、押し当てている間は空回りする)
    ContactKind k = World_ResolveContact(&g_plant, &g_plant_params);
    s_contact = k;
    if (k == CONTACT_OTHER) s_crash_count++;
}

ContactKind SimHw_LastContact(void) { return s_contact; }
uint32_t SimHw_CrashCount(void) { return s_crash_count; }

// ---- エンコーダー(interface/encoder.c の代わり) ----
// 車輪が回った距離 → パルス(4逓倍込み)。カウンタは 16bit で折り返す。向きは ENCODER_*_SIGN の逆にかける
// (ファームウェアは「カウンタの差 × SIGN」で前を正にしているので、前に進むとカウンタは SIGN の向きに増える)。
static uint16_t CounterOf(int i) {
    double pulses_per_mm = ENCODER_PULSES_PER_REV / (3.14159265358979 * g_plant_params.wheel_diameter_mm);
    double sign = (i == 0) ? ENCODER_L_SIGN : ENCODER_R_SIGN;
    double c = floor(g_plant.wheel_dist_mm[i] * pulses_per_mm * sign);
    if (i == 1) c += Operator_WheelPulses(); // 人が右の車輪を手で回した分(モード・値を選ぶとき)
    return (uint16_t)(int64_t)c; // 下位 16bit(2 の補数で折り返す)
}

static uint16_t s_last_l = 0, s_last_r = 0;

void Encoder_Init(void) {}

void Encoder_SyncDelta(void) {
    s_last_l = CounterOf(0);
    s_last_r = CounterOf(1);
}

int16_t Encoder_GetDeltaL(void) {
    uint16_t now = CounterOf(0);
    int16_t d = (int16_t)(now - s_last_l);
    s_last_l = now;
    return d;
}

int16_t Encoder_GetDeltaR(void) {
    uint16_t now = CounterOf(1);
    int16_t d = (int16_t)(now - s_last_r);
    s_last_r = now;
    return d;
}

uint16_t Encoder_GetCountR(void) {
    return CounterOf(1);
}

// ---- ジャイロ(interface/gyro.c の代わり) ----
static GyroOffset s_gyro_off = { 0.0f, 0.0f, 0.0f };

void ICM_Init(void) {
    HAL_Delay(10);
    HAL_Delay(10);
    HAL_Delay(10);
    HAL_Delay(1);
}

void ICM_Write(uint8_t reg, uint8_t data) {
    (void)reg;
    (void)data;
}

uint8_t ICM_Read(uint8_t reg) {
    (void)reg;
    return 0x00; // シミュでは意味のない値(main.c が WHO_AM_I を表示に使うだけ)
}

GyroData ICM_ReadGyro(void) {
    // ファームウェアは z_dps = GYRO_Z_SIGN × (raw − offset) / 感度 で読むので、その逆
    double dps = g_plant.omega_rad_s * 180.0 / 3.14159265358979;
    double raw = GYRO_Z_SIGN * dps * GYRO_SENSITIVITY_LSB_PER_DPS + g_plant_params.gyro_offset_lsb;
    if (raw > 32767.0) raw = 32767.0;
    if (raw < -32768.0) raw = -32768.0;
    GyroData g = { 0, 0, (int16_t)lround(raw) };
    return g;
}

void ICM_CalibrateBlocking(uint16_t samples) {
    if (samples == 0) samples = 1;
    HAL_Delay(100);
    int32_t sum_z = 0;
    for (uint16_t i = 0; i < samples; i++) {
        sum_z += ICM_ReadGyro().z;
        HAL_Delay(1);
    }
    s_gyro_off.z = (float)sum_z / samples;
}

GyroOffset ICM_GetOffset(void) {
    return s_gyro_off;
}

// ---- ボタン・LED・UART ----
static bool s_button = false;
static uint8_t s_led_direct = 0;

bool Button_IsPressed(void) {
    Operator_NoteButtonPoll(); // UI で待っているかを「人」が見る
    return s_button || Operator_Button();
}
void SimHw_SetButton(bool pressed) { s_button = pressed; }

void LED_SetShiftPattern(uint16_t pattern) { (void)pattern; }
void LED_SetDirectPattern(uint8_t pattern) { s_led_direct = pattern; }
uint8_t SimHw_GetLedDirect(void) { return s_led_direct; }

void UART_WriteBytes(const uint8_t *data, uint32_t len) {
    (void)data;
    (void)len;
}

// ---- フラッシュ(interface/flash.c の代わり。記録 18) ----
// 実機と同じく、見出し(印 "YMAP"、長さ、各バイトの合計)の後にデータを置く。
// SimHw_SetFlashFile でファイルを決めると、そこに書いて読む(走らせ終えても残るので、探索 → 別の実行で最短走行ができる)。
// 決めなければ、その実行の間だけのメモリ。
#define SIM_FLASH_SIZE  (128u * 1024u)   // 実機のユーザー用セクタ(セクタ 11)の大きさ
#define SIM_FLASH_MAGIC 0x50414D59u      // "YMAP"
static uint8_t s_flash[SIM_FLASH_SIZE];
static bool s_flash_loaded = false;
static const char *s_flash_file = NULL;

void SimHw_SetFlashFile(const char *path) {
    s_flash_file = path;
    s_flash_loaded = false;
}

static void FlashLoad(void) {
    if (s_flash_loaded) return;
    memset(s_flash, 0xFF, sizeof(s_flash)); // 消したフラッシュは 0xFF
    if (s_flash_file != NULL) {
        FILE *f = fopen(s_flash_file, "rb");
        if (f != NULL) {
            size_t n = fread(s_flash, 1, sizeof(s_flash), f);
            (void)n;
            fclose(f);
        }
    }
    s_flash_loaded = true;
}

static uint32_t FlashSum(const uint8_t *p, uint32_t len) {
    uint32_t s = 0;
    for (uint32_t i = 0; i < len; i++) s += p[i];
    return s;
}

bool Flash_WriteUserData(const void *data, uint32_t len) {
    if (len + 16u > SIM_FLASH_SIZE) return false;
    FlashLoad();
    uint32_t h[4] = { SIM_FLASH_MAGIC, len, FlashSum((const uint8_t *)data, len), 0xFFFFFFFFu };
    memset(s_flash, 0xFF, sizeof(s_flash)); // セクタを消す
    memcpy(s_flash, h, sizeof(h));
    memcpy(s_flash + sizeof(h), data, len);
    if (s_flash_file != NULL) {
        FILE *f = fopen(s_flash_file, "wb");
        if (f == NULL) return false;
        bool ok = fwrite(s_flash, 1, sizeof(h) + len, f) == sizeof(h) + len;
        fclose(f);
        return ok;
    }
    return true;
}

bool Flash_ReadUserData(void *data, uint32_t len) {
    FlashLoad();
    uint32_t h[4];
    memcpy(h, s_flash, sizeof(h));
    if (h[0] != SIM_FLASH_MAGIC || h[1] != len) return false;
    if (FlashSum(s_flash + sizeof(h), len) != h[2]) return false;
    memcpy(data, s_flash + sizeof(h), len);
    return true;
}

// ---- 故障の診断(使えないものとして返す。SD は sim_sd.c) ----

static FaultDiagInfo s_fault = { 0 };
void FaultDiag_ReadAtBoot(void) {}
const FaultDiagInfo *FaultDiag_GetBootInfo(void) { return &s_fault; }
void FaultDiag_Print(void) {}
void FaultDiag_HardFault(uint32_t *sp, uint32_t exc_return) {
    (void)sp;
    (void)exc_return;
    abort();
}

// test_mode.c は TIM のレジスタを直接読むのでシミュでは使わない
void TestMode_Run(void) {
    printf("TestMode is not available in plant_sim\r\n");
    SimClock_Stop(2);
}
