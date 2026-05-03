#ifndef SENSOR_HAL_H
#define SENSOR_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// ==================== 传感器接口定义 ====================

// 温湿度传感器接口
typedef struct {
    bool (*init)(void);
    bool (*read)(float *temperature, float *humidity);
    void (*deinit)(void);
    const char* (*get_name)(void);
} TempHumiditySensor_t;

// 重量传感器接口
typedef struct {
    bool (*init)(void);
    bool (*read)(float *weight);
    bool (*tare)(void);
    bool (*calibrate)(float knownWeight);
    void (*deinit)(void);
    const char* (*get_name)(void);
} WeightSensor_t;

// 振动传感器接口
typedef struct {
    bool (*init)(void);
    bool (*start_sample)(void);
    bool (*stop_sample)(void);
    bool (*get_frequency)(float *frequency);
    uint32_t (*get_count)(void);
    void (*reset_count)(void);
    bool (*is_active)(void);
    void (*deinit)(void);
    const char* (*get_name)(void);
} VibrationSensor_t;

// ==================== 传感器管理器 ====================

typedef struct {
    TempHumiditySensor_t *tempHumidity;
    WeightSensor_t *weight;
    VibrationSensor_t *vibration;
    
    bool tempHumidityInitialized;
    bool weightInitialized;
    bool vibrationInitialized;
} SensorManager_t;

// ==================== 全局传感器实例 ====================

extern TempHumiditySensor_t g_dhtSensor;
extern WeightSensor_t g_hx711Sensor;
extern VibrationSensor_t g_vibrationSensor;
extern SensorManager_t g_sensorManager;

// ==================== 传感器管理器函数 ====================

bool SensorManager_Init(void);
void SensorManager_Deinit(void);

bool SensorManager_ReadAll(SensorData_t *data);
bool SensorManager_ReadTemperature(float *temperature);
bool SensorManager_ReadHumidity(float *humidity);
bool SensorManager_ReadWeight(float *weight);
bool SensorManager_ReadVibration(float *frequency, uint32_t *count);

void SensorManager_PowerOn(void);
void SensorManager_PowerOff(void);
bool SensorManager_CalibrateWeight(float knownWeight);
bool SensorManager_TareWeight(void);

// ==================== 辅助函数 ====================

float CalculateMovingAverage(float *buffer, uint8_t size, float newValue);
float ClampFloat(float value, float minVal, float maxVal);
bool IsValidTemperature(float temp);
bool IsValidHumidity(float humidity);
bool IsValidWeight(float weight);

#endif // SENSOR_HAL_H
