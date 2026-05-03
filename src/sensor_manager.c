#include "sensor_hal.h"
#include "config.h"
#include <Arduino.h>

// ==================== 全局实例 ====================

SensorManager_t g_sensorManager = {
    .tempHumidity = &g_dhtSensor,
    .weight = &g_hx711Sensor,
    .vibration = &g_vibrationSensor,
    .tempHumidityInitialized = false,
    .weightInitialized = false,
    .vibrationInitialized = false
};

// ==================== 辅助函数实现 ====================

float ClampFloat(float value, float minVal, float maxVal) {
    if (value < minVal) return minVal;
    if (value > maxVal) return maxVal;
    return value;
}

bool IsValidTemperature(float temp) {
    return (temp >= -40.0f && temp <= 80.0f);
}

bool IsValidHumidity(float humidity) {
    return (humidity >= 0.0f && humidity <= 100.0f);
}

bool IsValidWeight(float weight) {
    return (weight >= -10.0f && weight <= MAX_WEIGHT_KG);
}

float CalculateMovingAverage(float *buffer, uint8_t size, float newValue) {
    if (buffer == NULL || size == 0) {
        return newValue;
    }
    
    // 移动缓冲区
    for (uint8_t i = 0; i < size - 1; i++) {
        buffer[i] = buffer[i + 1];
    }
    buffer[size - 1] = newValue;
    
    // 计算平均值
    float sum = 0.0f;
    for (uint8_t i = 0; i < size; i++) {
        sum += buffer[i];
    }
    
    return sum / (float)size;
}

// ==================== 传感器管理器实现 ====================

bool SensorManager_Init(void) {
    DEBUG_PRINTLN("Initializing sensor manager...");
    
    // 初始化温湿度传感器
    if (g_sensorManager.tempHumidity != NULL) {
        g_sensorManager.tempHumidityInitialized = g_sensorManager.tempHumidity->init();
        DEBUG_PRINTF("Temperature/Humidity sensor: %s\n", 
                     g_sensorManager.tempHumidityInitialized ? "OK" : "FAILED");
    }
    
    // 初始化重量传感器
    if (g_sensorManager.weight != NULL) {
        g_sensorManager.weightInitialized = g_sensorManager.weight->init();
        DEBUG_PRINTF("Weight sensor: %s\n", 
                     g_sensorManager.weightInitialized ? "OK" : "FAILED");
    }
    
    // 初始化振动传感器
    if (g_sensorManager.vibration != NULL) {
        g_sensorManager.vibrationInitialized = g_sensorManager.vibration->init();
        DEBUG_PRINTF("Vibration sensor: %s\n", 
                     g_sensorManager.vibrationInitialized ? "OK" : "FAILED");
    }
    
    // 至少有一个传感器初始化成功才算成功
    bool success = g_sensorManager.tempHumidityInitialized || 
                   g_sensorManager.weightInitialized || 
                   g_sensorManager.vibrationInitialized;
    
    DEBUG_PRINTF("Sensor manager initialization: %s\n", success ? "COMPLETE" : "FAILED");
    
    return success;
}

void SensorManager_Deinit(void) {
    DEBUG_PRINTLN("Deinitializing sensor manager...");
    
    if (g_sensorManager.tempHumidity != NULL && g_sensorManager.tempHumidityInitialized) {
        g_sensorManager.tempHumidity->deinit();
        g_sensorManager.tempHumidityInitialized = false;
    }
    
    if (g_sensorManager.weight != NULL && g_sensorManager.weightInitialized) {
        g_sensorManager.weight->deinit();
        g_sensorManager.weightInitialized = false;
    }
    
    if (g_sensorManager.vibration != NULL && g_sensorManager.vibrationInitialized) {
        g_sensorManager.vibration->deinit();
        g_sensorManager.vibrationInitialized = false;
    }
    
    DEBUG_PRINTLN("Sensor manager deinitialized");
}

void SensorManager_PowerOn(void) {
    DEBUG_PRINTLN("Powering on sensors...");
    
    // 重新初始化传感器
    SensorManager_Init();
}

void SensorManager_PowerOff(void) {
    DEBUG_PRINTLN("Powering off sensors...");
    SensorManager_Deinit();
}

bool SensorManager_ReadTemperature(float *temperature) {
    if (temperature == NULL) return false;
    
    if (!g_sensorManager.tempHumidityInitialized || g_sensorManager.tempHumidity == NULL) {
        *temperature = 0.0f;
        return false;
    }
    
    float humidity;
    return g_sensorManager.tempHumidity->read(temperature, &humidity);
}

bool SensorManager_ReadHumidity(float *humidity) {
    if (humidity == NULL) return false;
    
    if (!g_sensorManager.tempHumidityInitialized || g_sensorManager.tempHumidity == NULL) {
        *humidity = 0.0f;
        return false;
    }
    
    float temperature;
    return g_sensorManager.tempHumidity->read(&temperature, humidity);
}

bool SensorManager_ReadWeight(float *weight) {
    if (weight == NULL) return false;
    
    if (!g_sensorManager.weightInitialized || g_sensorManager.weight == NULL) {
        *weight = 0.0f;
        return false;
    }
    
    return g_sensorManager.weight->read(weight);
}

bool SensorManager_ReadVibration(float *frequency, uint32_t *count) {
    if (!g_sensorManager.vibrationInitialized || g_sensorManager.vibration == NULL) {
        if (frequency != NULL) *frequency = 0.0f;
        if (count != NULL) *count = 0;
        return false;
    }
    
    bool freqSuccess = true;
    if (frequency != NULL) {
        freqSuccess = g_sensorManager.vibration->get_frequency(frequency);
    }
    
    if (count != NULL) {
        *count = g_sensorManager.vibration->get_count();
    }
    
    return freqSuccess;
}

bool SensorManager_ReadAll(SensorData_t *data) {
    if (data == NULL) return false;
    
    // 初始化数据
    memset(data, 0, sizeof(SensorData_t));
    
    bool tempSuccess = SensorManager_ReadTemperature(&data->temperature);
    bool humSuccess = SensorManager_ReadHumidity(&data->humidity);
    bool weightSuccess = SensorManager_ReadWeight(&data->weight);
    bool vibSuccess = SensorManager_ReadVibration(&data->vibrationFrequency, &data->vibrationCount);
    
    // 添加时间戳
    data->timestamp = millis();
    
    DEBUG_PRINTLN("--- Sensor Read Complete ---");
    DEBUG_PRINTF("Temperature: %.2f C (%s)\n", data->temperature, tempSuccess ? "OK" : "FAIL");
    DEBUG_PRINTF("Humidity: %.2f %% (%s)\n", data->humidity, humSuccess ? "OK" : "FAIL");
    DEBUG_PRINTF("Weight: %.3f kg (%s)\n", data->weight, weightSuccess ? "OK" : "FAIL");
    DEBUG_PRINTF("Vibration: %.2f Hz, Count: %u (%s)\n", 
                 data->vibrationFrequency, data->vibrationCount, vibSuccess ? "OK" : "FAIL");
    
    return tempSuccess || humSuccess || weightSuccess || vibSuccess;
}

bool SensorManager_CalibrateWeight(float knownWeight) {
    if (!g_sensorManager.weightInitialized || g_sensorManager.weight == NULL) {
        return false;
    }
    
    return g_sensorManager.weight->calibrate(knownWeight);
}

bool SensorManager_TareWeight(void) {
    if (!g_sensorManager.weightInitialized || g_sensorManager.weight == NULL) {
        return false;
    }
    
    return g_sensorManager.weight->tare();
}
