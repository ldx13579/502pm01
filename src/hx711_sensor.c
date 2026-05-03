#include "sensor_hal.h"
#include "config.h"
#include <Arduino.h>

// ==================== HX711重量传感器实现 ====================

#define HX711_TIMEOUT_US      100000
#define HX711_GAIN_128        1
#define HX711_GAIN_64         3
#define HX711_GAIN_32         2

static bool g_hx711Initialized = false;
static long g_hx711Offset = HX711_OFFSET;
static float g_hx711Scale = HX711_CALIBRATION_FACTOR;
static uint8_t g_hx711Gain = HX711_GAIN_128;

static long HX711_ReadRaw(void);
static long HX711_ReadAverage(uint8_t times);
static void HX711_SetGain(uint8_t gain);

static void HX711_SetGain(uint8_t gain) {
    switch (gain) {
        case 128:
            g_hx711Gain = HX711_GAIN_128;
            break;
        case 64:
            g_hx711Gain = HX711_GAIN_64;
            break;
        case 32:
            g_hx711Gain = HX711_GAIN_32;
            break;
        default:
            g_hx711Gain = HX711_GAIN_128;
            break;
    }
}

static long HX711_ReadRaw(void) {
    if (!g_hx711Initialized) {
        return 0;
    }
    
    // 等待数据准备好 (DOUT为低电平)
    unsigned long timeout = micros();
    while (digitalRead(HX711_DOUT_PIN) == HIGH) {
        if (micros() - timeout > HX711_TIMEOUT_US) {
            DEBUG_PRINTLN("HX711 timeout waiting for ready");
            return 0;
        }
        yield();
    }
    
    // 读取24位数据
    long value = 0;
    uint8_t data[3] = {0};
    
    noInterrupts();
    
    for (int i = 0; i < 24; i++) {
        digitalWrite(HX711_SCK_PIN, HIGH);
        delayMicroseconds(1);
        
        data[2 - i / 8] <<= 1;
        if (digitalRead(HX711_DOUT_PIN)) {
            data[2 - i / 8] |= 1;
        }
        
        digitalWrite(HX711_SCK_PIN, LOW);
        delayMicroseconds(1);
    }
    
    // 设置增益并完成最后一个时钟周期
    for (int i = 0; i < g_hx711Gain; i++) {
        digitalWrite(HX711_SCK_PIN, HIGH);
        delayMicroseconds(1);
        digitalWrite(HX711_SCK_PIN, LOW);
        delayMicroseconds(1);
    }
    
    interrupts();
    
    // 转换24位有符号数
    value = (long)data[2] << 16 | (long)data[1] << 8 | data[0];
    
    // 处理符号位 (24位补码)
    if (value & 0x800000) {
        value |= 0xFF000000;
    }
    
    return value;
}

static long HX711_ReadAverage(uint8_t times) {
    if (times == 0) return 0;
    
    long sum = 0;
    uint8_t validReads = 0;
    
    for (uint8_t i = 0; i < times; i++) {
        long value = HX711_ReadRaw();
        if (value != 0) {
            sum += value;
            validReads++;
        }
        delay(10);
    }
    
    if (validReads == 0) {
        return 0;
    }
    
    return sum / validReads;
}

static bool HX711_Init(void) {
    pinMode(HX711_DOUT_PIN, INPUT_PULLUP);
    pinMode(HX711_SCK_PIN, OUTPUT);
    digitalWrite(HX711_SCK_PIN, LOW);
    
    g_hx711Initialized = true;
    HX711_SetGain(128);
    
    // 执行几次读取以稳定传感器
    for (int i = 0; i < 3; i++) {
        HX711_ReadRaw();
        delay(100);
    }
    
    DEBUG_PRINTLN("HX711 initialized");
    DEBUG_PRINTF("HX711 offset: %ld, scale: %.2f\n", g_hx711Offset, g_hx711Scale);
    
    return true;
}

static bool HX711_Read(float *weight) {
    if (!g_hx711Initialized || weight == NULL) {
        return false;
    }
    
    long rawValue = HX711_ReadAverage(WEIGHT_SAMPLE_COUNT);
    
    if (rawValue == 0) {
        DEBUG_PRINTLN("HX711 read failed");
        return false;
    }
    
    // 计算重量: (rawValue - offset) / scale
    float calculatedWeight = ((float)(rawValue - g_hx711Offset)) / g_hx711Scale;
    
    // 数据有效性检查
    if (IsValidWeight(calculatedWeight)) {
        *weight = calculatedWeight;
        DEBUG_PRINTF("HX711 read: raw=%ld, weight=%.2f kg\n", rawValue, calculatedWeight);
        return true;
    } else {
        DEBUG_PRINTF("HX711 invalid weight: %.2f kg\n", calculatedWeight);
        return false;
    }
}

static bool HX711_Tare(void) {
    if (!g_hx711Initialized) {
        return false;
    }
    
    DEBUG_PRINTLN("HX711 taring...");
    
    // 读取当前值作为新的零点
    long average = HX711_ReadAverage(10);
    if (average == 0) {
        DEBUG_PRINTLN("HX711 tare failed");
        return false;
    }
    
    g_hx711Offset = average;
    DEBUG_PRINTF("HX711 new offset: %ld\n", g_hx711Offset);
    
    return true;
}

static bool HX711_Calibrate(float knownWeight) {
    if (!g_hx711Initialized || knownWeight <= 0) {
        return false;
    }
    
    DEBUG_PRINTF("HX711 calibrating with known weight: %.2f kg\n", knownWeight);
    
    // 确保已去皮
    if (!HX711_Tare()) {
        return false;
    }
    
    // 放置已知重量后读取
    delay(2000);  // 等待稳定
    
    long average = HX711_ReadAverage(10);
    if (average == 0) {
        DEBUG_PRINTLN("HX711 calibration read failed");
        return false;
    }
    
    // 计算新的缩放系数
    g_hx711Scale = (float)(average - g_hx711Offset) / knownWeight;
    
    DEBUG_PRINTF("HX711 new scale: %.2f\n", g_hx711Scale);
    
    return true;
}

static void HX711_Deinit(void) {
    // 让HX711进入掉电模式 (SCK保持高电平)
    digitalWrite(HX711_SCK_PIN, HIGH);
    delayMicroseconds(60);
    
    g_hx711Initialized = false;
    DEBUG_PRINTLN("HX711 deinitialized (power down)");
}

static const char* HX711_GetName(void) {
    return "HX711 Weight Sensor";
}

// ==================== 校准参数存储/读取 ====================
// 注意: 在实际应用中，这些参数应该存储在EEPROM或Flash中

void HX711_SaveCalibration(void) {
    // TODO: 实现EEPROM存储
    DEBUG_PRINTF("HX711 calibration saved: offset=%ld, scale=%.2f\n", 
                 g_hx711Offset, g_hx711Scale);
}

void HX711_LoadCalibration(void) {
    // TODO: 实现EEPROM读取
    g_hx711Offset = HX711_OFFSET;
    g_hx711Scale = HX711_CALIBRATION_FACTOR;
    DEBUG_PRINTF("HX711 calibration loaded: offset=%ld, scale=%.2f\n", 
                 g_hx711Offset, g_hx711Scale);
}

// ==================== 全局实例 ====================

WeightSensor_t g_hx711Sensor = {
    .init = HX711_Init,
    .read = HX711_Read,
    .tare = HX711_Tare,
    .calibrate = HX711_Calibrate,
    .deinit = HX711_Deinit,
    .get_name = HX711_GetName
};
