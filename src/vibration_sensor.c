#include "sensor_hal.h"
#include "config.h"
#include <Arduino.h>

// ==================== 压电振动传感器实现 ====================

#define VIBRATION_MIN_FREQ        10.0f
#define VIBRATION_MAX_FREQ        1000.0f
#define ZERO_CROSSING_THRESHOLD   10

static bool g_vibrationInitialized = false;
static volatile bool g_isSampling = false;
static volatile uint32_t g_vibrationCount = 0;
static volatile uint32_t g_sampleIndex = 0;
static unsigned long g_sampleStartTime = 0;
static unsigned long g_lastVibrationTime = 0;

static int16_t g_sampleBuffer[VIBRATION_BUFFER_SIZE];
static uint32_t g_zeroCrossings = 0;
static int16_t g_lastSample = 0;

void IRAM_ATTR Vibration_ISR(void);

static void Vibration_ResetBuffer(void) {
    for (int i = 0; i < VIBRATION_BUFFER_SIZE; i++) {
        g_sampleBuffer[i] = 0;
    }
    g_sampleIndex = 0;
    g_zeroCrossings = 0;
    g_lastSample = 0;
}

static bool Vibration_Init(void) {
    // 配置振动传感器输入引脚
    pinMode(VIBRATION_SENSOR_PIN, INPUT);
    
    // 配置状态LED引脚
    if (VIBRATION_LED_PIN != 0) {
        pinMode(VIBRATION_LED_PIN, OUTPUT);
        digitalWrite(VIBRATION_LED_PIN, LOW);
    }
    
    // 复位状态
    g_vibrationInitialized = true;
    g_isSampling = false;
    g_vibrationCount = 0;
    
    Vibration_ResetBuffer();
    
    DEBUG_PRINTLN("Vibration sensor initialized");
    DEBUG_PRINTF("Sample rate: %d Hz, Buffer size: %d\n", 
                 VIBRATION_SAMPLE_RATE_HZ, VIBRATION_BUFFER_SIZE);
    
    return true;
}

static bool Vibration_StartSample(void) {
    if (!g_vibrationInitialized) {
        return false;
    }
    
    g_isSampling = true;
    g_sampleStartTime = millis();
    Vibration_ResetBuffer();
    
    // 点亮状态LED
    if (VIBRATION_LED_PIN != 0) {
        digitalWrite(VIBRATION_LED_PIN, HIGH);
    }
    
    DEBUG_PRINTLN("Vibration sampling started");
    return true;
}

static bool Vibration_StopSample(void) {
    if (!g_vibrationInitialized) {
        return false;
    }
    
    g_isSampling = false;
    
    // 熄灭状态LED
    if (VIBRATION_LED_PIN != 0) {
        digitalWrite(VIBRATION_LED_PIN, LOW);
    }
    
    DEBUG_PRINTLN("Vibration sampling stopped");
    DEBUG_PRINTF("Samples collected: %d, Zero crossings: %d, Count: %d\n",
                 g_sampleIndex, g_zeroCrossings, g_vibrationCount);
    
    return true;
}

static bool Vibration_IsActive(void) {
    return g_isSampling;
}

static uint32_t Vibration_GetCount(void) {
    return g_vibrationCount;
}

static void Vibration_ResetCount(void) {
    g_vibrationCount = 0;
    DEBUG_PRINTLN("Vibration count reset");
}

void IRAM_ATTR Vibration_ISR(void) {
    if (!g_isSampling) return;
    
    int16_t sample = analogRead(VIBRATION_SENSOR_PIN) - 512;
    
    // 检测过零点
    if ((g_lastSample > 0 && sample <= 0) || (g_lastSample < 0 && sample >= 0)) {
        g_zeroCrossings++;
    }
    
    // 检测振动事件 (超过阈值)
    if (abs(sample) > VIBRATION_DETECT_THRESHOLD) {
        g_vibrationCount++;
    }
    
    // 存储样本
    if (g_sampleIndex < VIBRATION_BUFFER_SIZE) {
        g_sampleBuffer[g_sampleIndex] = sample;
        g_sampleIndex++;
    }
    
    g_lastSample = sample;
}

static float Vibration_CalculateFrequency(void) {
    if (g_sampleIndex < 2) {
        return 0.0f;
    }
    
    unsigned long sampleDuration = millis() - g_sampleStartTime;
    if (sampleDuration == 0) {
        return 0.0f;
    }
    
    // 方法1: 基于过零点计算频率
    // 每个完整周期有2个过零点 (正->负 和 负->正)
    float freqFromZeroCrossing = (float)g_zeroCrossings / (2.0f * (float)sampleDuration / 1000.0f);
    
    // 方法2: 基于采样率和样本数估算
    // 简单的时域分析 - 计算平均周期
    float freqFromPeriod = 0.0f;
    uint16_t cycleCount = 0;
    int16_t lastVal = g_sampleBuffer[0];
    
    for (int i = 1; i < g_sampleIndex; i++) {
        int16_t currentVal = g_sampleBuffer[i];
        // 检测正向过零点
        if (lastVal < 0 && currentVal >= 0) {
            cycleCount++;
        }
        lastVal = currentVal;
    }
    
    if (cycleCount > 0 && sampleDuration > 0) {
        freqFromPeriod = (float)cycleCount * 1000.0f / (float)sampleDuration;
    }
    
    // 取加权平均
    float frequency = (freqFromZeroCrossing + freqFromPeriod) / 2.0f;
    
    // 频率范围限制
    if (frequency < VIBRATION_MIN_FREQ || frequency > VIBRATION_MAX_FREQ) {
        DEBUG_PRINTF("Vibration frequency out of range: %.2f Hz\n", frequency);
        return 0.0f;
    }
    
    DEBUG_PRINTF("Vibration frequency: zero-cross=%.2fHz, period=%.2fHz, avg=%.2fHz\n",
                 freqFromZeroCrossing, freqFromPeriod, frequency);
    
    return frequency;
}

static bool Vibration_GetFrequency(float *frequency) {
    if (!g_vibrationInitialized || frequency == NULL) {
        return false;
    }
    
    // 检查是否有足够的样本
    if (g_sampleIndex < 10) {
        *frequency = 0.0f;
        return false;
    }
    
    *frequency = Vibration_CalculateFrequency();
    
    // 数据有效性检查
    if (*frequency < VIBRATION_MIN_FREQ || *frequency > VIBRATION_MAX_FREQ) {
        DEBUG_PRINTF("Invalid vibration frequency: %.2f Hz\n", *frequency);
        return false;
    }
    
    return true;
}

static void Vibration_Deinit(void) {
    g_isSampling = false;
    g_vibrationInitialized = false;
    
    // 熄灭LED
    if (VIBRATION_LED_PIN != 0) {
        digitalWrite(VIBRATION_LED_PIN, LOW);
    }
    
    DEBUG_PRINTLN("Vibration sensor deinitialized");
}

static const char* Vibration_GetName(void) {
    return "Piezoelectric Vibration Sensor";
}

// ==================== 振动活跃度分析 ====================

uint8_t Vibration_GetActivityLevel(void) {
    uint32_t count = g_vibrationCount;
    
    if (count >= ACTIVITY_HIGH_THRESHOLD) {
        return 2;  // 高活跃性
    } else if (count >= ACTIVITY_MEDIUM_THRESHOLD) {
        return 1;  // 中等活跃性
    } else if (count >= ACTIVITY_LOW_THRESHOLD) {
        return 0;  // 低活跃性
    }
    return 0;
}

const char* Vibration_GetActivityLevelString(void) {
    uint8_t level = Vibration_GetActivityLevel();
    switch (level) {
        case 0: return "LOW";
        case 1: return "MEDIUM";
        case 2: return "HIGH";
        default: return "UNKNOWN";
    }
}

// ==================== 全局实例 ====================

VibrationSensor_t g_vibrationSensor = {
    .init = Vibration_Init,
    .start_sample = Vibration_StartSample,
    .stop_sample = Vibration_StopSample,
    .get_frequency = Vibration_GetFrequency,
    .get_count = Vibration_GetCount,
    .reset_count = Vibration_ResetCount,
    .is_active = Vibration_IsActive,
    .deinit = Vibration_Deinit,
    .get_name = Vibration_GetName
};
