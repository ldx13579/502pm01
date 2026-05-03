#include "sensor_hal.h"
#include "config.h"
#include "fft_analyzer.h"
#include <Arduino.h>
#include <user_interface.h>

// ==================== 压电振动传感器实现 (带FFT分析) ====================

#define VIBRATION_MIN_FREQ        50.0f
#define VIBRATION_MAX_FREQ        400.0f
#define ZERO_CROSSING_THRESHOLD   10
#define ADC_SAMPLE_INTERVAL_US    (1000000 / FFT_SAMPLE_RATE)  // 采样间隔微秒

// ESP8266 Timer1 配置
#define TIMER1_FREQ               FFT_SAMPLE_RATE
#define TIMER1_RELOAD             (80000000UL / TIMER1_FREQ)  // 80MHz CPU时钟

static bool g_vibrationInitialized = false;
static volatile bool g_isSampling = false;
static volatile bool g_useFFT = true;
static volatile uint32_t g_vibrationCount = 0;
static volatile uint32_t g_sampleIndex = 0;
static unsigned long g_sampleStartTime = 0;

static volatile int16_t g_sampleBuffer[VIBRATION_BUFFER_SIZE];
static volatile uint32_t g_zeroCrossings = 0;
static volatile int16_t g_lastSample = 0;
static float g_lastFFTFrequency = 0.0f;
static float g_lastFFTEnergy = 0.0f;
static float g_lastSwarmRisk = 0.0f;
static float g_lastActivityScore = 0.0f;

static unsigned long g_lastSampleTime = 0;
static bool g_timerEnabled = false;

void IRAM_ATTR Vibration_TimerISR(void);
static void Vibration_EnableTimerInterrupt(void);
static void Vibration_DisableTimerInterrupt(void);

// ==================== 定时器中断服务程序 (IRAM_ATTR放在RAM中) ====================

void IRAM_ATTR Vibration_TimerISR(void) {
    if (!g_isSampling) return;
    
    // 在中断中读取ADC值
    // 注意: ESP8266的analogRead在中断中可能不稳定
    // 实际项目中可能需要使用更底层的ADC API
    
    int16_t rawValue = system_adc_read();
    int16_t sample = rawValue - 512;  // 移除直流偏置
    
    // 实时写入FFT输入数组 (直接写入g_fftBuffer.raw)
    if (g_sampleIndex < FFT_SAMPLE_COUNT) {
        g_fftBuffer.raw[g_sampleIndex] = sample;
        g_sampleIndex++;
    }
    
    // 同时写入传统缓冲区
    if (g_sampleIndex < VIBRATION_BUFFER_SIZE) {
        g_sampleBuffer[g_sampleIndex - 1] = sample;
    }
    
    // 过零点检测
    if ((g_lastSample > 0 && sample <= 0) || (g_lastSample < 0 && sample >= 0)) {
        g_zeroCrossings++;
    }
    
    // 振动事件检测
    if (abs(sample) > VIBRATION_DETECT_THRESHOLD) {
        g_vibrationCount++;
    }
    
    g_lastSample = sample;
    
    // 检查缓冲区是否已满
    if (g_sampleIndex >= FFT_SAMPLE_COUNT) {
        g_fftBuffer.isReady = true;
        // 注意: 中断中不能执行FFT计算，需要在主循环中处理
    }
}

// ==================== 定时器中断控制 ====================

static void Vibration_EnableTimerInterrupt(void) {
    if (g_timerEnabled) return;
    
    DEBUG_PRINTLN("Enabling timer1 interrupt for ADC sampling...");
    
    // 配置Timer1
    // Timer1 是一个23位计数器，运行在80MHz (除以1或16)
    
    // 停止Timer1
    timer1_disable();
    
    // 附加中断服务程序
    timer1_attachInterrupt(Vibration_TimerISR);
    
    // 设置自动重装模式
    // FRC1_LOAD = reload值, FRC1_COUNT = 当前计数值
    // 计数到0时产生中断，然后自动重装
    
    // 设置Timer1预分频器: TIM_DIV1 (80MHz) 或 TIM_DIV16 (5MHz)
    // 对于200Hz采样率，使用TIM_DIV16 (5MHz)更合适
    // reload = 5000000 / 200 = 25000
    
    uint32_t reloadValue = TIMER1_RELOAD;
    
    timer1_enable(TIM_DIV16, TIM_EDGE, TIM_LOOP);
    timer1_write(reloadValue);
    
    g_timerEnabled = true;
    
    DEBUG_PRINTF("Timer1 enabled: reload=%u, freq=%d Hz\n",
                 reloadValue, TIMER1_FREQ);
}

static void Vibration_DisableTimerInterrupt(void) {
    if (!g_timerEnabled) return;
    
    DEBUG_PRINTLN("Disabling timer1 interrupt...");
    
    timer1_disable();
    g_timerEnabled = false;
    
    DEBUG_PRINTLN("Timer1 disabled");
}

// ==================== 精确ADC采样控制 ====================

static bool Vibration_StartPreciseSampling(void) {
    DEBUG_PRINTLN("Starting precise ADC sampling for FFT...");
    
    // 初始化FFT分析器
    FFT_Init();
    
    // 启动FFT采样
    if (!FFT_StartSampling()) {
        DEBUG_PRINTLN("Failed to start FFT sampling");
        return false;
    }
    
    g_sampleStartTime = micros();
    g_lastSampleTime = g_sampleStartTime;
    
    // 启用定时器中断进行ADC采样
    Vibration_EnableTimerInterrupt();
    
    DEBUG_PRINTF("Sample rate: %d Hz, Interval: %d us\n",
                 FFT_SAMPLE_RATE, ADC_SAMPLE_INTERVAL_US);
    
    return true;
}

static void Vibration_PerformSampling(void) {
    if (!g_isSampling) return;
    
    // 检查FFT缓冲区是否已满 (由中断服务程序设置)
    if (g_fftBuffer.isReady) {
        DEBUG_PRINTLN("FFT buffer full, performing analysis...");
        
        // 停止定时器中断
        Vibration_DisableTimerInterrupt();
        
        // 执行FFT分析
        FFT_ComputeFFT();
        
        // 获取结果
        g_lastFFTFrequency = FFT_GetDominantFrequency();
        g_lastFFTEnergy = FFT_GetTotalEnergy();
        g_lastSwarmRisk = FFT_GetSwarmRiskScore();
        g_lastActivityScore = FFT_GetBeeActivityScore();
        
        // 打印详细结果
        FFT_DebugPrintResult();
    }
}

// ==================== 传统实现 (向后兼容) ====================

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
    g_useFFT = true;
    g_vibrationCount = 0;
    
    Vibration_ResetBuffer();
    
    // 初始化FFT
    FFT_Init();
    
    DEBUG_PRINTLN("Vibration sensor initialized with FFT analysis");
    DEBUG_PRINTF("FFT mode: enabled, Sample rate: %d Hz, FFT size: %d\n",
                 FFT_SAMPLE_RATE, FFT_SAMPLE_COUNT);
    DEBUG_PRINTF("Bee frequency range: %.0f-%.0f Hz\n", BEE_MIN_FREQ, BEE_MAX_FREQ);
    DEBUG_PRINTF("Swarm frequency range: %.0f-%.0f Hz\n", BEE_SWARM_FREQ_MIN, BEE_SWARM_FREQ_MAX);
    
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
    
    // 如果使用FFT模式，启动精确采样
    if (g_useFFT) {
        Vibration_StartPreciseSampling();
    }
    
    DEBUG_PRINTLN("Vibration sampling started");
    return true;
}

static bool Vibration_StopSample(void) {
    if (!g_vibrationInitialized) {
        return false;
    }
    
    // 禁用定时器中断
    Vibration_DisableTimerInterrupt();
    
    g_isSampling = false;
    
    // 熄灭状态LED
    if (VIBRATION_LED_PIN != 0) {
        digitalWrite(VIBRATION_LED_PIN, LOW);
    }
    
    // 如果FFT缓冲区未满但已有数据，尝试执行分析
    if (g_useFFT && !FFT_IsBufferFull() && g_sampleIndex > 0) {
        DEBUG_PRINTF("FFT buffer not full, using %d samples\n", g_sampleIndex);
    }
    
    DEBUG_PRINTLN("Vibration sampling stopped");
    DEBUG_PRINTF("Samples collected: %d, Zero crossings: %d, Count: %d\n",
                 g_sampleIndex, g_zeroCrossings, g_vibrationCount);
    DEBUG_PRINTF("FFT Frequency: %.2f Hz, Energy: %.4f\n",
                 g_lastFFTFrequency, g_lastFFTEnergy);
    DEBUG_PRINTF("Swarm Risk: %.1f, Activity Score: %.1f\n",
                 g_lastSwarmRisk, g_lastActivityScore);
    
    return true;
}

static bool Vibration_IsActive(void) {
    // 如果正在采样，执行采样操作
    if (g_isSampling && g_useFFT) {
        Vibration_PerformSampling();
    }
    return g_isSampling;
}

static uint32_t Vibration_GetCount(void) {
    return g_vibrationCount;
}

static void Vibration_ResetCount(void) {
    g_vibrationCount = 0;
    DEBUG_PRINTLN("Vibration count reset");
}

// ==================== 频率计算 (FFT增强版) ====================

static float Vibration_CalculateFrequency(void) {
    // 如果有FFT结果，优先使用
    if (g_useFFT && g_lastFFTFrequency > 0) {
        DEBUG_PRINTF("Using FFT frequency: %.2f Hz\n", g_lastFFTFrequency);
        return g_lastFFTFrequency;
    }
    
    // 回退到传统方法
    if (g_sampleIndex < 2) {
        return 0.0f;
    }
    
    unsigned long sampleDuration = millis() - g_sampleStartTime;
    if (sampleDuration == 0) {
        return 0.0f;
    }
    
    // 方法1: 基于过零点计算频率
    float freqFromZeroCrossing = (float)g_zeroCrossings / (2.0f * (float)sampleDuration / 1000.0f);
    
    // 方法2: 基于采样率和样本数估算
    float freqFromPeriod = 0.0f;
    uint16_t cycleCount = 0;
    int16_t lastVal = g_sampleBuffer[0];
    
    for (int i = 1; i < g_sampleIndex; i++) {
        int16_t currentVal = g_sampleBuffer[i];
        if (lastVal < 0 && currentVal >= 0) {
            cycleCount++;
        }
        lastVal = currentVal;
    }
    
    if (cycleCount > 0 && sampleDuration > 0) {
        freqFromPeriod = (float)cycleCount * 1000.0f / (float)sampleDuration;
    }
    
    float frequency = (freqFromZeroCrossing + freqFromPeriod) / 2.0f;
    
    // 频率范围限制 (蜂群振动频率范围)
    if (frequency < VIBRATION_MIN_FREQ || frequency > VIBRATION_MAX_FREQ) {
        DEBUG_PRINTF("Vibration frequency out of bee range: %.2f Hz\n", frequency);
        return 0.0f;
    }
    
    DEBUG_PRINTF("Traditional frequency: zero-cross=%.2fHz, period=%.2fHz, avg=%.2fHz\n",
                 freqFromZeroCrossing, freqFromPeriod, frequency);
    
    return frequency;
}

static bool Vibration_GetFrequency(float *frequency) {
    if (!g_vibrationInitialized || frequency == NULL) {
        return false;
    }
    
    // 如果正在使用FFT采样，继续采样
    if (g_isSampling && g_useFFT) {
        Vibration_PerformSampling();
    }
    
    // 检查是否有FFT结果
    if (g_useFFT && g_lastFFTFrequency > 0) {
        *frequency = g_lastFFTFrequency;
        return true;
    }
    
    // 回退到传统方法
    if (g_sampleIndex < 10) {
        *frequency = 0.0f;
        return false;
    }
    
    *frequency = Vibration_CalculateFrequency();
    
    if (*frequency < VIBRATION_MIN_FREQ || *frequency > VIBRATION_MAX_FREQ) {
        DEBUG_PRINTF("Invalid vibration frequency: %.2f Hz\n", *frequency);
        return false;
    }
    
    return true;
}

// ==================== FFT扩展功能 ====================

float Vibration_GetFFTFrequency(void) {
    return g_lastFFTFrequency;
}

float Vibration_GetFFTEnergy(void) {
    return g_lastFFTEnergy;
}

float Vibration_GetSwarmRiskScore(void) {
    return g_lastSwarmRisk;
}

float Vibration_GetActivityScore(void) {
    return g_lastActivityScore;
}

const FFT_Result_t* Vibration_GetFFTResult(void) {
    return FFT_GetResult();
}

void Vibration_EnableFFT(bool enable) {
    g_useFFT = enable;
    DEBUG_PRINTF("FFT mode: %s\n", enable ? "enabled" : "disabled");
}

bool Vibration_IsFFTEnabled(void) {
    return g_useFFT;
}

// ==================== 蜂群模式检测 ====================

bool Vibration_DetectSwarmPattern(float* confidence) {
    if (confidence == NULL) return false;
    
    // 如果有FFT结果，使用FFT分析
    if (g_useFFT) {
        float swarmConfidence;
        bool detected = FFT_DetectSwarmPattern(&swarmConfidence);
        *confidence = swarmConfidence;
        g_lastSwarmRisk = swarmConfidence * 100.0f;
        return detected;
    }
    
    // 回退到简单检测
    *confidence = 0.0f;
    return false;
}

bool Vibration_DetectNormalActivity(float* stability) {
    if (stability == NULL) return false;
    
    if (g_useFFT) {
        return FFT_DetectNormalActivity(stability);
    }
    
    *stability = 0.5f;
    return true;
}

// ==================== 活跃度分析 ====================

uint8_t Vibration_GetActivityLevel(void) {
    // 如果有FFT结果，使用FFT活跃度分数
    if (g_useFFT && g_lastActivityScore > 0) {
        if (g_lastActivityScore >= 70.0f) {
            return 2;  // 高活跃性
        } else if (g_lastActivityScore >= 40.0f) {
            return 1;  // 中等活跃性
        } else {
            return 0;  // 低活跃性
        }
    }
    
    // 回退到传统计数方法
    uint32_t count = g_vibrationCount;
    
    if (count >= ACTIVITY_HIGH_THRESHOLD) {
        return 2;
    } else if (count >= ACTIVITY_MEDIUM_THRESHOLD) {
        return 1;
    } else if (count >= ACTIVITY_LOW_THRESHOLD) {
        return 0;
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

static void Vibration_Deinit(void) {
    g_isSampling = false;
    g_vibrationInitialized = false;
    
    // 反初始化FFT
    FFT_Deinit();
    
    // 熄灭LED
    if (VIBRATION_LED_PIN != 0) {
        digitalWrite(VIBRATION_LED_PIN, LOW);
    }
    
    DEBUG_PRINTLN("Vibration sensor deinitialized");
}

static const char* Vibration_GetName(void) {
    return "Piezoelectric Vibration Sensor (with FFT Analysis)";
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
