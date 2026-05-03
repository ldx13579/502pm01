#ifndef WEIGHT_CALIBRATION_H
#define WEIGHT_CALIBRATION_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// ==================== 重量校准配置 ====================

#define WEIGHT_CURVATURE_WINDOW_SIZE      WEIGHT_CURVATURE_WINDOW
#define WEIGHT_CURVATURE_SAMPLE_INTERVAL   60000    // 采样间隔 (1分钟)
#define WEIGHT_CALIBRATION_MIN_SAMPLES     5        // 最小校准样本数
#define WEIGHT_CALIBRATION_COOLDOWN_HOURS  24       // 校准冷却时间 (小时)

// ==================== 数据结构定义 ====================

typedef struct {
    float weight;           // 重量值 (kg)
    uint32_t timestamp;     // 时间戳
    float temperature;      // 环境温度
} WeightSample_t;

typedef struct {
    float firstDerivative;   // 一阶导数 (变化率)
    float secondDerivative;  // 二阶导数 (曲率)
    float curvature;         // 曲率值
    uint32_t timestamp;
} CurvaturePoint_t;

typedef enum {
    INFLECTION_NONE = 0,
    INFLECTION_POSITIVE = 1,   // 正拐点 (凸转凹)
    INFLECTION_NEGATIVE = 2,   // 负拐点 (凹转凸)
    INFLECTION_SIGNIFICANT = 3 // 显著拐点 (可能需要校准)
} InflectionType_t;

typedef struct {
    InflectionType_t type;
    float curvatureChange;     // 曲率变化量
    uint32_t timestamp;
    uint8_t sampleIndex;
    bool isDriftCandidate;     // 是否为漂移候选点
} InflectionPoint_t;

// ==================== 结晶蜜漂移检测 ====================

typedef enum {
    DRIFT_STATE_NORMAL = 0,
    DRIFT_STATE_MONITORING = 1,
    DRIFT_STATE_DETECTED = 2,
    DRIFT_STATE_CALIBRATION_NEEDED = 3
} DriftDetectState_t;

typedef struct {
    DriftDetectState_t state;
    float initialWeight;       // 初始参考重量
    float currentWeight;
    float totalDrift;          // 总漂移量
    
    uint32_t driftStartTime;
    uint32_t lastCalibrationTime;
    
    bool calibrationPending;
    uint8_t calibrationAttempts;
    
    float driftRate;           // 漂移速率 (kg/hour)
    uint8_t consecutiveInflexions; // 连续拐点计数
} DriftDetection_t;

// ==================== 自动校准状态 ====================

typedef enum {
    CALIB_STATE_IDLE = 0,
    CALIB_STATE_WAITING_STABLE = 1,
    CALIB_STATE_TARE_IN_PROGRESS = 2,
    CALIB_STATE_VERIFICATION = 3,
    CALIB_STATE_SUCCESS = 4,
    CALIB_STATE_FAILED = 5
} AutoCalibState_t;

typedef struct {
    AutoCalibState_t state;
    uint32_t stateStartTime;
    
    float stableWeightThreshold;  // 稳定阈值 (kg)
    uint32_t stableDurationRequired; // 需要的稳定时间 (ms)
    
    float preCalibWeight;
    float postCalibWeight;
    float calibrationOffset;
    
    uint32_t lastCalibrationTime;
    uint32_t calibrationCount;
    
    bool autoCalibEnabled;
} AutoCalibration_t;

// ==================== 全局实例 ====================

extern WeightSample_t g_weightHistory[WEIGHT_CURVATURE_WINDOW_SIZE * 2];
extern uint8_t g_weightHistoryIndex;
extern uint8_t g_weightHistoryCount;

extern CurvaturePoint_t g_curvatureHistory[WEIGHT_CURVATURE_WINDOW_SIZE];
extern InflectionPoint_t g_lastInflection;

extern DriftDetection_t g_driftDetection;
extern AutoCalibration_t g_autoCalibration;

// ==================== 重量历史管理 ====================

void WeightHistory_Init(void);
bool WeightHistory_Add(float weight, float temperature);
uint8_t WeightHistory_GetCount(void);
bool WeightHistory_GetSample(uint8_t index, WeightSample_t* sample);
void WeightHistory_Clear(void);

// ==================== 曲率计算 ====================

bool Curvature_CalculateAll(void);
float Curvature_CalculateFirstDerivative(uint8_t windowSize);
float Curvature_CalculateSecondDerivative(uint8_t windowSize);
float Curvature_CalculateCurvature(uint8_t index);
float Curvature_CalculateCurvatureFromSecondDifference(uint8_t index);
float Curvature_GetLatestCurvature(void);
bool Curvature_IsCurvatureAboveThreshold(float threshold);
bool Curvature_FindInflectionPoint(InflectionPoint_t* inflection);
bool Curvature_IsSignificantDrift(const InflectionPoint_t* inflection);

// ==================== 二阶差分计算 ====================

float Curvature_CalculateSecondDifference(uint8_t index);
float Curvature_GetAverageSecondDifference(uint8_t windowSize);
bool Curvature_SecondDifferenceAboveThreshold(float threshold);

// ==================== 结晶蜜漂移检测 ====================

void DriftDetection_Init(void);
void DriftDetection_Reset(void);
DriftDetectState_t DriftDetection_Update(float currentWeight);
bool DriftDetection_IsDriftDetected(void);
float DriftDetection_GetTotalDrift(void);
float DriftDetection_GetDriftRate(void);
bool DriftDetection_NeedsCalibration(void);
const char* DriftDetection_GetStateString(void);

// ==================== 自动校准 ====================

void AutoCalibration_Init(void);
void AutoCalibration_Reset(void);
bool AutoCalibration_Enable(bool enable);
bool AutoCalibration_Process(void);
bool AutoCalibration_PerformTare(void);
bool AutoCalibration_CanCalibrate(void);
uint32_t AutoCalibration_GetTimeSinceLastCalib(void);
const char* AutoCalibration_GetStateString(void);

// ==================== 结晶蜜检测辅助函数 ====================

float Weight_CalculateMovingAverage(uint8_t windowSize);
float Weight_CalculateStandardDeviation(uint8_t windowSize);
bool Weight_IsStable(uint8_t windowSize, float threshold);
bool Weight_HasSignificantChange(float thresholdPercent);

// ==================== 调试功能 ====================

void WeightCalibration_DumpHistory(void);
void WeightCalibration_DumpCurvature(void);
void WeightCalibration_DumpStatus(void);

#endif
