#ifndef PREDICTION_MODEL_H
#define PREDICTION_MODEL_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"
#include "data_acquisition.h"

// ==================== 模型配置 ====================

#define MODEL_INPUT_FEATURES        4
#define MODEL_HISTORY_WINDOW        12
#define ESCAPE_PREDICTION_THRESHOLD 0.7f
#define HONEY_PRODUCTION_THRESHOLD  0.6f

// ==================== 特征定义 ====================

typedef struct {
    float weightChangeRate;
    float vibrationTrend;
    float avgTemperature;
    float avgHumidity;
    float vibrationIncreaseRate;
    float vibrationStability;
    uint32_t timestamp;
} ModelFeatures_t;

// ==================== 模型参数 ====================

typedef struct {
    float escapeWeightThreshold;
    float escapeVibrationThreshold;
    float escapeTemperatureMin;
    float escapeTemperatureMax;
    
    float honeyWeightGainRate;
    float honeyVibrationStability;
    float honeyTemperatureOptimal;
    
    float modelVersion;
    uint32_t lastUpdateTime;
} ModelParameters_t;

// ==================== 预测结果 ====================

typedef struct {
    PredictionResult_t result;
    ModelFeatures_t features;
    uint32_t predictionTime;
    uint8_t confidence;
    char details[128];
} FullPrediction_t;

// ==================== 特征窗口 ====================

typedef struct {
    ModelFeatures_t window[MODEL_HISTORY_WINDOW];
    uint8_t head;
    uint8_t count;
} FeatureWindow_t;

// ==================== 全局实例 ====================

extern ModelParameters_t g_modelParams;
extern FeatureWindow_t g_featureWindow;

// ==================== 模型初始化 ====================

bool PredictionModel_Init(void);
void PredictionModel_Deinit(void);
void PredictionModel_Reset(void);

// ==================== 特征提取 ====================

bool PredictionModel_ExtractFeatures(const SensorData_t *currentData, 
                                      ModelFeatures_t *features);
bool PredictionModel_AddToWindow(const ModelFeatures_t *features);
bool PredictionModel_GetWindowStats(ModelFeatures_t *avgFeatures,
                                     ModelFeatures_t *trendFeatures);

// ==================== 预测算法 ====================

bool PredictionModel_PredictEscape(FullPrediction_t *prediction);
bool PredictionModel_PredictHoneyProduction(FullPrediction_t *prediction);
bool PredictionModel_RunFullPrediction(FullPrediction_t *prediction);

// ==================== 逃逸预警算法 ====================

float PredictionModel_CalculateEscapeProbability(const ModelFeatures_t *features,
                                                  const ModelFeatures_t *trend);
uint8_t PredictionModel_CalculateHoursToEscape(float probability,
                                               const ModelFeatures_t *trend);
bool PredictionModel_DetectEscapePrecursors(const ModelFeatures_t *features,
                                             const ModelFeatures_t *trend);

// ==================== 产蜜期预测算法 ====================

float PredictionModel_CalculateHoneyProbability(const ModelFeatures_t *features,
                                                 const ModelFeatures_t *trend);
float PredictionModel_CalculateProductionRate(const ModelFeatures_t *features);
bool PredictionModel_DetectHoneyConditions(const ModelFeatures_t *features,
                                            const ModelFeatures_t *trend);

// ==================== 模型参数管理 ====================

void PredictionModel_LoadDefaultParams(void);
bool PredictionModel_UpdateParams(const ModelParameters_t *newParams);
void PredictionModel_GetParams(ModelParameters_t *params);

// ==================== 阈值调整 ====================

void PredictionModel_AdjustThresholds(float temperature, float humidity);
float PredictionModel_GetTemperatureWeight(float temperature);
float PredictionModel_GetHumidityWeight(float humidity);

// ==================== 置信度计算 ====================

uint8_t PredictionModel_CalculateConfidence(float probability,
                                             const ModelFeatures_t *features);
const char* PredictionModel_GetConfidenceString(uint8_t confidence);

// ==================== 预警生成 ====================

bool PredictionModel_ShouldAlert(const FullPrediction_t *prediction);
const char* PredictionModel_GetAlertMessage(const FullPrediction_t *prediction);
const char* PredictionModel_GetStatusString(const PredictionResult_t *result);

// ==================== 模型版本信息 ====================

const char* PredictionModel_GetVersion(void);
uint32_t PredictionModel_GetFeatureCount(void);
uint8_t PredictionModel_GetWindowSize(void);

#endif // PREDICTION_MODEL_H
