#ifndef PREDICTION_MODEL_H
#define PREDICTION_MODEL_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"
#include "data_acquisition.h"
#include "persistent_storage.h"
#include "online_regression.h"
#include "fft_analyzer.h"

// ==================== 模型配置 ====================

#define MODEL_INPUT_FEATURES        8
#define MODEL_HISTORY_WINDOW        24
#define ESCAPE_PREDICTION_THRESHOLD 0.65f
#define HONEY_PRODUCTION_THRESHOLD  0.55f
#define ESCAPE_PREDICTION_HOURS     24

// ==================== 特征定义 ====================

typedef struct {
    float weightChangeRate;
    float vibrationTrend;
    float avgTemperature;
    float avgHumidity;
    float vibrationIncreaseRate;
    float vibrationStability;
    uint32_t timestamp;
    
    float spectralEntropy;
    float swarmBandRatio;
    float activityScore;
    float beeBandEnergy;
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
    
    float adaptiveEscapeThreshold;
    float adaptiveHoneyThreshold;
    uint32_t trainingSampleCount;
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

// ==================== 在线回归模型集成 ====================

bool PredictionModel_InitRegressionModels(void);
bool PredictionModel_TrainFromHistory(uint16_t lastNHours);
void PredictionModel_UpdateModelWithSample(const FeatureVector_t *featureVec, 
                                            bool isEscapeLabel, 
                                            bool isHoneyLabel);

// ==================== 特征提取 ====================

bool PredictionModel_ExtractFeatures(const SensorData_t *currentData, 
                                      ModelFeatures_t *features);
bool PredictionModel_ExtractFromFeatureVector(const FeatureVector_t *vec, 
                                               ModelFeatures_t *features);
bool PredictionModel_AddToWindow(const ModelFeatures_t *features);
bool PredictionModel_GetWindowStats(ModelFeatures_t *avgFeatures,
                                     ModelFeatures_t *trendFeatures);

// ==================== 预测算法 (基于在线回归) ====================

bool PredictionModel_PredictEscape(FullPrediction_t *prediction);
bool PredictionModel_PredictHoneyProduction(FullPrediction_t *prediction);
bool PredictionModel_RunFullPrediction(FullPrediction_t *prediction);

// ==================== 逃逸预警算法 ====================

float PredictionModel_CalculateEscapeProbability(const ModelFeatures_t *features,
                                                  const ModelFeatures_t *trend);
float PredictionModel_CalculateEscapeProbabilityFromVector(const FeatureVector_t *vec);
uint8_t PredictionModel_CalculateHoursToEscape(float probability,
                                               const ModelFeatures_t *trend);
bool PredictionModel_DetectEscapePrecursors(const FeatureVector_t *vec);

// ==================== 产蜜期预测算法 ====================

float PredictionModel_CalculateHoneyProbability(const ModelFeatures_t *features,
                                                 const ModelFeatures_t *trend);
float PredictionModel_CalculateHoneyProbabilityFromVector(const FeatureVector_t *vec);
float PredictionModel_CalculateProductionRate(const FeatureVector_t *vec);
bool PredictionModel_DetectHoneyConditions(const FeatureVector_t *vec);

// ==================== 模型参数管理 ====================

void PredictionModel_LoadDefaultParams(void);
bool PredictionModel_UpdateParams(const ModelParameters_t *newParams);
void PredictionModel_GetParams(ModelParameters_t *params);

// ==================== 自适应阈值 ====================

void PredictionModel_UpdateAdaptiveThresholds(void);
float PredictionModel_GetEscapeThreshold(void);
float PredictionModel_GetHoneyThreshold(void);
void PredictionModel_AdjustThresholds(float temperature, float humidity);

// ==================== 辅助权重函数 ====================

float PredictionModel_GetTemperatureWeight(float temperature);
float PredictionModel_GetHumidityWeight(float humidity);

// ==================== 置信度计算 ====================

uint8_t PredictionModel_CalculateConfidence(float probability,
                                             const ModelFeatures_t *features);
uint8_t PredictionModel_CalculateConfidenceFromVector(float probability,
                                                       const FeatureVector_t *vec);
const char* PredictionModel_GetConfidenceString(uint8_t confidence);

// ==================== 预警生成 ====================

bool PredictionModel_ShouldAlert(const FullPrediction_t *prediction);
const char* PredictionModel_GetAlertMessage(const FullPrediction_t *prediction);
const char* PredictionModel_GetStatusString(const PredictionResult_t *result);

// ==================== 模型版本信息 ====================

const char* PredictionModel_GetVersion(void);
uint32_t PredictionModel_GetFeatureCount(void);
uint8_t PredictionModel_GetWindowSize(void);
void PredictionModel_PrintModelStats(void);

// ==================== 特征向量转换 ====================

void PredictionModel_ConvertToFeatureVector(const ModelFeatures_t *features,
                                              const SensorData_t *sensorData,
                                              FeatureVector_t *outVector);

#endif // PREDICTION_MODEL_H
