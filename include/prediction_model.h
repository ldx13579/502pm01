#ifndef PREDICTION_MODEL_H
#define PREDICTION_MODEL_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"
#include "data_acquisition.h"
#include "persistent_storage.h"
#include "online_regression.h"
#include "fft_analyzer.h"
#include "mic_sensor.h"
#include "weight_calibration.h"

// ==================== 模型配置 ====================

#define MODEL_INPUT_FEATURES        8
#define MODEL_HISTORY_WINDOW        24
#define ESCAPE_PREDICTION_THRESHOLD 0.65f
#define HONEY_PRODUCTION_THRESHOLD  0.55f
#define ESCAPE_PREDICTION_HOURS     24

// ==================== 分蜂热预警配置 ====================

#define SWARM_WARNING_HOURS         1       // 提前1小时预警
#define SWARM_AUDIO_WEIGHT          0.40f   // 音频特征权重
#define SWARM_VIBRATION_WEIGHT      0.35f   // 振动特征权重
#define SWARM_WEIGHT_WEIGHT         0.15f   // 重量特征权重
#define SWARM_ENV_WEIGHT            0.10f   // 环境特征权重

// ==================== 分蜂热预警状态 ====================

typedef enum {
    SWARM_WARN_NONE = 0,
    SWARM_WARN_MONITORING = 1,
    SWARM_WARN_ATTENTION = 2,
    SWARM_WARN_IMMINENT = 3
} SwarmWarningLevel_t;

typedef struct {
    SwarmWarningLevel_t level;
    uint32_t warningTime;
    uint8_t minutesToSwarm;
    
    float audioEnergyDrop;      // 音频能量下降百分比
    float audioDropDuration;     // 持续时间(分钟)
    bool vibrationAbnormal;      // 振动是否异常
    float weightTrend;           // 重量趋势
    
    float totalRiskScore;
    char warningMessage[128];
} SwarmWarning_t;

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

// ==================== 分蜂热预警 (基于音频分析) ====================

bool SwarmWarning_Init(void);
void SwarmWarning_Reset(void);
bool SwarmWarning_Update(const SensorData_t *sensorData, SwarmWarning_t *warning);
float SwarmWarning_CalculateRiskScore(const SensorData_t *sensorData);
bool SwarmWarning_IsSwarmImminent(void);
SwarmWarningLevel_t SwarmWarning_GetLevel(void);
const char* SwarmWarning_GetLevelString(SwarmWarningLevel_t level);

// ==================== 麦克风音频分析集成 ====================

bool AudioAnalysis_StartSampling(void);
bool AudioAnalysis_StopSampling(void);
bool AudioAnalysis_ProcessFrame(void);
float AudioAnalysis_GetSwarmBandEnergy(void);
float AudioAnalysis_GetEnergyDropPercent(void);
uint32_t AudioAnalysis_GetDropDuration(void);

// ==================== 重量曲率校准集成 ====================

bool WeightCalibration_Process(const SensorData_t *sensorData);
bool WeightCalibration_NeedsAutoTare(void);
float WeightCalibration_GetDriftAmount(void);
float WeightCalibration_GetDriftRate(void);
bool WeightCalibration_PerformAutoTare(void);

#endif // PREDICTION_MODEL_H
