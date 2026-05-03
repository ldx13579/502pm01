#ifndef ONLINE_REGRESSION_H
#define ONLINE_REGRESSION_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"
#include "persistent_storage.h"

// ==================== 回归模型配置 ====================

#define MAX_FEATURES            8
#define LEARNING_RATE           0.01f
#define REGULARIZATION          0.001f
#define MAX_GRADIENT_NORM       1.0f

// 预测窗口配置
#define PREDICTION_WINDOW_HOURS 24
#define TRAINING_MIN_SAMPLES    5
#define TRAINING_MAX_SAMPLES    100

// ==================== 模型类型定义 ====================

typedef enum {
    MODEL_ESCAPE_PREDICTION = 0,
    MODEL_HONEY_PRODUCTION = 1,
    MODEL_WEIGHT_TREND = 2,
    MODEL_VIBRATION_TREND = 3,
    MODEL_TYPE_COUNT = 4
} ModelType_t;

// ==================== 回归模型结构 ====================

typedef struct {
    float weights[MAX_FEATURES];     // 特征权重
    float bias;                       // 偏置项
    float learningRate;               // 学习率
    float regularization;             // 正则化系数
    
    uint32_t trainingSamples;         // 已训练样本数
    uint32_t lastTrainingTime;        // 最后训练时间
    
    float minOutput;                  // 输出最小值
    float maxOutput;                  // 输出最大值
    float meanOutput;                 // 输出均值
    
    float runningMean[MAX_FEATURES];  // 特征均值 (用于归一化)
    float runningVar[MAX_FEATURES];   // 特征方差 (用于归一化)
    uint32_t featureCount;            // 特征计数器
    
    float adaptiveThreshold;          // 自适应阈值
    float thresholdDecay;             // 阈值衰减系数
} LinearRegressionModel_t;

// ==================== 逻辑回归模型 (用于分类) ====================

typedef struct {
    LinearRegressionModel_t linear;    // 基础线性模型
    float classThreshold;              // 分类阈值 (默认0.5)
    
    // 混淆矩阵统计
    uint32_t truePositives;
    uint32_t trueNegatives;
    uint32_t falsePositives;
    uint32_t falseNegatives;
    
    float precision;
    float recall;
    float f1Score;
} LogisticRegressionModel_t;

// ==================== 预测结果 ====================

typedef struct {
    float prediction;                  // 预测值
    float confidence;                  // 置信度
    float variance;                    // 预测方差
    uint32_t samplesUsed;              // 使用的样本数
    bool isValid;                      // 是否有效
} RegressionPrediction_t;

// ==================== 训练样本 ====================

typedef struct {
    float features[MAX_FEATURES];     // 特征向量
    float target;                      // 目标值 (回归) 或 类别 (分类)
    uint32_t timestamp;                // 时间戳
    float weight;                      // 样本权重 (越近权重越高)
} TrainingSample_t;

// ==================== 模型管理器 ====================

typedef struct {
    LinearRegressionModel_t weightModel;
    LinearRegressionModel_t vibrationModel;
    LogisticRegressionModel_t escapeModel;
    LogisticRegressionModel_t honeyModel;
    
    TrainingSample_t sampleBuffer[TRAINING_MAX_SAMPLES];
    uint16_t sampleHead;
    uint16_t sampleCount;
    
    bool initialized;
    uint32_t totalPredictions;
    uint32_t totalTrainings;
} ModelManager_t;

// ==================== 全局实例 ====================

extern ModelManager_t g_modelManager;

// ==================== 模型初始化 ====================

bool Regression_Init(void);
void Regression_Deinit(void);
void Regression_ResetAll(void);

bool Regression_InitLinear(LinearRegressionModel_t* model, float learningRate, float regularization);
bool Regression_InitLogistic(LogisticRegressionModel_t* model, float learningRate);

// ==================== 特征提取 ====================

void Regression_ExtractEscapeFeatures(const FeatureVector_t* vec, float* features);
void Regression_ExtractHoneyFeatures(const FeatureVector_t* vec, float* features);
void Regression_ExtractWeightFeatures(const FeatureVector_t* vec, float* features);
void Regression_ExtractVibrationFeatures(const FeatureVector_t* vec, float* features);

// ==================== 在线训练 ====================

bool Regression_TrainLinear(LinearRegressionModel_t* model, const float* features, float target);
bool Regression_TrainLogistic(LogisticRegressionModel_t* model, const float* features, bool label);

bool Regression_AddTrainingSample(const float* features, float target, ModelType_t type);
bool Regression_TrainFromHistory(uint16_t lastNHours, ModelType_t type);

// ==================== 预测 ====================

bool Regression_PredictLinear(const LinearRegressionModel_t* model, const float* features, RegressionPrediction_t* result);
bool Regression_PredictLogistic(const LogisticRegressionModel_t* model, const float* features, RegressionPrediction_t* result);

float Regression_PredictEscapeRisk(const FeatureVector_t* vec);
float Regression_PredictHoneyProbability(const FeatureVector_t* vec);
float Regression_PredictWeightTrend(uint16_t hoursAhead);
float Regression_PredictVibrationTrend(uint16_t hoursAhead);

// ==================== 自适应阈值 ====================

float Regression_GetAdaptiveThreshold(ModelType_t type);
void Regression_UpdateThreshold(ModelType_t type, float newThreshold);
void Regression_DecayThresholds(void);

// ==================== 模型评估 ====================

void Regression_UpdateLogisticStats(LogisticRegressionModel_t* model, bool predicted, bool actual);
float Regression_CalculatePrecision(const LogisticRegressionModel_t* model);
float Regression_CalculateRecall(const LogisticRegressionModel_t* model);
float Regression_CalculateF1Score(const LogisticRegressionModel_t* model);

// ==================== 特征归一化 ====================

void Regression_UpdateNormalization(LinearRegressionModel_t* model, const float* features);
void Regression_NormalizeFeatures(const LinearRegressionModel_t* model, const float* input, float* output);

// ==================== 辅助函数 ====================

float Regression_Sigmoid(float x);
float Regression_Clamp(float value, float minVal, float maxVal);
float Regression_CalculateConfidence(float prediction, float variance, uint32_t samples);

void Regression_PrintModelStats(ModelType_t type);
void Regression_DumpAllStats(void);

// ==================== 批量训练回调 ====================

typedef struct {
    ModelType_t modelType;
    uint16_t processedCount;
    uint16_t successCount;
} BatchTrainingContext_t;

bool Regression_BatchTrainingCallback(const FeatureVector_t* entry, void* context);

#endif // ONLINE_REGRESSION_H
