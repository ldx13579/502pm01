#include "online_regression.h"
#include "persistent_storage.h"
#include "config.h"
#include <Arduino.h>
#include <math.h>
#include <string.h>

// ==================== 全局实例 ====================

ModelManager_t g_modelManager;

// ==================== 辅助函数 ====================

float Regression_Sigmoid(float x) {
    // 避免溢出
    if (x >= 10.0f) return 1.0f;
    if (x <= -10.0f) return 0.0f;
    return 1.0f / (1.0f + exp(-x));
}

float Regression_Clamp(float value, float minVal, float maxVal) {
    if (value < minVal) return minVal;
    if (value > maxVal) return maxVal;
    return value;
}

float Regression_CalculateConfidence(float prediction, float variance, uint32_t samples) {
    // 基于预测值和样本数计算置信度
    float baseConfidence = 50.0f;
    
    // 预测值越接近0或1，置信度越高
    float distance = fabs(prediction - 0.5f);
    baseConfidence += distance * 100.0f;
    
    // 样本数越多，置信度越高
    float sampleFactor = (float)samples / (float)(samples + 10);
    baseConfidence *= (0.5f + 0.5f * sampleFactor);
    
    // 方差越低，置信度越高
    float varianceFactor = 1.0f / (1.0f + variance * 10.0f);
    baseConfidence *= varianceFactor;
    
    return Regression_Clamp(baseConfidence, 0.0f, 100.0f);
}

// ==================== 模型初始化 ====================

bool Regression_InitLinear(LinearRegressionModel_t* model, float learningRate, float regularization) {
    if (model == NULL) return false;
    
    memset(model, 0, sizeof(LinearRegressionModel_t));
    
    model->learningRate = learningRate;
    model->regularization = regularization;
    model->trainingSamples = 0;
    model->lastTrainingTime = 0;
    
    // 初始化权重为0
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        model->weights[i] = 0.0f;
        model->runningMean[i] = 0.0f;
        model->runningVar[i] = 1.0f;
    }
    model->bias = 0.0f;
    model->featureCount = 0;
    
    // 初始化输出范围
    model->minOutput = 0.0f;
    model->maxOutput = 1.0f;
    model->meanOutput = 0.5f;
    
    // 初始化自适应阈值
    model->adaptiveThreshold = 0.5f;
    model->thresholdDecay = 0.99f;
    
    DEBUG_PRINTLN("Linear regression model initialized");
    DEBUG_PRINTF("  Learning rate: %.4f, Regularization: %.4f\n", 
                 learningRate, regularization);
    
    return true;
}

bool Regression_InitLogistic(LogisticRegressionModel_t* model, float learningRate) {
    if (model == NULL) return false;
    
    // 初始化基础线性模型
    Regression_InitLinear(&model->linear, learningRate, REGULARIZATION);
    
    // 初始化逻辑回归特定参数
    model->classThreshold = 0.5f;
    model->truePositives = 0;
    model->trueNegatives = 0;
    model->falsePositives = 0;
    model->falseNegatives = 0;
    model->precision = 0.0f;
    model->recall = 0.0f;
    model->f1Score = 0.0f;
    
    DEBUG_PRINTLN("Logistic regression model initialized");
    
    return true;
}

bool Regression_Init(void) {
    DEBUG_PRINTLN("Initializing online regression models...");
    
    memset(&g_modelManager, 0, sizeof(ModelManager_t));
    
    // 初始化四个模型
    Regression_InitLinear(&g_modelManager.weightModel, LEARNING_RATE, REGULARIZATION);
    Regression_InitLinear(&g_modelManager.vibrationModel, LEARNING_RATE, REGULARIZATION);
    Regression_InitLogistic(&g_modelManager.escapeModel, LEARNING_RATE);
    Regression_InitLogistic(&g_modelManager.honeyModel, LEARNING_RATE);
    
    // 初始化样本缓冲区
    g_modelManager.sampleHead = 0;
    g_modelManager.sampleCount = 0;
    
    g_modelManager.initialized = true;
    g_modelManager.totalPredictions = 0;
    g_modelManager.totalTrainings = 0;
    
    // 尝试从持久化存储加载模型参数
    // 如果没有有效数据，使用默认值
    if (g_regressionModel.trainingSamples > 0) {
        DEBUG_PRINTLN("Loading saved regression model parameters...");
        // 可以在这里实现参数恢复
    }
    
    DEBUG_PRINTLN("Online regression models initialized");
    return true;
}

void Regression_Deinit(void) {
    g_modelManager.initialized = false;
    DEBUG_PRINTLN("Online regression models deinitialized");
}

void Regression_ResetAll(void) {
    DEBUG_PRINTLN("Resetting all regression models...");
    
    Regression_InitLinear(&g_modelManager.weightModel, LEARNING_RATE, REGULARIZATION);
    Regression_InitLinear(&g_modelManager.vibrationModel, LEARNING_RATE, REGULARIZATION);
    Regression_InitLogistic(&g_modelManager.escapeModel, LEARNING_RATE);
    Regression_InitLogistic(&g_modelManager.honeyModel, LEARNING_RATE);
    
    g_modelManager.sampleHead = 0;
    g_modelManager.sampleCount = 0;
    
    DEBUG_PRINTLN("All models reset");
}

// ==================== 特征提取 ====================

void Regression_ExtractEscapeFeatures(const FeatureVector_t* vec, float* features) {
    if (vec == NULL || features == NULL) return;
    
    // 特征1: 振动频率变化率 (相对于历史)
    features[0] = vec->swarmBandRatio;
    
    // 特征2: 重量变化率
    features[1] = vec->weightChangeRate;
    
    // 特征3: 频谱质心 (分蜂时会向高频移动)
    features[2] = vec->spectralCentroid / 400.0f;  // 归一化到0-1
    
    // 特征4: 频谱熵 (分蜂前熵会增加)
    features[3] = vec->spectralEntropy;
    
    // 特征5: 温度异常度
    float tempDiff = fabs(vec->avgTemperature - 25.0f) / 15.0f;
    features[4] = Regression_Clamp(tempDiff, 0.0f, 1.0f);
    
    // 特征6: 分蜂风险分数 (来自FFT分析)
    features[5] = vec->swarmRiskScore / 100.0f;
    
    // 特征7: 振动能量
    features[6] = log10(vec->vibrationEnergy + 1.0f) / 5.0f;
    features[6] = Regression_Clamp(features[6], 0.0f, 1.0f);
    
    // 特征8: 活跃度分数
    features[7] = vec->activityScore / 100.0f;
    
    DEBUG_PRINTLN("Escape features extracted:");
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        DEBUG_PRINTF("  [%d] %.4f\n", i, features[i]);
    }
}

void Regression_ExtractHoneyFeatures(const FeatureVector_t* vec, float* features) {
    if (vec == NULL || features == NULL) return;
    
    // 特征1: 重量增加率
    features[0] = vec->weightChangeRate > 0 ? vec->weightChangeRate * 10.0f : 0.0f;
    features[0] = Regression_Clamp(features[0], 0.0f, 1.0f);
    
    // 特征2: 振动稳定性 (1 - 熵)
    features[1] = 1.0f - vec->spectralEntropy;
    
    // 特征3: 温度适宜度 (25度最佳)
    float tempScore = 1.0f - fabs(vec->avgTemperature - 25.0f) / 20.0f;
    features[2] = Regression_Clamp(tempScore, 0.0f, 1.0f);
    
    // 特征4: 湿度适宜度 (60-80%最佳)
    float humDiff = fabs(vec->avgHumidity - 70.0f);
    float humScore = 1.0f - humDiff / 40.0f;
    features[3] = Regression_Clamp(humScore, 0.0f, 1.0f);
    
    // 特征5: 频谱质心 (产蜜时稳定在100-200Hz)
    float centroidScore = 1.0f - fabs(vec->spectralCentroid - 150.0f) / 200.0f;
    features[4] = Regression_Clamp(centroidScore, 0.0f, 1.0f);
    
    // 特征6: 蜂群频段能量
    features[5] = log10(vec->beeBandEnergy + 1.0f) / 5.0f;
    features[5] = Regression_Clamp(features[5], 0.0f, 1.0f);
    
    // 特征7: 活跃度 (中等活跃度最佳)
    float activityScore = 1.0f - fabs(vec->activityScore - 50.0f) / 50.0f;
    features[6] = Regression_Clamp(activityScore, 0.0f, 1.0f);
    
    // 特征8: 分蜂频段比例 (产蜜时应该低)
    features[7] = 1.0f - vec->swarmBandRatio;
    features[7] = Regression_Clamp(features[7], 0.0f, 1.0f);
    
    DEBUG_PRINTLN("Honey production features extracted:");
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        DEBUG_PRINTF("  [%d] %.4f\n", i, features[i]);
    }
}

void Regression_ExtractWeightFeatures(const FeatureVector_t* vec, float* features) {
    if (vec == NULL || features == NULL) return;
    
    features[0] = vec->avgTemperature / 40.0f;
    features[1] = vec->avgHumidity / 100.0f;
    features[2] = vec->activityScore / 100.0f;
    features[3] = vec->spectralEntropy;
    features[4] = vec->dominantFrequency / 400.0f;
    features[5] = vec->batteryVoltage / 4.2f;
    features[6] = vec->solarVoltage / 6.0f;
    features[7] = vec->swarmRiskScore / 100.0f;
}

void Regression_ExtractVibrationFeatures(const FeatureVector_t* vec, float* features) {
    if (vec == NULL || features == NULL) return;
    
    features[0] = vec->avgTemperature / 40.0f;
    features[1] = vec->avgHumidity / 100.0f;
    features[2] = vec->weightChangeRate * 10.0f;
    features[3] = vec->weightTotal / 100.0f;
    features[4] = vec->batteryVoltage / 4.2f;
    features[5] = vec->solarVoltage / 6.0f;
    features[6] = vec->hour;
    features[7] = vec->swarmBandRatio;
}

// ==================== 特征归一化 ====================

void Regression_UpdateNormalization(LinearRegressionModel_t* model, const float* features) {
    if (model == NULL || features == NULL) return;
    
    model->featureCount++;
    
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        // 使用Welford算法在线更新均值和方差
        float delta = features[i] - model->runningMean[i];
        model->runningMean[i] += delta / (float)model->featureCount;
        float delta2 = features[i] - model->runningMean[i];
        model->runningVar[i] += delta * delta2;
    }
}

void Regression_NormalizeFeatures(const LinearRegressionModel_t* model, const float* input, float* output) {
    if (model == NULL || input == NULL || output == NULL) return;
    
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        if (model->featureCount > 1) {
            // 使用Z-score归一化
            float stdDev = sqrt(model->runningVar[i] / (float)(model->featureCount - 1));
            if (stdDev > 0.0001f) {
                output[i] = (input[i] - model->runningMean[i]) / stdDev;
            } else {
                output[i] = input[i] - model->runningMean[i];
            }
        } else {
            output[i] = input[i];
        }
        
        // 限制在合理范围内
        output[i] = Regression_Clamp(output[i], -3.0f, 3.0f);
    }
}

// ==================== 在线训练 ====================

bool Regression_TrainLinear(LinearRegressionModel_t* model, const float* features, float target) {
    if (model == NULL || features == NULL) return false;
    
    // 更新归一化参数
    Regression_UpdateNormalization(model, features);
    
    // 归一化特征
    float normalizedFeatures[MAX_FEATURES];
    Regression_NormalizeFeatures(model, features, normalizedFeatures);
    
    // 计算预测值
    float prediction = model->bias;
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        prediction += model->weights[i] * normalizedFeatures[i];
    }
    
    // 计算误差
    float error = target - prediction;
    
    // 更新输出统计
    if (model->trainingSamples == 0) {
        model->minOutput = target;
        model->maxOutput = target;
        model->meanOutput = target;
    } else {
        if (target < model->minOutput) model->minOutput = target;
        if (target > model->maxOutput) model->maxOutput = target;
        model->meanOutput = (model->meanOutput * model->trainingSamples + target) 
                           / (model->trainingSamples + 1);
    }
    
    // 随机梯度下降更新权重
    float lr = model->learningRate;
    
    // 更新偏置项
    model->bias += lr * error;
    
    // 更新权重 (带L2正则化)
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        float regularization = model->regularization * model->weights[i];
        model->weights[i] += lr * (error * normalizedFeatures[i] - regularization);
    }
    
    // 梯度裁剪 (防止梯度爆炸)
    float gradNorm = 0.0f;
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        gradNorm += model->weights[i] * model->weights[i];
    }
    gradNorm = sqrt(gradNorm + model->bias * model->bias);
    
    if (gradNorm > MAX_GRADIENT_NORM) {
        float scale = MAX_GRADIENT_NORM / gradNorm;
        model->bias *= scale;
        for (uint8_t i = 0; i < MAX_FEATURES; i++) {
            model->weights[i] *= scale;
        }
    }
    
    model->trainingSamples++;
    model->lastTrainingTime = millis();
    
    DEBUG_PRINTF("Linear model trained: target=%.4f, pred=%.4f, error=%.4f, samples=%lu\n",
                 target, prediction, error, model->trainingSamples);
    
    return true;
}

bool Regression_TrainLogistic(LogisticRegressionModel_t* model, const float* features, bool label) {
    if (model == NULL || features == NULL) return false;
    
    // 更新归一化参数
    Regression_UpdateNormalization(&model->linear, features);
    
    // 归一化特征
    float normalizedFeatures[MAX_FEATURES];
    Regression_NormalizeFeatures(&model->linear, features, normalizedFeatures);
    
    // 计算线性预测
    float linearPred = model->linear.bias;
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        linearPred += model->linear.weights[i] * normalizedFeatures[i];
    }
    
    // 应用sigmoid得到概率
    float probability = Regression_Sigmoid(linearPred);
    
    // 目标值
    float target = label ? 1.0f : 0.0f;
    
    // 交叉熵误差 (导数形式)
    float error = target - probability;
    
    // 更新输出统计
    if (model->linear.trainingSamples == 0) {
        model->linear.minOutput = probability;
        model->linear.maxOutput = probability;
        model->linear.meanOutput = probability;
    }
    
    // 随机梯度下降更新权重
    float lr = model->linear.learningRate;
    
    // 更新偏置项
    model->linear.bias += lr * error;
    
    // 更新权重 (带L2正则化)
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        float regularization = model->linear.regularization * model->linear.weights[i];
        model->linear.weights[i] += lr * (error * normalizedFeatures[i] - regularization);
    }
    
    model->linear.trainingSamples++;
    model->linear.lastTrainingTime = millis();
    
    // 更新混淆矩阵统计
    bool predicted = (probability >= model->classThreshold);
    Regression_UpdateLogisticStats(model, predicted, label);
    
    DEBUG_PRINTF("Logistic model trained: label=%s, prob=%.4f, pred=%s, samples=%lu\n",
                 label ? "TRUE" : "FALSE",
                 probability,
                 predicted ? "TRUE" : "FALSE",
                 model->linear.trainingSamples);
    
    return true;
}

// ==================== 预测 ====================

bool Regression_PredictLinear(const LinearRegressionModel_t* model, const float* features, RegressionPrediction_t* result) {
    if (model == NULL || features == NULL || result == NULL) return false;
    
    memset(result, 0, sizeof(RegressionPrediction_t));
    
    // 检查是否有足够的训练数据
    if (model->trainingSamples < TRAINING_MIN_SAMPLES) {
        result->isValid = false;
        DEBUG_PRINTLN("Not enough training samples for prediction");
        return false;
    }
    
    // 归一化特征
    float normalizedFeatures[MAX_FEATURES];
    Regression_NormalizeFeatures(model, features, normalizedFeatures);
    
    // 计算预测值
    float prediction = model->bias;
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        prediction += model->weights[i] * normalizedFeatures[i];
    }
    
    // 计算方差估计 (简化)
    float variance = 0.0f;
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        if (model->featureCount > 1) {
            float stdDev = sqrt(model->runningVar[i] / (float)(model->featureCount - 1));
            variance += fabs(model->weights[i] * stdDev);
        }
    }
    
    result->prediction = prediction;
    result->variance = variance;
    result->samplesUsed = model->trainingSamples;
    result->confidence = Regression_CalculateConfidence(prediction, variance, model->trainingSamples);
    result->isValid = true;
    
    g_modelManager.totalPredictions++;
    
    DEBUG_PRINTF("Linear prediction: value=%.4f, confidence=%.1f%%\n",
                 prediction, result->confidence);
    
    return true;
}

bool Regression_PredictLogistic(const LogisticRegressionModel_t* model, const float* features, RegressionPrediction_t* result) {
    if (model == NULL || features == NULL || result == NULL) return false;
    
    memset(result, 0, sizeof(RegressionPrediction_t));
    
    // 检查是否有足够的训练数据
    if (model->linear.trainingSamples < TRAINING_MIN_SAMPLES) {
        result->isValid = false;
        DEBUG_PRINTLN("Not enough training samples for prediction");
        return false;
    }
    
    // 归一化特征
    float normalizedFeatures[MAX_FEATURES];
    Regression_NormalizeFeatures(&model->linear, features, normalizedFeatures);
    
    // 计算线性预测
    float linearPred = model->linear.bias;
    for (uint8_t i = 0; i < MAX_FEATURES; i++) {
        linearPred += model->linear.weights[i] * normalizedFeatures[i];
    }
    
    // 应用sigmoid得到概率
    float probability = Regression_Sigmoid(linearPred);
    
    result->prediction = probability;
    result->samplesUsed = model->linear.trainingSamples;
    result->confidence = fabs(probability - 0.5f) * 200.0f;
    result->confidence = Regression_Clamp(result->confidence, 0.0f, 100.0f);
    result->isValid = true;
    
    g_modelManager.totalPredictions++;
    
    DEBUG_PRINTF("Logistic prediction: prob=%.4f, confidence=%.1f%%, threshold=%.2f\n",
                 probability, result->confidence, model->classThreshold);
    
    return true;
}

// ==================== 高级预测函数 ====================

float Regression_PredictEscapeRisk(const FeatureVector_t* vec) {
    if (vec == NULL) return 0.0f;
    
    float features[MAX_FEATURES];
    Regression_ExtractEscapeFeatures(vec, features);
    
    RegressionPrediction_t result;
    if (Regression_PredictLogistic(&g_modelManager.escapeModel, features, &result)) {
        return result.prediction;
    }
    
    // 回退到基于规则的简单预测
    float risk = vec->swarmRiskScore / 100.0f;
    return Regression_Clamp(risk, 0.0f, 1.0f);
}

float Regression_PredictHoneyProbability(const FeatureVector_t* vec) {
    if (vec == NULL) return 0.0f;
    
    float features[MAX_FEATURES];
    Regression_ExtractHoneyFeatures(vec, features);
    
    RegressionPrediction_t result;
    if (Regression_PredictLogistic(&g_modelManager.honeyModel, features, &result)) {
        return result.prediction;
    }
    
    // 回退到基于规则的简单预测
    float prob = 0.0f;
    if (vec->weightChangeRate > 0) prob += 0.4f;
    if (vec->activityScore >= 30 && vec->activityScore <= 70) prob += 0.3f;
    if (vec->spectralEntropy < 0.5f) prob += 0.3f;
    
    return Regression_Clamp(prob, 0.0f, 1.0f);
}

float Regression_PredictWeightTrend(uint16_t hoursAhead) {
    if (Storage_GetEntryCount() < 2) return 0.0f;
    
    FeatureVector_t latest;
    if (!Storage_GetLatest(&latest)) return 0.0f;
    
    float features[MAX_FEATURES];
    Regression_ExtractWeightFeatures(&latest, features);
    
    RegressionPrediction_t result;
    if (Regression_PredictLinear(&g_modelManager.weightModel, features, &result)) {
        // 简单缩放预测
        return result.prediction * (float)hoursAhead / 24.0f;
    }
    
    // 回退到简单计算
    return Storage_CalculateWeightChangeRate(24);
}

float Regression_PredictVibrationTrend(uint16_t hoursAhead) {
    if (Storage_GetEntryCount() < 2) return 0.0f;
    
    FeatureVector_t latest;
    if (!Storage_GetLatest(&latest)) return 0.0f;
    
    float features[MAX_FEATURES];
    Regression_ExtractVibrationFeatures(&latest, features);
    
    RegressionPrediction_t result;
    if (Regression_PredictLinear(&g_modelManager.vibrationModel, features, &result)) {
        return result.prediction;
    }
    
    // 回退到简单计算
    return Storage_CalculateVibrationChangeRate(24);
}

// ==================== 自适应阈值 ====================

float Regression_GetAdaptiveThreshold(ModelType_t type) {
    switch (type) {
        case MODEL_ESCAPE_PREDICTION:
            return g_modelManager.escapeModel.linear.adaptiveThreshold;
        case MODEL_HONEY_PRODUCTION:
            return g_modelManager.honeyModel.linear.adaptiveThreshold;
        case MODEL_WEIGHT_TREND:
            return g_modelManager.weightModel.adaptiveThreshold;
        case MODEL_VIBRATION_TREND:
            return g_modelManager.vibrationModel.adaptiveThreshold;
        default:
            return 0.5f;
    }
}

void Regression_UpdateThreshold(ModelType_t type, float newThreshold) {
    newThreshold = Regression_Clamp(newThreshold, 0.1f, 0.9f);
    
    switch (type) {
        case MODEL_ESCAPE_PREDICTION:
            g_modelManager.escapeModel.linear.adaptiveThreshold = newThreshold;
            g_modelManager.escapeModel.classThreshold = newThreshold;
            break;
        case MODEL_HONEY_PRODUCTION:
            g_modelManager.honeyModel.linear.adaptiveThreshold = newThreshold;
            g_modelManager.honeyModel.classThreshold = newThreshold;
            break;
        case MODEL_WEIGHT_TREND:
            g_modelManager.weightModel.adaptiveThreshold = newThreshold;
            break;
        case MODEL_VIBRATION_TREND:
            g_modelManager.vibrationModel.adaptiveThreshold = newThreshold;
            break;
        default:
            break;
    }
    
    DEBUG_PRINTF("Threshold updated for model %d: %.4f\n", type, newThreshold);
}

void Regression_DecayThresholds(void) {
    // 阈值向均值衰减
    float decay = g_modelManager.escapeModel.linear.thresholdDecay;
    
    g_modelManager.escapeModel.linear.adaptiveThreshold = 
        decay * g_modelManager.escapeModel.linear.adaptiveThreshold + 
        (1.0f - decay) * 0.5f;
    
    g_modelManager.honeyModel.linear.adaptiveThreshold = 
        decay * g_modelManager.honeyModel.linear.adaptiveThreshold + 
        (1.0f - decay) * 0.5f;
}

// ==================== 模型评估 ====================

void Regression_UpdateLogisticStats(LogisticRegressionModel_t* model, bool predicted, bool actual) {
    if (model == NULL) return;
    
    if (predicted && actual) {
        model->truePositives++;
    } else if (!predicted && !actual) {
        model->trueNegatives++;
    } else if (predicted && !actual) {
        model->falsePositives++;
    } else {
        model->falseNegatives++;
    }
    
    // 更新指标
    model->precision = Regression_CalculatePrecision(model);
    model->recall = Regression_CalculateRecall(model);
    model->f1Score = Regression_CalculateF1Score(model);
}

float Regression_CalculatePrecision(const LogisticRegressionModel_t* model) {
    if (model == NULL) return 0.0f;
    
    uint32_t predictedPositives = model->truePositives + model->falsePositives;
    if (predictedPositives == 0) return 0.0f;
    
    return (float)model->truePositives / (float)predictedPositives;
}

float Regression_CalculateRecall(const LogisticRegressionModel_t* model) {
    if (model == NULL) return 0.0f;
    
    uint32_t actualPositives = model->truePositives + model->falseNegatives;
    if (actualPositives == 0) return 0.0f;
    
    return (float)model->truePositives / (float)actualPositives;
}

float Regression_CalculateF1Score(const LogisticRegressionModel_t* model) {
    if (model == NULL) return 0.0f;
    
    float precision = Regression_CalculatePrecision(model);
    float recall = Regression_CalculateRecall(model);
    
    if (precision + recall == 0.0f) return 0.0f;
    
    return 2.0f * precision * recall / (precision + recall);
}

// ==================== 从历史数据训练 ====================

bool Regression_TrainFromHistory(uint16_t lastNHours, ModelType_t type) {
    if (Storage_IsEmpty()) {
        DEBUG_PRINTLN("No history data available for training");
        return false;
    }
    
    DEBUG_PRINTF("Training model %d from last %d hours of data...\n", type, lastNHours);
    
    BatchTrainingContext_t context;
    context.modelType = type;
    context.processedCount = 0;
    context.successCount = 0;
    
    // 使用迭代器处理历史数据
    if (lastNHours > 0) {
        // 迭代指定时间范围内的数据
        // 简化实现：迭代所有数据，内部过滤
        Storage_Iterate(Regression_BatchTrainingCallback, &context);
    } else {
        Storage_Iterate(Regression_BatchTrainingCallback, &context);
    }
    
    g_modelManager.totalTrainings++;
    
    DEBUG_PRINTF("Training complete: processed=%d, success=%d\n",
                 context.processedCount, context.successCount);
    
    return (context.successCount > 0);
}

bool Regression_BatchTrainingCallback(const FeatureVector_t* entry, void* context) {
    if (entry == NULL || context == NULL) return true;
    
    BatchTrainingContext_t* ctx = (BatchTrainingContext_t*)context;
    ctx->processedCount++;
    
    float features[MAX_FEATURES];
    bool trained = false;
    
    switch (ctx->modelType) {
        case MODEL_ESCAPE_PREDICTION: {
            Regression_ExtractEscapeFeatures(entry, features);
            // 简化：使用历史分蜂风险作为标签
            bool label = (entry->swarmRiskScore >= 70.0f);
            trained = Regression_TrainLogistic(&g_modelManager.escapeModel, features, label);
            break;
        }
        case MODEL_HONEY_PRODUCTION: {
            Regression_ExtractHoneyFeatures(entry, features);
            // 简化：使用重量增加作为产蜜标签
            bool label = (entry->weightChangeRate > 0.001f);
            trained = Regression_TrainLogistic(&g_modelManager.honeyModel, features, label);
            break;
        }
        case MODEL_WEIGHT_TREND: {
            Regression_ExtractWeightFeatures(entry, features);
            // 使用重量变化率作为目标
            trained = Regression_TrainLinear(&g_modelManager.weightModel, features, entry->weightChangeRate);
            break;
        }
        case MODEL_VIBRATION_TREND: {
            Regression_ExtractVibrationFeatures(entry, features);
            // 使用振动频率作为目标
            trained = Regression_TrainLinear(&g_modelManager.vibrationModel, features, entry->vibrationFrequency);
            break;
        }
        default:
            break;
    }
    
    if (trained) {
        ctx->successCount++;
    }
    
    return true;  // 继续迭代
}

// ==================== 调试输出 ====================

void Regression_PrintModelStats(ModelType_t type) {
    DEBUG_PRINTF("\n=== Model %d Statistics ===\n", type);
    
    switch (type) {
        case MODEL_ESCAPE_PREDICTION: {
            LogisticRegressionModel_t* m = &g_modelManager.escapeModel;
            DEBUG_PRINTF("Training samples: %lu\n", m->linear.trainingSamples);
            DEBUG_PRINTF("Threshold: %.4f (adaptive: %.4f)\n", 
                         m->classThreshold, m->linear.adaptiveThreshold);
            DEBUG_PRINTF("Precision: %.2f, Recall: %.2f, F1: %.2f\n",
                         m->precision, m->recall, m->f1Score);
            DEBUG_PRINTF("Confusion: TP=%lu, TN=%lu, FP=%lu, FN=%lu\n",
                         m->truePositives, m->trueNegatives, 
                         m->falsePositives, m->falseNegatives);
            break;
        }
        case MODEL_HONEY_PRODUCTION: {
            LogisticRegressionModel_t* m = &g_modelManager.honeyModel;
            DEBUG_PRINTF("Training samples: %lu\n", m->linear.trainingSamples);
            DEBUG_PRINTF("Threshold: %.4f\n", m->classThreshold);
            DEBUG_PRINTF("Precision: %.2f, Recall: %.2f, F1: %.2f\n",
                         m->precision, m->recall, m->f1Score);
            break;
        }
        case MODEL_WEIGHT_TREND: {
            LinearRegressionModel_t* m = &g_modelManager.weightModel;
            DEBUG_PRINTF("Training samples: %lu\n", m->trainingSamples);
            DEBUG_PRINTF("Output range: [%.4f, %.4f], mean: %.4f\n",
                         m->minOutput, m->maxOutput, m->meanOutput);
            break;
        }
        case MODEL_VIBRATION_TREND: {
            LinearRegressionModel_t* m = &g_modelManager.vibrationModel;
            DEBUG_PRINTF("Training samples: %lu\n", m->trainingSamples);
            DEBUG_PRINTF("Output range: [%.4f, %.4f]\n",
                         m->minOutput, m->maxOutput);
            break;
        }
        default:
            DEBUG_PRINTLN("Unknown model type");
            break;
    }
}

void Regression_DumpAllStats(void) {
    DEBUG_PRINTLN("\n========================================");
    DEBUG_PRINTLN("         Regression Model Stats");
    DEBUG_PRINTLN("========================================");
    
    for (int i = 0; i < MODEL_TYPE_COUNT; i++) {
        Regression_PrintModelStats((ModelType_t)i);
    }
    
    DEBUG_PRINTF("\nTotal predictions: %lu\n", g_modelManager.totalPredictions);
    DEBUG_PRINTF("Total trainings: %lu\n", g_modelManager.totalTrainings);
    DEBUG_PRINTLN("========================================\n");
}
