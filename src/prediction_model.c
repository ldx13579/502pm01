#include "prediction_model.h"
#include "data_acquisition.h"
#include "config.h"
#include <Arduino.h>
#include <string.h>
#include <math.h>

// ==================== 全局实例 ====================

ModelParameters_t g_modelParams;
FeatureWindow_t g_featureWindow;

static bool g_modelInitialized = false;
static const char* MODEL_VERSION = "1.0.0-lightweight";

// ==================== 模型初始化 ====================

bool PredictionModel_Init(void) {
    DEBUG_PRINTLN("Initializing prediction model...");
    
    // 加载默认参数
    PredictionModel_LoadDefaultParams();
    
    // 初始化特征窗口
    memset(&g_featureWindow, 0, sizeof(FeatureWindow_t));
    g_featureWindow.head = 0;
    g_featureWindow.count = 0;
    
    g_modelInitialized = true;
    
    DEBUG_PRINTF("Prediction model initialized, version: %s\n", MODEL_VERSION);
    DEBUG_PRINTF("Model window size: %d\n", MODEL_HISTORY_WINDOW);
    
    return true;
}

void PredictionModel_Deinit(void) {
    g_modelInitialized = false;
    DEBUG_PRINTLN("Prediction model deinitialized");
}

void PredictionModel_Reset(void) {
    DEBUG_PRINTLN("Resetting prediction model...");
    
    memset(&g_featureWindow, 0, sizeof(FeatureWindow_t));
    g_featureWindow.head = 0;
    g_featureWindow.count = 0;
    
    PredictionModel_LoadDefaultParams();
    
    DEBUG_PRINTLN("Prediction model reset complete");
}

// ==================== 默认参数 ====================

void PredictionModel_LoadDefaultParams(void) {
    DEBUG_PRINTLN("Loading default model parameters...");
    
    // 逃逸预警参数
    g_modelParams.escapeWeightThreshold = ESCAPE_WEIGHT_DECREASE_RATE;
    g_modelParams.escapeVibrationThreshold = ESCAPE_VIBRATION_INCREASE_RATE;
    g_modelParams.escapeTemperatureMin = 15.0f;
    g_modelParams.escapeTemperatureMax = 35.0f;
    
    // 产蜜期预测参数
    g_modelParams.honeyWeightGainRate = HONEY_PRODUCTION_WEIGHT_GAIN;
    g_modelParams.honeyVibrationStability = HONEY_PRODUCTION_VIBRATION_STABLE;
    g_modelParams.honeyTemperatureOptimal = 25.0f;
    
    g_modelParams.modelVersion = 1.0f;
    g_modelParams.lastUpdateTime = millis();
    
    DEBUG_PRINTLN("Default parameters loaded");
}

// ==================== 特征提取 ====================

bool PredictionModel_ExtractFeatures(const SensorData_t *currentData, 
                                      ModelFeatures_t *features) {
    if (currentData == NULL || features == NULL) {
        return false;
    }
    
    memset(features, 0, sizeof(ModelFeatures_t));
    
    // 获取历史数据统计
    DataStats_t weightStats, vibrationStats, tempStats, humStats;
    
    // 计算各指标的变化率
    if (DataStats_CalculateWeight(&weightStats)) {
        features->weightChangeRate = weightStats.trend;
    } else {
        features->weightChangeRate = 0.0f;
    }
    
    if (DataStats_CalculateVibration(&vibrationStats)) {
        features->vibrationTrend = vibrationStats.trend;
        features->vibrationStability = 1.0f / (vibrationStats.stdDev + 0.001f);
        // 归一化稳定性
        features->vibrationStability = ClampFloat(features->vibrationStability, 0.0f, 1.0f);
    }
    
    // 温度和湿度
    features->avgTemperature = currentData->temperature;
    features->avgHumidity = currentData->humidity;
    
    // 振动频率变化率 (基于历史数据)
    if (g_featureWindow.count > 0) {
        uint8_t latestIndex = (g_featureWindow.head - 1 + MODEL_HISTORY_WINDOW) % MODEL_HISTORY_WINDOW;
        float oldFreq = g_featureWindow.window[latestIndex].vibrationTrend;
        
        if (oldFreq > 0) {
            features->vibrationIncreaseRate = currentData->vibrationFrequency / oldFreq;
        } else {
            features->vibrationIncreaseRate = 1.0f;
        }
    } else {
        features->vibrationIncreaseRate = 1.0f;
    }
    
    features->timestamp = millis();
    
    DEBUG_PRINTLN("--- Features Extracted ---");
    DEBUG_PRINTF("Weight Change Rate: %.4f kg/h\n", features->weightChangeRate);
    DEBUG_PRINTF("Vibration Trend: %.2f\n", features->vibrationTrend);
    DEBUG_PRINTF("Vibration Increase Rate: %.2fx\n", features->vibrationIncreaseRate);
    DEBUG_PRINTF("Vibration Stability: %.2f\n", features->vibrationStability);
    DEBUG_PRINTF("Temperature: %.1fC, Humidity: %.1f%%\n", 
                 features->avgTemperature, features->avgHumidity);
    
    return true;
}

bool PredictionModel_AddToWindow(const ModelFeatures_t *features) {
    if (features == NULL) return false;
    
    // 添加到循环缓冲区
    memcpy(&g_featureWindow.window[g_featureWindow.head], features, sizeof(ModelFeatures_t));
    g_featureWindow.head = (g_featureWindow.head + 1) % MODEL_HISTORY_WINDOW;
    
    if (g_featureWindow.count < MODEL_HISTORY_WINDOW) {
        g_featureWindow.count++;
    }
    
    DEBUG_PRINTF("Feature added to window (count: %d)\n", g_featureWindow.count);
    return true;
}

bool PredictionModel_GetWindowStats(ModelFeatures_t *avgFeatures,
                                     ModelFeatures_t *trendFeatures) {
    if (avgFeatures == NULL || trendFeatures == NULL) return false;
    if (g_featureWindow.count < 2) return false;
    
    memset(avgFeatures, 0, sizeof(ModelFeatures_t));
    memset(trendFeatures, 0, sizeof(ModelFeatures_t));
    
    // 计算平均值
    float sumWeight = 0, sumVibTrend = 0, sumTemp = 0, sumHum = 0;
    float sumVibInc = 0, sumVibStab = 0;
    
    for (uint8_t i = 0; i < g_featureWindow.count; i++) {
        uint8_t index = (g_featureWindow.head - 1 - i + MODEL_HISTORY_WINDOW) % MODEL_HISTORY_WINDOW;
        ModelFeatures_t *f = &g_featureWindow.window[index];
        
        sumWeight += f->weightChangeRate;
        sumVibTrend += f->vibrationTrend;
        sumTemp += f->avgTemperature;
        sumHum += f->avgHumidity;
        sumVibInc += f->vibrationIncreaseRate;
        sumVibStab += f->vibrationStability;
    }
    
    avgFeatures->weightChangeRate = sumWeight / g_featureWindow.count;
    avgFeatures->vibrationTrend = sumVibTrend / g_featureWindow.count;
    avgFeatures->avgTemperature = sumTemp / g_featureWindow.count;
    avgFeatures->avgHumidity = sumHum / g_featureWindow.count;
    avgFeatures->vibrationIncreaseRate = sumVibInc / g_featureWindow.count;
    avgFeatures->vibrationStability = sumVibStab / g_featureWindow.count;
    
    // 计算趋势 (最新 - 最早)
    uint8_t firstIndex = (g_featureWindow.head - g_featureWindow.count + MODEL_HISTORY_WINDOW) % MODEL_HISTORY_WINDOW;
    uint8_t lastIndex = (g_featureWindow.head - 1 + MODEL_HISTORY_WINDOW) % MODEL_HISTORY_WINDOW;
    
    ModelFeatures_t *first = &g_featureWindow.window[firstIndex];
    ModelFeatures_t *last = &g_featureWindow.window[lastIndex];
    
    trendFeatures->weightChangeRate = last->weightChangeRate - first->weightChangeRate;
    trendFeatures->vibrationTrend = last->vibrationTrend - first->vibrationTrend;
    trendFeatures->vibrationIncreaseRate = last->vibrationIncreaseRate - first->vibrationIncreaseRate;
    trendFeatures->vibrationStability = last->vibrationStability - first->vibrationStability;
    
    DEBUG_PRINTLN("--- Window Stats ---");
    DEBUG_PRINTF("Avg Weight Rate: %.4f, Trend: %.4f\n", 
                 avgFeatures->weightChangeRate, trendFeatures->weightChangeRate);
    DEBUG_PRINTF("Avg Temp: %.1fC, Avg Hum: %.1f%%\n", 
                 avgFeatures->avgTemperature, avgFeatures->avgHumidity);
    
    return true;
}

// ==================== 逃逸预警算法 ====================

float PredictionModel_CalculateEscapeProbability(const ModelFeatures_t *features,
                                                  const ModelFeatures_t *trend) {
    if (features == NULL) return 0.0f;
    
    float probability = 0.0f;
    float weight = 0.0f;
    
    // 1. 重量减少检测 (负的变化率表示重量减少)
    float weightScore = 0.0f;
    if (features->weightChangeRate < -0.01f) {  // 重量减少
        float decreaseRatio = fabs(features->weightChangeRate) / g_modelParams.escapeWeightThreshold;
        weightScore = ClampFloat(decreaseRatio, 0.0f, 1.0f);
        weightScore *= 0.35f;  // 权重35%
        weight += 0.35f;
    }
    
    // 2. 振动频率增加检测
    float vibrationScore = 0.0f;
    if (features->vibrationIncreaseRate > 1.1f) {
        float increaseRatio = features->vibrationIncreaseRate / g_modelParams.escapeVibrationThreshold;
        vibrationScore = ClampFloat(increaseRatio, 0.0f, 1.0f);
        vibrationScore *= 0.40f;  // 权重40%
        weight += 0.40f;
    }
    
    // 3. 温度异常检测
    float tempScore = 0.0f;
    if (features->avgTemperature < g_modelParams.escapeTemperatureMin ||
        features->avgTemperature > g_modelParams.escapeTemperatureMax) {
        tempScore = 0.15f;  // 权重15%
        weight += 0.15f;
    }
    
    // 4. 振动稳定性降低 (逃逸前蜂群躁动)
    float stabilityScore = 0.0f;
    if (features->vibrationStability < 0.5f) {
        stabilityScore = (1.0f - features->vibrationStability) * 0.10f;  // 权重10%
        weight += 0.10f;
    }
    
    // 综合概率
    if (weight > 0) {
        probability = (weightScore + vibrationScore + tempScore + stabilityScore) / weight;
    }
    
    // 趋势分析增强
    if (trend != NULL) {
        // 如果振动趋势上升，增加概率
        if (trend->vibrationTrend > 0) {
            probability *= 1.2f;
        }
        // 如果重量趋势下降，增加概率
        if (trend->weightChangeRate < 0) {
            probability *= 1.15f;
        }
    }
    
    probability = ClampFloat(probability, 0.0f, 1.0f);
    
    DEBUG_PRINTF("Escape Probability Calculation:\n");
    DEBUG_PRINTF("  Weight Score: %.2f, Vibration Score: %.2f\n", weightScore, vibrationScore);
    DEBUG_PRINTF("  Temp Score: %.2f, Stability Score: %.2f\n", tempScore, stabilityScore);
    DEBUG_PRINTF("  Total Probability: %.2f\n", probability);
    
    return probability;
}

uint8_t PredictionModel_CalculateHoursToEscape(float probability,
                                               const ModelFeatures_t *trend) {
    if (probability < 0.3f) {
        return 99;  // 低风险
    }
    
    // 基于概率估算时间
    uint8_t hours = 0;
    
    // 概率越高，预计逃逸时间越近
    if (probability >= 0.9f) {
        hours = 6;   // 6小时内
    } else if (probability >= 0.7f) {
        hours = 12;  // 12小时内
    } else if (probability >= 0.5f) {
        hours = 18;  // 18小时内
    } else {
        hours = 24;  // 24小时内
    }
    
    // 根据趋势调整
    if (trend != NULL) {
        if (trend->vibrationIncreaseRate > 0.5f) {
            hours = (uint8_t)(hours * 0.7f);  // 趋势恶化，缩短时间
        }
    }
    
    // 限制在24小时内
    if (hours > ESCAPE_PREDICTION_HOURS) {
        hours = ESCAPE_PREDICTION_HOURS;
    }
    
    DEBUG_PRINTF("Estimated hours to escape: %d (probability: %.2f)\n", hours, probability);
    
    return hours;
}

bool PredictionModel_DetectEscapePrecursors(const ModelFeatures_t *features,
                                             const ModelFeatures_t *trend) {
    if (features == NULL) return false;
    
    bool detected = false;
    
    // 检查前兆特征
    // 1. 振动频率突然增加
    if (features->vibrationIncreaseRate >= g_modelParams.escapeVibrationThreshold * 0.8f) {
        DEBUG_PRINTLN("Escape precursor: High vibration increase rate");
        detected = true;
    }
    
    // 2. 重量快速减少
    if (features->weightChangeRate <= -g_modelParams.escapeWeightThreshold * 0.8f) {
        DEBUG_PRINTLN("Escape precursor: Rapid weight decrease");
        detected = true;
    }
    
    // 3. 振动稳定性下降
    if (features->vibrationStability < 0.4f) {
        DEBUG_PRINTLN("Escape precursor: Low vibration stability");
        detected = true;
    }
    
    // 4. 趋势分析
    if (trend != NULL) {
        if (trend->vibrationTrend > 10.0f) {
            DEBUG_PRINTLN("Escape precursor: Rising vibration trend");
            detected = true;
        }
        if (trend->weightChangeRate < -0.1f) {
            DEBUG_PRINTLN("Escape precursor: Falling weight trend");
            detected = true;
        }
    }
    
    return detected;
}

// ==================== 产蜜期预测算法 ====================

float PredictionModel_CalculateHoneyProbability(const ModelFeatures_t *features,
                                                 const ModelFeatures_t *trend) {
    if (features == NULL) return 0.0f;
    
    float probability = 0.0f;
    float weight = 0.0f;
    
    // 1. 重量增加检测
    float weightScore = 0.0f;
    if (features->weightChangeRate > 0.001f) {  // 重量增加
        float gainRatio = features->weightChangeRate / g_modelParams.honeyWeightGainRate;
        weightScore = ClampFloat(gainRatio, 0.0f, 1.0f);
        weightScore *= 0.40f;  // 权重40%
        weight += 0.40f;
    }
    
    // 2. 振动稳定性检测 (产蜜期蜂群稳定)
    float stabilityScore = 0.0f;
    if (features->vibrationStability >= g_modelParams.honeyVibrationStability) {
        stabilityScore = features->vibrationStability * 0.25f;  // 权重25%
        weight += 0.25f;
    }
    
    // 3. 温度适宜检测
    float tempScore = 0.0f;
    float tempDiff = fabs(features->avgTemperature - g_modelParams.honeyTemperatureOptimal);
    if (tempDiff < 5.0f) {
        tempScore = (1.0f - tempDiff / 10.0f) * 0.20f;  // 权重20%
        weight += 0.20f;
    }
    
    // 4. 湿度适宜检测 (60-80%适宜)
    float humScore = 0.0f;
    if (features->avgHumidity >= 50.0f && features->avgHumidity <= 90.0f) {
        humScore = 0.15f;  // 权重15%
        weight += 0.15f;
    }
    
    // 综合概率
    if (weight > 0) {
        probability = (weightScore + stabilityScore + tempScore + humScore) / weight;
    }
    
    probability = ClampFloat(probability, 0.0f, 1.0f);
    
    DEBUG_PRINTF("Honey Production Probability:\n");
    DEBUG_PRINTF("  Weight Score: %.2f, Stability Score: %.2f\n", weightScore, stabilityScore);
    DEBUG_PRINTF("  Temp Score: %.2f, Hum Score: %.2f\n", tempScore, humScore);
    DEBUG_PRINTF("  Total Probability: %.2f\n", probability);
    
    return probability;
}

float PredictionModel_CalculateProductionRate(const ModelFeatures_t *features) {
    if (features == NULL) return 0.0f;
    
    // 基于重量变化率估算产蜜速率
    float rate = features->weightChangeRate;
    
    // 如果重量减少，产蜜速率为0
    if (rate < 0) {
        return 0.0f;
    }
    
    // 乘以温度和湿度因子
    float tempFactor = PredictionModel_GetTemperatureWeight(features->avgTemperature);
    float humFactor = PredictionModel_GetHumidityWeight(features->avgHumidity);
    
    rate = rate * tempFactor * humFactor;
    
    DEBUG_PRINTF("Honey Production Rate: %.4f kg/day\n", rate * 24.0f);
    
    return rate;  // kg/hour
}

bool PredictionModel_DetectHoneyConditions(const ModelFeatures_t *features,
                                            const ModelFeatures_t *trend) {
    if (features == NULL) return false;
    
    bool conditionsGood = true;
    
    // 检查产蜜条件
    // 1. 重量必须增加
    if (features->weightChangeRate <= 0) {
        DEBUG_PRINTLN("Honey condition failed: No weight gain");
        conditionsGood = false;
    }
    
    // 2. 振动必须稳定
    if (features->vibrationStability < 0.5f) {
        DEBUG_PRINTLN("Honey condition failed: Low vibration stability");
        conditionsGood = false;
    }
    
    // 3. 温度必须在适宜范围内
    if (features->avgTemperature < 15.0f || features->avgTemperature > 35.0f) {
        DEBUG_PRINTLN("Honey condition failed: Temperature out of range");
        conditionsGood = false;
    }
    
    if (conditionsGood) {
        DEBUG_PRINTLN("Honey production conditions are good");
    }
    
    return conditionsGood;
}

// ==================== 完整预测 ====================

bool PredictionModel_PredictEscape(FullPrediction_t *prediction) {
    if (prediction == NULL) return false;
    if (g_featureWindow.count < 3) {
        DEBUG_PRINTLN("Not enough data for escape prediction");
        return false;
    }
    
    ModelFeatures_t avgFeatures, trendFeatures;
    
    // 获取窗口统计
    if (!PredictionModel_GetWindowStats(&avgFeatures, &trendFeatures)) {
        return false;
    }
    
    // 计算逃逸概率
    prediction->result.escapeProbability = 
        PredictionModel_CalculateEscapeProbability(&avgFeatures, &trendFeatures);
    
    // 估算时间
    prediction->result.hoursToEscape = 
        PredictionModel_CalculateHoursToEscape(prediction->result.escapeProbability, &trendFeatures);
    
    // 判断是否有风险
    prediction->result.escapeRisk = 
        (prediction->result.escapeProbability >= ESCAPE_PREDICTION_THRESHOLD) ||
        PredictionModel_DetectEscapePrecursors(&avgFeatures, &trendFeatures);
    
    // 复制特征
    memcpy(&prediction->features, &avgFeatures, sizeof(ModelFeatures_t));
    
    // 计算置信度
    prediction->confidence = PredictionModel_CalculateConfidence(
        prediction->result.escapeProbability, &avgFeatures);
    
    prediction->predictionTime = millis();
    
    // 生成详情
    if (prediction->result.escapeRisk) {
        snprintf(prediction->details, sizeof(prediction->details),
                 "Escape risk detected! Probability: %.1f%%, Estimated: %d hours",
                 prediction->result.escapeProbability * 100,
                 prediction->result.hoursToEscape);
    } else {
        snprintf(prediction->details, sizeof(prediction->details),
                 "No escape risk. Probability: %.1f%%",
                 prediction->result.escapeProbability * 100);
    }
    
    DEBUG_PRINTLN("=== Escape Prediction ===");
    DEBUG_PRINTF("Risk: %s, Probability: %.1f%%\n",
                 prediction->result.escapeRisk ? "YES" : "NO",
                 prediction->result.escapeProbability * 100);
    DEBUG_PRINTF("Hours to escape: %d, Confidence: %d%%\n",
                 prediction->result.hoursToEscape, prediction->confidence);
    
    return true;
}

bool PredictionModel_PredictHoneyProduction(FullPrediction_t *prediction) {
    if (prediction == NULL) return false;
    if (g_featureWindow.count < 3) {
        DEBUG_PRINTLN("Not enough data for honey prediction");
        return false;
    }
    
    ModelFeatures_t avgFeatures, trendFeatures;
    
    // 获取窗口统计
    if (!PredictionModel_GetWindowStats(&avgFeatures, &trendFeatures)) {
        return false;
    }
    
    // 计算产蜜概率
    prediction->result.honeyProduction = 
        PredictionModel_CalculateHoneyProbability(&avgFeatures, &trendFeatures);
    
    // 判断是否处于产蜜期
    prediction->result.honeyProduction = 
        (prediction->result.honeyProduction >= HONEY_PRODUCTION_THRESHOLD) &&
        PredictionModel_DetectHoneyConditions(&avgFeatures, &trendFeatures);
    
    // 计算产蜜速率
    prediction->result.honeyProductionRate = 
        PredictionModel_CalculateProductionRate(&avgFeatures);
    
    // 复制特征
    memcpy(&prediction->features, &avgFeatures, sizeof(ModelFeatures_t));
    
    // 计算置信度
    prediction->confidence = PredictionModel_CalculateConfidence(
        prediction->result.honeyProduction ? 0.8f : 0.2f, &avgFeatures);
    
    prediction->predictionTime = millis();
    
    // 生成详情
    if (prediction->result.honeyProduction) {
        snprintf(prediction->details, sizeof(prediction->details),
                 "Honey production active! Rate: %.3f kg/day",
                 prediction->result.honeyProductionRate * 24.0f);
    } else {
        snprintf(prediction->details, sizeof(prediction->details),
                 "No honey production. Conditions not optimal");
    }
    
    DEBUG_PRINTLN("=== Honey Production Prediction ===");
    DEBUG_PRINTF("Active: %s, Rate: %.3f kg/day\n",
                 prediction->result.honeyProduction ? "YES" : "NO",
                 prediction->result.honeyProductionRate * 24.0f);
    DEBUG_PRINTF("Confidence: %d%%\n", prediction->confidence);
    
    return true;
}

bool PredictionModel_RunFullPrediction(FullPrediction_t *prediction) {
    if (prediction == NULL) return false;
    
    memset(prediction, 0, sizeof(FullPrediction_t));
    
    // 运行逃逸预警
    FullPrediction_t escapePred;
    bool escapeSuccess = PredictionModel_PredictEscape(&escapePred);
    
    // 运行产蜜期预测
    FullPrediction_t honeyPred;
    bool honeySuccess = PredictionModel_PredictHoneyProduction(&honeyPred);
    
    // 合并结果
    if (escapeSuccess) {
        prediction->result.escapeRisk = escapePred.result.escapeRisk;
        prediction->result.escapeProbability = escapePred.result.escapeProbability;
        prediction->result.hoursToEscape = escapePred.result.hoursToEscape;
        memcpy(&prediction->features, &escapePred.features, sizeof(ModelFeatures_t));
        prediction->confidence = escapePred.confidence;
    }
    
    if (honeySuccess) {
        prediction->result.honeyProduction = honeyPred.result.honeyProduction;
        prediction->result.honeyProductionRate = honeyPred.result.honeyProductionRate;
        if (!escapeSuccess) {
            memcpy(&prediction->features, &honeyPred.features, sizeof(ModelFeatures_t));
            prediction->confidence = honeyPred.confidence;
        }
    }
    
    prediction->predictionTime = millis();
    
    return escapeSuccess || honeySuccess;
}

// ==================== 辅助函数 ====================

void PredictionModel_AdjustThresholds(float temperature, float humidity) {
    // 根据环境温度调整阈值
    float tempFactor = PredictionModel_GetTemperatureWeight(temperature);
    float humFactor = PredictionModel_GetHumidityWeight(humidity);
    
    // 温度不适宜时，降低逃逸预警阈值（更敏感）
    if (tempFactor < 0.7f) {
        g_modelParams.escapeVibrationThreshold *= 0.9f;
    }
    
    // 湿度不适宜时，降低产蜜预测阈值
    if (humFactor < 0.7f) {
        g_modelParams.honeyVibrationStability *= 0.9f;
    }
}

float PredictionModel_GetTemperatureWeight(float temperature) {
    // 温度权重函数 - 20-30C最佳
    if (temperature < 10.0f || temperature > 40.0f) {
        return 0.3f;
    } else if (temperature < 15.0f || temperature > 35.0f) {
        return 0.5f;
    } else if (temperature < 20.0f || temperature > 30.0f) {
        return 0.8f;
    } else {
        return 1.0f;
    }
}

float PredictionModel_GetHumidityWeight(float humidity) {
    // 湿度权重函数 - 50-80%最佳
    if (humidity < 30.0f || humidity > 95.0f) {
        return 0.3f;
    } else if (humidity < 40.0f || humidity > 90.0f) {
        return 0.5f;
    } else if (humidity < 50.0f || humidity > 80.0f) {
        return 0.8f;
    } else {
        return 1.0f;
    }
}

uint8_t PredictionModel_CalculateConfidence(float probability,
                                             const ModelFeatures_t *features) {
    if (features == NULL) return 50;
    
    float confidence = 50.0f;
    
    // 基于概率
    confidence += (probability - 0.5f) * 30.0f;
    
    // 基于数据量
    if (g_featureWindow.count >= MODEL_HISTORY_WINDOW) {
        confidence += 15.0f;
    } else if (g_featureWindow.count >= 6) {
        confidence += 10.0f;
    }
    
    // 基于温度和湿度适宜度
    confidence *= PredictionModel_GetTemperatureWeight(features->avgTemperature);
    confidence *= PredictionModel_GetHumidityWeight(features->avgHumidity);
    
    // 限制在0-100
    confidence = ClampFloat(confidence, 0.0f, 100.0f);
    
    return (uint8_t)confidence;
}

const char* PredictionModel_GetConfidenceString(uint8_t confidence) {
    if (confidence >= 80) return "HIGH";
    if (confidence >= 50) return "MEDIUM";
    return "LOW";
}

const char* PredictionModel_GetVersion(void) {
    return MODEL_VERSION;
}

uint32_t PredictionModel_GetFeatureCount(void) {
    return MODEL_INPUT_FEATURES;
}

uint8_t PredictionModel_GetWindowSize(void) {
    return MODEL_HISTORY_WINDOW;
}

// ==================== 参数管理 ====================

bool PredictionModel_UpdateParams(const ModelParameters_t *newParams) {
    if (newParams == NULL) return false;
    
    memcpy(&g_modelParams, newParams, sizeof(ModelParameters_t));
    g_modelParams.lastUpdateTime = millis();
    
    DEBUG_PRINTLN("Model parameters updated");
    return true;
}

void PredictionModel_GetParams(ModelParameters_t *params) {
    if (params == NULL) return;
    memcpy(params, &g_modelParams, sizeof(ModelParameters_t));
}

// ==================== 预警相关 ====================

bool PredictionModel_ShouldAlert(const FullPrediction_t *prediction) {
    if (prediction == NULL) return false;
    
    // 逃逸风险高时需要预警
    if (prediction->result.escapeRisk && 
        prediction->result.escapeProbability >= ESCAPE_PREDICTION_THRESHOLD) {
        return true;
    }
    
    return false;
}

const char* PredictionModel_GetAlertMessage(const FullPrediction_t *prediction) {
    if (prediction == NULL) return "";
    
    static char alertMsg[256];
    
    if (prediction->result.escapeRisk) {
        snprintf(alertMsg, sizeof(alertMsg),
                 "HIVE ESCAPE ALERT! Probability: %.1f%%, Estimated Time: %d hours",
                 prediction->result.escapeProbability * 100,
                 prediction->result.hoursToEscape);
    } else {
        snprintf(alertMsg, sizeof(alertMsg), "No active alerts");
    }
    
    return alertMsg;
}

const char* PredictionModel_GetStatusString(const PredictionResult_t *result) {
    if (result == NULL) return "UNKNOWN";
    
    static char statusStr[128];
    
    snprintf(statusStr, sizeof(statusStr),
             "Escape: %s (%.1f%%, %dh), Honey: %s (%.3f kg/d)",
             result->escapeRisk ? "RISK" : "OK",
             result->escapeProbability * 100,
             result->hoursToEscape,
             result->honeyProduction ? "ACTIVE" : "INACTIVE",
             result->honeyProductionRate * 24.0f);
    
    return statusStr;
}
