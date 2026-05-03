#include "prediction_model.h"
#include "data_acquisition.h"
#include "config.h"
#include "online_regression.h"
#include "persistent_storage.h"
#include <Arduino.h>
#include <string.h>
#include <math.h>

// ==================== 全局实例 ====================

ModelParameters_t g_modelParams;
FeatureWindow_t g_featureWindow;

static bool g_modelInitialized = false;
static const char* MODEL_VERSION = "2.0.0-online-regression";
static bool g_regressionModelsInitialized = false;

// ==================== 模型初始化 ====================

bool PredictionModel_InitRegressionModels(void) {
    if (g_regressionModelsInitialized) {
        DEBUG_PRINTLN("Regression models already initialized");
        return true;
    }
    
    DEBUG_PRINTLN("Initializing online regression models...");
    
    if (!Regression_Init()) {
        DEBUG_PRINTLN("Failed to initialize regression models");
        return false;
    }
    
    g_regressionModelsInitialized = true;
    
    if (Storage_GetEntryCount() >= TRAINING_MIN_SAMPLES) {
        DEBUG_PRINTLN("Training models from historical data...");
        PredictionModel_TrainFromHistory(168);
    }
    
    DEBUG_PRINTLN("Regression models initialized");
    return true;
}

bool PredictionModel_Init(void) {
    DEBUG_PRINTLN("Initializing prediction model...");
    
    PredictionModel_LoadDefaultParams();
    
    memset(&g_featureWindow, 0, sizeof(FeatureWindow_t));
    g_featureWindow.head = 0;
    g_featureWindow.count = 0;
    
    g_modelInitialized = true;
    
    PredictionModel_InitRegressionModels();
    
    DEBUG_PRINTF("Prediction model initialized, version: %s\n", MODEL_VERSION);
    DEBUG_PRINTF("Model window size: %d\n", MODEL_HISTORY_WINDOW);
    
    return true;
}

void PredictionModel_Deinit(void) {
    g_modelInitialized = false;
    g_regressionModelsInitialized = false;
    Regression_Deinit();
    DEBUG_PRINTLN("Prediction model deinitialized");
}

void PredictionModel_Reset(void) {
    DEBUG_PRINTLN("Resetting prediction model...");
    
    memset(&g_featureWindow, 0, sizeof(FeatureWindow_t));
    g_featureWindow.head = 0;
    g_featureWindow.count = 0;
    
    PredictionModel_LoadDefaultParams();
    Regression_ResetAll();
    
    g_regressionModelsInitialized = false;
    PredictionModel_InitRegressionModels();
    
    DEBUG_PRINTLN("Prediction model reset complete");
}

// ==================== 默认参数 ====================

void PredictionModel_LoadDefaultParams(void) {
    DEBUG_PRINTLN("Loading default model parameters...");
    
    g_modelParams.escapeWeightThreshold = ESCAPE_WEIGHT_DECREASE_RATE;
    g_modelParams.escapeVibrationThreshold = ESCAPE_VIBRATION_INCREASE_RATE;
    g_modelParams.escapeTemperatureMin = 15.0f;
    g_modelParams.escapeTemperatureMax = 35.0f;
    
    g_modelParams.honeyWeightGainRate = HONEY_PRODUCTION_WEIGHT_GAIN;
    g_modelParams.honeyVibrationStability = HONEY_PRODUCTION_VIBRATION_STABLE;
    g_modelParams.honeyTemperatureOptimal = 25.0f;
    
    g_modelParams.modelVersion = 2.0f;
    g_modelParams.lastUpdateTime = millis();
    
    g_modelParams.adaptiveEscapeThreshold = ESCAPE_PREDICTION_THRESHOLD;
    g_modelParams.adaptiveHoneyThreshold = HONEY_PRODUCTION_THRESHOLD;
    g_modelParams.trainingSampleCount = 0;
    
    DEBUG_PRINTLN("Default parameters loaded");
}

// ==================== 从历史数据训练 ====================

bool PredictionModel_TrainFromHistory(uint16_t lastNHours) {
    if (!g_regressionModelsInitialized) {
        if (!PredictionModel_InitRegressionModels()) {
            return false;
        }
    }
    
    bool escapeTrained = Regression_TrainFromHistory(lastNHours, MODEL_ESCAPE_PREDICTION);
    bool honeyTrained = Regression_TrainFromHistory(lastNHours, MODEL_HONEY_PRODUCTION);
    bool weightTrained = Regression_TrainFromHistory(lastNHours, MODEL_WEIGHT_TREND);
    bool vibrationTrained = Regression_TrainFromHistory(lastNHours, MODEL_VIBRATION_TREND);
    
    g_modelParams.trainingSampleCount = g_modelManager.escapeModel.linear.trainingSamples;
    
    PredictionModel_UpdateAdaptiveThresholds();
    
    DEBUG_PRINTF("Training results: escape=%s, honey=%s, weight=%s, vibration=%s\n",
                 escapeTrained ? "OK" : "N/A",
                 honeyTrained ? "OK" : "N/A",
                 weightTrained ? "OK" : "N/A",
                 vibrationTrained ? "OK" : "N/A");
    
    return escapeTrained || honeyTrained;
}

// ==================== 在线更新模型 ====================

void PredictionModel_UpdateModelWithSample(const FeatureVector_t *featureVec, 
                                            bool isEscapeLabel, 
                                            bool isHoneyLabel) {
    if (!g_regressionModelsInitialized) {
        return;
    }
    
    if (featureVec == NULL) {
        return;
    }
    
    float features[MAX_FEATURES];
    
    Regression_ExtractEscapeFeatures(featureVec, features);
    Regression_TrainLogistic(&g_modelManager.escapeModel, features, isEscapeLabel);
    
    Regression_ExtractHoneyFeatures(featureVec, features);
    Regression_TrainLogistic(&g_modelManager.honeyModel, features, isHoneyLabel);
    
    g_modelParams.trainingSampleCount++;
    
    DEBUG_PRINTF("Model updated with new sample (escapeLabel=%s, honeyLabel=%s)\n",
                 isEscapeLabel ? "true" : "false",
                 isHoneyLabel ? "true" : "false");
}

// ==================== 自适应阈值 ====================

void PredictionModel_UpdateAdaptiveThresholds(void) {
    if (!g_regressionModelsInitialized) {
        return;
    }
    
    float escapeThreshold = Regression_GetAdaptiveThreshold(MODEL_ESCAPE_PREDICTION);
    float honeyThreshold = Regression_GetAdaptiveThreshold(MODEL_HONEY_PRODUCTION);
    
    g_modelParams.adaptiveEscapeThreshold = (g_modelParams.adaptiveEscapeThreshold + escapeThreshold) / 2.0f;
    g_modelParams.adaptiveHoneyThreshold = (g_modelParams.adaptiveHoneyThreshold + honeyThreshold) / 2.0f;
    
    g_modelParams.adaptiveEscapeThreshold = Regression_Clamp(
        g_modelParams.adaptiveEscapeThreshold, 0.4f, 0.8f);
    g_modelParams.adaptiveHoneyThreshold = Regression_Clamp(
        g_modelParams.adaptiveHoneyThreshold, 0.3f, 0.7f);
    
    DEBUG_PRINTF("Adaptive thresholds updated: escape=%.3f, honey=%.3f\n",
                 g_modelParams.adaptiveEscapeThreshold,
                 g_modelParams.adaptiveHoneyThreshold);
}

float PredictionModel_GetEscapeThreshold(void) {
    return g_modelParams.adaptiveEscapeThreshold;
}

float PredictionModel_GetHoneyThreshold(void) {
    return g_modelParams.adaptiveHoneyThreshold;
}

// ==================== 特征提取 ====================

bool PredictionModel_ExtractFeatures(const SensorData_t *currentData, 
                                      ModelFeatures_t *features) {
    if (currentData == NULL || features == NULL) {
        return false;
    }
    
    memset(features, 0, sizeof(ModelFeatures_t));
    
    DataStats_t weightStats, vibrationStats, tempStats, humStats;
    
    if (DataStats_CalculateWeight(&weightStats)) {
        features->weightChangeRate = weightStats.trend;
    } else {
        features->weightChangeRate = 0.0f;
    }
    
    if (DataStats_CalculateVibration(&vibrationStats)) {
        features->vibrationTrend = vibrationStats.trend;
        features->vibrationStability = 1.0f / (vibrationStats.stdDev + 0.001f);
        features->vibrationStability = Regression_Clamp(features->vibrationStability, 0.0f, 1.0f);
    }
    
    features->avgTemperature = currentData->temperature;
    features->avgHumidity = currentData->humidity;
    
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
    
    features->spectralEntropy = 0.5f;
    features->swarmBandRatio = 0.0f;
    features->activityScore = 50.0f;
    features->beeBandEnergy = 0.0f;
    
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

bool PredictionModel_ExtractFromFeatureVector(const FeatureVector_t *vec, 
                                               ModelFeatures_t *features) {
    if (vec == NULL || features == NULL) {
        return false;
    }
    
    memset(features, 0, sizeof(ModelFeatures_t));
    
    features->weightChangeRate = vec->weightChangeRate;
    features->vibrationTrend = vec->vibrationFrequency;
    features->avgTemperature = vec->avgTemperature;
    features->avgHumidity = vec->avgHumidity;
    
    features->vibrationIncreaseRate = 1.0f;
    features->vibrationStability = 1.0f - vec->spectralEntropy;
    features->vibrationStability = Regression_Clamp(features->vibrationStability, 0.0f, 1.0f);
    
    features->spectralEntropy = vec->spectralEntropy;
    features->swarmBandRatio = vec->swarmBandRatio;
    features->activityScore = vec->activityScore;
    features->beeBandEnergy = vec->beeBandEnergy;
    
    features->timestamp = vec->timestamp;
    
    return true;
}

bool PredictionModel_AddToWindow(const ModelFeatures_t *features) {
    if (features == NULL) return false;
    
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
    
    float sumWeight = 0, sumVibTrend = 0, sumTemp = 0, sumHum = 0;
    float sumVibInc = 0, sumVibStab = 0, sumEntropy = 0, sumSwarmRatio = 0;
    
    for (uint8_t i = 0; i < g_featureWindow.count; i++) {
        uint8_t index = (g_featureWindow.head - 1 - i + MODEL_HISTORY_WINDOW) % MODEL_HISTORY_WINDOW;
        ModelFeatures_t *f = &g_featureWindow.window[index];
        
        sumWeight += f->weightChangeRate;
        sumVibTrend += f->vibrationTrend;
        sumTemp += f->avgTemperature;
        sumHum += f->avgHumidity;
        sumVibInc += f->vibrationIncreaseRate;
        sumVibStab += f->vibrationStability;
        sumEntropy += f->spectralEntropy;
        sumSwarmRatio += f->swarmBandRatio;
    }
    
    avgFeatures->weightChangeRate = sumWeight / g_featureWindow.count;
    avgFeatures->vibrationTrend = sumVibTrend / g_featureWindow.count;
    avgFeatures->avgTemperature = sumTemp / g_featureWindow.count;
    avgFeatures->avgHumidity = sumHum / g_featureWindow.count;
    avgFeatures->vibrationIncreaseRate = sumVibInc / g_featureWindow.count;
    avgFeatures->vibrationStability = sumVibStab / g_featureWindow.count;
    avgFeatures->spectralEntropy = sumEntropy / g_featureWindow.count;
    avgFeatures->swarmBandRatio = sumSwarmRatio / g_featureWindow.count;
    
    uint8_t firstIndex = (g_featureWindow.head - g_featureWindow.count + MODEL_HISTORY_WINDOW) % MODEL_HISTORY_WINDOW;
    uint8_t lastIndex = (g_featureWindow.head - 1 + MODEL_HISTORY_WINDOW) % MODEL_HISTORY_WINDOW;
    
    ModelFeatures_t *first = &g_featureWindow.window[firstIndex];
    ModelFeatures_t *last = &g_featureWindow.window[lastIndex];
    
    trendFeatures->weightChangeRate = last->weightChangeRate - first->weightChangeRate;
    trendFeatures->vibrationTrend = last->vibrationTrend - first->vibrationTrend;
    trendFeatures->vibrationIncreaseRate = last->vibrationIncreaseRate - first->vibrationIncreaseRate;
    trendFeatures->vibrationStability = last->vibrationStability - first->vibrationStability;
    trendFeatures->spectralEntropy = last->spectralEntropy - first->spectralEntropy;
    trendFeatures->swarmBandRatio = last->swarmBandRatio - first->swarmBandRatio;
    
    DEBUG_PRINTLN("--- Window Stats ---");
    DEBUG_PRINTF("Avg Weight Rate: %.4f, Trend: %.4f\n", 
                 avgFeatures->weightChangeRate, trendFeatures->weightChangeRate);
    DEBUG_PRINTF("Avg Temp: %.1fC, Avg Hum: %.1f%%\n", 
                 avgFeatures->avgTemperature, avgFeatures->avgHumidity);
    
    return true;
}

// ==================== 逃逸预警算法 ====================

float PredictionModel_CalculateEscapeProbabilityFromVector(const FeatureVector_t *vec) {
    if (vec == NULL) return 0.0f;
    
    if (g_regressionModelsInitialized) {
        float probability = Regression_PredictEscapeRisk(vec);
        
        DEBUG_PRINTF("Escape probability from regression: %.2f%%\n", probability * 100);
        return probability;
    }
    
    float probability = 0.0f;
    float totalWeight = 0.0f;
    
    if (vec->weightChangeRate < -0.005f) {
        float decreaseRatio = fabs(vec->weightChangeRate) / g_modelParams.escapeWeightThreshold;
        float score = Regression_Clamp(decreaseRatio, 0.0f, 1.0f);
        probability += score * 0.30f;
        totalWeight += 0.30f;
    }
    
    if (vec->swarmBandRatio > 0.3f) {
        float ratioScore = vec->swarmBandRatio;
        probability += ratioScore * 0.35f;
        totalWeight += 0.35f;
    }
    
    if (vec->spectralEntropy > 0.6f) {
        float entropyScore = vec->spectralEntropy;
        probability += entropyScore * 0.15f;
        totalWeight += 0.15f;
    }
    
    if (vec->activityScore > 80.0f) {
        float activityScore = (vec->activityScore - 50.0f) / 50.0f;
        activityScore = Regression_Clamp(activityScore, 0.0f, 1.0f);
        probability += activityScore * 0.10f;
        totalWeight += 0.10f;
    }
    
    if (vec->avgTemperature < g_modelParams.escapeTemperatureMin ||
        vec->avgTemperature > g_modelParams.escapeTemperatureMax) {
        probability += 0.10f;
        totalWeight += 0.10f;
    }
    
    if (totalWeight > 0) {
        probability /= totalWeight;
    }
    
    probability = Regression_Clamp(probability, 0.0f, 1.0f);
    
    DEBUG_PRINTF("Escape probability (fallback): %.2f%%\n", probability * 100);
    return probability;
}

float PredictionModel_CalculateEscapeProbability(const ModelFeatures_t *features,
                                                  const ModelFeatures_t *trend) {
    if (features == NULL) return 0.0f;
    
    FeatureVector_t vec;
    memset(&vec, 0, sizeof(FeatureVector_t));
    
    vec.weightChangeRate = features->weightChangeRate;
    vec.vibrationFrequency = features->vibrationTrend;
    vec.avgTemperature = features->avgTemperature;
    vec.avgHumidity = features->avgHumidity;
    vec.spectralEntropy = features->spectralEntropy;
    vec.swarmBandRatio = features->swarmBandRatio;
    vec.activityScore = features->activityScore;
    vec.beeBandEnergy = features->beeBandEnergy;
    
    return PredictionModel_CalculateEscapeProbabilityFromVector(&vec);
}

bool PredictionModel_DetectEscapePrecursors(const FeatureVector_t *vec) {
    if (vec == NULL) return false;
    
    bool detected = false;
    
    if (vec->swarmBandRatio >= 0.5f) {
        DEBUG_PRINTLN("Escape precursor: High swarm band ratio");
        detected = true;
    }
    
    if (vec->weightChangeRate <= -0.01f) {
        DEBUG_PRINTLN("Escape precursor: Rapid weight decrease");
        detected = true;
    }
    
    if (vec->spectralEntropy >= 0.7f) {
        DEBUG_PRINTLN("Escape precursor: High spectral entropy (high vibration variability)");
        detected = true;
    }
    
    if (vec->activityScore >= 85.0f) {
        DEBUG_PRINTLN("Escape precursor: Extreme activity level");
        detected = true;
    }
    
    if (vec->swarmRiskScore >= 70.0f) {
        DEBUG_PRINTLN("Escape precursor: High FFT swarm risk score");
        detected = true;
    }
    
    return detected;
}

uint8_t PredictionModel_CalculateHoursToEscape(float probability,
                                               const ModelFeatures_t *trend) {
    if (probability < 0.3f) {
        return 99;
    }
    
    uint8_t hours = 0;
    
    if (probability >= 0.9f) {
        hours = 6;
    } else if (probability >= 0.75f) {
        hours = 12;
    } else if (probability >= 0.6f) {
        hours = 18;
    } else {
        hours = 24;
    }
    
    if (trend != NULL) {
        if (trend->swarmBandRatio > 0.1f) {
            hours = (uint8_t)(hours * 0.7f);
        }
        if (trend->weightChangeRate < -0.005f) {
            hours = (uint8_t)(hours * 0.8f);
        }
    }
    
    if (hours > ESCAPE_PREDICTION_HOURS) {
        hours = ESCAPE_PREDICTION_HOURS;
    }
    
    DEBUG_PRINTF("Estimated hours to escape: %d (probability: %.2f)\n", hours, probability);
    
    return hours;
}

// ==================== 产蜜期预测算法 ====================

float PredictionModel_CalculateHoneyProbabilityFromVector(const FeatureVector_t *vec) {
    if (vec == NULL) return 0.0f;
    
    if (g_regressionModelsInitialized) {
        float probability = Regression_PredictHoneyProbability(vec);
        
        DEBUG_PRINTF("Honey probability from regression: %.2f%%\n", probability * 100);
        return probability;
    }
    
    float probability = 0.0f;
    float totalWeight = 0.0f;
    
    if (vec->weightChangeRate > 0.001f) {
        float gainRatio = vec->weightChangeRate / g_modelParams.honeyWeightGainRate;
        gainRatio = Regression_Clamp(gainRatio, 0.0f, 1.0f);
        probability += gainRatio * 0.35f;
        totalWeight += 0.35f;
    }
    
    if (vec->spectralEntropy < 0.5f) {
        float stability = 1.0f - vec->spectralEntropy;
        probability += stability * 0.25f;
        totalWeight += 0.25f;
    }
    
    float tempDiff = fabs(vec->avgTemperature - g_modelParams.honeyTemperatureOptimal);
    if (tempDiff < 8.0f) {
        float tempScore = 1.0f - tempDiff / 10.0f;
        tempScore = Regression_Clamp(tempScore, 0.0f, 1.0f);
        probability += tempScore * 0.15f;
        totalWeight += 0.15f;
    }
    
    if (vec->avgHumidity >= 50.0f && vec->avgHumidity <= 85.0f) {
        probability += 0.10f;
        totalWeight += 0.10f;
    }
    
    if (vec->beeBandEnergy > 0.1f) {
        float energyScore = log10(vec->beeBandEnergy + 1.0f) / 5.0f;
        energyScore = Regression_Clamp(energyScore, 0.0f, 1.0f);
        probability += energyScore * 0.10f;
        totalWeight += 0.10f;
    }
    
    if (vec->activityScore >= 30.0f && vec->activityScore <= 70.0f) {
        probability += 0.05f;
        totalWeight += 0.05f;
    }
    
    if (totalWeight > 0) {
        probability /= totalWeight;
    }
    
    probability = Regression_Clamp(probability, 0.0f, 1.0f);
    
    DEBUG_PRINTF("Honey probability (fallback): %.2f%%\n", probability * 100);
    return probability;
}

float PredictionModel_CalculateHoneyProbability(const ModelFeatures_t *features,
                                                 const ModelFeatures_t *trend) {
    if (features == NULL) return 0.0f;
    
    FeatureVector_t vec;
    memset(&vec, 0, sizeof(FeatureVector_t));
    
    vec.weightChangeRate = features->weightChangeRate;
    vec.vibrationFrequency = features->vibrationTrend;
    vec.avgTemperature = features->avgTemperature;
    vec.avgHumidity = features->avgHumidity;
    vec.spectralEntropy = features->spectralEntropy;
    vec.swarmBandRatio = features->swarmBandRatio;
    vec.activityScore = features->activityScore;
    vec.beeBandEnergy = features->beeBandEnergy;
    
    return PredictionModel_CalculateHoneyProbabilityFromVector(&vec);
}

bool PredictionModel_DetectHoneyConditions(const FeatureVector_t *vec) {
    if (vec == NULL) return false;
    
    bool conditionsGood = true;
    
    if (vec->weightChangeRate <= 0) {
        DEBUG_PRINTLN("Honey condition failed: No weight gain");
        conditionsGood = false;
    }
    
    if (vec->spectralEntropy > 0.6f) {
        DEBUG_PRINTLN("Honey condition failed: Low vibration stability");
        conditionsGood = false;
    }
    
    if (vec->avgTemperature < 15.0f || vec->avgTemperature > 35.0f) {
        DEBUG_PRINTLN("Honey condition failed: Temperature out of range");
        conditionsGood = false;
    }
    
    if (conditionsGood) {
        DEBUG_PRINTLN("Honey production conditions are good");
    }
    
    return conditionsGood;
}

float PredictionModel_CalculateProductionRate(const FeatureVector_t *vec) {
    if (vec == NULL) return 0.0f;
    
    float rate = vec->weightChangeRate;
    
    if (rate < 0) {
        return 0.0f;
    }
    
    float tempFactor = PredictionModel_GetTemperatureWeight(vec->avgTemperature);
    float humFactor = PredictionModel_GetHumidityWeight(vec->avgHumidity);
    
    rate = rate * tempFactor * humFactor;
    
    DEBUG_PRINTF("Honey Production Rate: %.4f kg/day\n", rate * 24.0f);
    
    return rate;
}

// ==================== 完整预测 ====================

bool PredictionModel_PredictEscape(FullPrediction_t *prediction) {
    if (prediction == NULL) return false;
    
    if (Storage_GetEntryCount() > 0) {
        FeatureVector_t latestVec;
        if (Storage_GetLatest(&latestVec)) {
            prediction->result.escapeProbability = 
                PredictionModel_CalculateEscapeProbabilityFromVector(&latestVec);
            
            prediction->result.hoursToEscape = 
                PredictionModel_CalculateHoursToEscape(prediction->result.escapeProbability, NULL);
            
            prediction->result.escapeRisk = 
                (prediction->result.escapeProbability >= g_modelParams.adaptiveEscapeThreshold) ||
                PredictionModel_DetectEscapePrecursors(&latestVec);
            
            prediction->confidence = PredictionModel_CalculateConfidenceFromVector(
                prediction->result.escapeProbability, &latestVec);
            
            memcpy(&prediction->features, &latestVec, sizeof(FeatureVector_t));
            prediction->predictionTime = millis();
            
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
            
            DEBUG_PRINTLN("=== Escape Prediction (Online Regression) ===");
            DEBUG_PRINTF("Risk: %s, Probability: %.1f%%\n",
                         prediction->result.escapeRisk ? "YES" : "NO",
                         prediction->result.escapeProbability * 100);
            DEBUG_PRINTF("Hours to escape: %d, Confidence: %d%%\n",
                         prediction->result.hoursToEscape, prediction->confidence);
            
            return true;
        }
    }
    
    if (g_featureWindow.count < 3) {
        DEBUG_PRINTLN("Not enough data for escape prediction");
        return false;
    }
    
    ModelFeatures_t avgFeatures, trendFeatures;
    if (!PredictionModel_GetWindowStats(&avgFeatures, &trendFeatures)) {
        return false;
    }
    
    prediction->result.escapeProbability = 
        PredictionModel_CalculateEscapeProbability(&avgFeatures, &trendFeatures);
    
    prediction->result.hoursToEscape = 
        PredictionModel_CalculateHoursToEscape(prediction->result.escapeProbability, &trendFeatures);
    
    prediction->result.escapeRisk = 
        (prediction->result.escapeProbability >= g_modelParams.adaptiveEscapeThreshold);
    
    memcpy(&prediction->features, &avgFeatures, sizeof(ModelFeatures_t));
    prediction->confidence = PredictionModel_CalculateConfidence(
        prediction->result.escapeProbability, &avgFeatures);
    
    prediction->predictionTime = millis();
    
    return true;
}

bool PredictionModel_PredictHoneyProduction(FullPrediction_t *prediction) {
    if (prediction == NULL) return false;
    
    if (Storage_GetEntryCount() > 0) {
        FeatureVector_t latestVec;
        if (Storage_GetLatest(&latestVec)) {
            prediction->result.honeyProduction = 
                PredictionModel_CalculateHoneyProbabilityFromVector(&latestVec);
            
            bool conditionsGood = PredictionModel_DetectHoneyConditions(&latestVec);
            bool isActive = (prediction->result.honeyProduction >= g_modelParams.adaptiveHoneyThreshold) && 
                            conditionsGood;
            
            prediction->result.honeyProductionRate = 
                PredictionModel_CalculateProductionRate(&latestVec);
            
            prediction->confidence = (uint8_t)(prediction->result.honeyProduction * 100);
            
            memcpy(&prediction->features, &latestVec, sizeof(FeatureVector_t));
            prediction->predictionTime = millis();
            
            if (isActive) {
                snprintf(prediction->details, sizeof(prediction->details),
                         "Honey production active! Rate: %.3f kg/day",
                         prediction->result.honeyProductionRate * 24.0f);
            } else {
                snprintf(prediction->details, sizeof(prediction->details),
                         "No honey production. Probability: %.1f%%",
                         prediction->result.honeyProduction * 100);
            }
            
            DEBUG_PRINTLN("=== Honey Production Prediction (Online Regression) ===");
            DEBUG_PRINTF("Probability: %.1f%%, Rate: %.3f kg/day\n",
                         prediction->result.honeyProduction * 100,
                         prediction->result.honeyProductionRate * 24.0f);
            DEBUG_PRINTF("Active: %s, Confidence: %d%%\n",
                         isActive ? "YES" : "NO", prediction->confidence);
            
            return true;
        }
    }
    
    if (g_featureWindow.count < 3) {
        DEBUG_PRINTLN("Not enough data for honey prediction");
        return false;
    }
    
    ModelFeatures_t avgFeatures, trendFeatures;
    if (!PredictionModel_GetWindowStats(&avgFeatures, &trendFeatures)) {
        return false;
    }
    
    prediction->result.honeyProduction = 
        PredictionModel_CalculateHoneyProbability(&avgFeatures, &trendFeatures);
    
    FeatureVector_t tempVec;
    memset(&tempVec, 0, sizeof(FeatureVector_t));
    tempVec.weightChangeRate = avgFeatures.weightChangeRate;
    tempVec.avgTemperature = avgFeatures.avgTemperature;
    
    prediction->result.honeyProductionRate = 
        PredictionModel_CalculateProductionRate(&tempVec);
    
    memcpy(&prediction->features, &avgFeatures, sizeof(ModelFeatures_t));
    prediction->confidence = PredictionModel_CalculateConfidence(
        prediction->result.honeyProduction ? 0.8f : 0.2f, &avgFeatures);
    
    prediction->predictionTime = millis();
    
    return true;
}

bool PredictionModel_RunFullPrediction(FullPrediction_t *prediction) {
    if (prediction == NULL) return false;
    
    memset(prediction, 0, sizeof(FullPrediction_t));
    
    FullPrediction_t escapePred;
    bool escapeSuccess = PredictionModel_PredictEscape(&escapePred);
    
    FullPrediction_t honeyPred;
    bool honeySuccess = PredictionModel_PredictHoneyProduction(&honeyPred);
    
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
    float tempFactor = PredictionModel_GetTemperatureWeight(temperature);
    float humFactor = PredictionModel_GetHumidityWeight(humidity);
    
    if (tempFactor < 0.7f) {
        g_modelParams.escapeVibrationThreshold *= 0.95f;
    }
    
    if (humFactor < 0.7f) {
        g_modelParams.honeyVibrationStability *= 0.95f;
    }
    
    Regression_DecayThresholds();
}

float PredictionModel_GetTemperatureWeight(float temperature) {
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
    
    confidence += (fabs(probability - 0.5f)) * 60.0f;
    
    if (Storage_GetEntryCount() >= 10) {
        confidence += 15.0f;
    } else if (Storage_GetEntryCount() >= 5) {
        confidence += 10.0f;
    }
    
    if (g_regressionModelsInitialized && 
        g_modelManager.escapeModel.linear.trainingSamples >= TRAINING_MIN_SAMPLES) {
        confidence += 10.0f;
    }
    
    confidence *= PredictionModel_GetTemperatureWeight(features->avgTemperature);
    confidence *= PredictionModel_GetHumidityWeight(features->avgHumidity);
    
    confidence = Regression_Clamp(confidence, 0.0f, 100.0f);
    
    return (uint8_t)confidence;
}

uint8_t PredictionModel_CalculateConfidenceFromVector(float probability,
                                                       const FeatureVector_t *vec) {
    if (vec == NULL) return 50;
    
    float confidence = 50.0f;
    
    confidence += (fabs(probability - 0.5f)) * 60.0f;
    
    if (Storage_GetEntryCount() >= 10) {
        confidence += 15.0f;
    } else if (Storage_GetEntryCount() >= 5) {
        confidence += 10.0f;
    }
    
    if (g_regressionModelsInitialized && 
        g_modelManager.escapeModel.linear.trainingSamples >= TRAINING_MIN_SAMPLES) {
        confidence += 10.0f;
    }
    
    confidence *= PredictionModel_GetTemperatureWeight(vec->avgTemperature);
    confidence *= PredictionModel_GetHumidityWeight(vec->avgHumidity);
    
    confidence = Regression_Clamp(confidence, 0.0f, 100.0f);
    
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

void PredictionModel_PrintModelStats(void) {
    DEBUG_PRINTLN("\n========================================");
    DEBUG_PRINTLN("      Prediction Model Statistics");
    DEBUG_PRINTLN("========================================");
    
    DEBUG_PRINTF("Model Version: %s\n", MODEL_VERSION);
    DEBUG_PRINTF("Training Samples: %lu\n", g_modelParams.trainingSampleCount);
    DEBUG_PRINTF("Feature Window Count: %d\n", g_featureWindow.count);
    DEBUG_PRINTF("Persistent Storage Entries: %d\n", Storage_GetEntryCount());
    
    DEBUG_PRINTF("\nAdaptive Thresholds:\n");
    DEBUG_PRINTF("  Escape: %.3f\n", g_modelParams.adaptiveEscapeThreshold);
    DEBUG_PRINTF("  Honey Production: %.3f\n", g_modelParams.adaptiveHoneyThreshold);
    
    if (g_regressionModelsInitialized) {
        Regression_DumpAllStats();
    } else {
        DEBUG_PRINTLN("\nRegression models not yet initialized");
    }
    
    DEBUG_PRINTLN("========================================\n");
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
    
    if (prediction->result.escapeRisk && 
        prediction->result.escapeProbability >= g_modelParams.adaptiveEscapeThreshold) {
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
             result->honeyProduction > 0.5f ? "ACTIVE" : "INACTIVE",
             result->honeyProductionRate * 24.0f);
    
    return statusStr;
}

// ==================== 特征向量转换 ====================

void PredictionModel_ConvertToFeatureVector(const ModelFeatures_t *features,
                                              const SensorData_t *sensorData,
                                              FeatureVector_t *outVector) {
    if (features == NULL || outVector == NULL) return;
    
    memset(outVector, 0, sizeof(FeatureVector_t));
    
    outVector->weightChangeRate = features->weightChangeRate;
    outVector->vibrationFrequency = features->vibrationTrend;
    outVector->avgTemperature = features->avgTemperature;
    outVector->avgHumidity = features->avgHumidity;
    
    outVector->spectralEntropy = features->spectralEntropy;
    outVector->swarmBandRatio = features->swarmBandRatio;
    outVector->activityScore = features->activityScore;
    outVector->beeBandEnergy = features->beeBandEnergy;
    
    if (sensorData != NULL) {
        outVector->weightTotal = sensorData->weight;
        outVector->batteryVoltage = sensorData->batteryVoltage;
        outVector->solarVoltage = sensorData->solarVoltage;
        outVector->wakeupReason = sensorData->wakeupReason;
    }
    
    outVector->timestamp = features->timestamp;
    outVector->sampleCount = 1;
}

// ==================== 分蜂热预警 (基于音频分析) ====================

static SwarmWarning_t g_swarmWarning;
static bool g_swarmWarningInitialized = false;

bool SwarmWarning_Init(void) {
    if (g_swarmWarningInitialized) {
        DEBUG_PRINTLN("Swarm warning already initialized");
        return true;
    }
    
    DEBUG_PRINTLN("Initializing swarm warning system...");
    
    memset(&g_swarmWarning, 0, sizeof(SwarmWarning_t));
    g_swarmWarning.level = SWARM_WARN_NONE;
    g_swarmWarning.minutesToSwarm = 99;
    
    if (!MicSensor_Init()) {
        DEBUG_PRINTLN("Warning: Mic sensor init failed");
    }
    
    WeightHistory_Init();
    DriftDetection_Init();
    AutoCalibration_Init();
    
    g_swarmWarningInitialized = true;
    
    DEBUG_PRINTLN("Swarm warning system initialized");
    DEBUG_PRINTF("Warning config: audio=%.0f%%, vibration=%.0f%%, weight=%.0f%%, env=%.0f%%\n",
                 SWARM_AUDIO_WEIGHT * 100,
                 SWARM_VIBRATION_WEIGHT * 100,
                 SWARM_WEIGHT_WEIGHT * 100,
                 SWARM_ENV_WEIGHT * 100);
    
    return true;
}

void SwarmWarning_Reset(void) {
    memset(&g_swarmWarning, 0, sizeof(SwarmWarning_t));
    g_swarmWarning.level = SWARM_WARN_NONE;
    g_swarmWarning.minutesToSwarm = 99;
    
    MicSensor_Reset();
    SwarmDetection_Reset();
    WeightHistory_Clear();
    DriftDetection_Reset();
    
    DEBUG_PRINTLN("Swarm warning system reset");
}

float SwarmWarning_CalculateRiskScore(const SensorData_t *sensorData) {
    if (sensorData == NULL) return 0.0f;
    
    float riskScore = 0.0f;
    float totalWeight = 0.0f;
    
    float audioDropPercent = SwarmDetection_GetEnergyDropPercent();
    if (audioDropPercent >= SWARM_ENERGY_DROP_THRESHOLD) {
        float audioScore = (audioDropPercent - SWARM_ENERGY_DROP_THRESHOLD) / (1.0f - SWARM_ENERGY_DROP_THRESHOLD);
        audioScore = Regression_Clamp(audioScore, 0.0f, 1.0f);
        riskScore += audioScore * SWARM_AUDIO_WEIGHT;
        totalWeight += SWARM_AUDIO_WEIGHT;
        
        DEBUG_PRINTF("Audio risk: %.2f (drop: %.1f%%)\n", audioScore, audioDropPercent * 100);
    }
    
    if (sensorData->vibrationFrequency > 0) {
        float vibrationScore = 0.0f;
        
        if (sensorData->vibrationFrequency > 250.0f) {
            vibrationScore = (sensorData->vibrationFrequency - 250.0f) / 150.0f;
            vibrationScore = Regression_Clamp(vibrationScore, 0.0f, 1.0f);
        }
        
        if (sensorData->vibrationCount > 200) {
            vibrationScore += 0.3f;
            vibrationScore = Regression_Clamp(vibrationScore, 0.0f, 1.0f);
        }
        
        riskScore += vibrationScore * SWARM_VIBRATION_WEIGHT;
        totalWeight += SWARM_VIBRATION_WEIGHT;
        
        if (vibrationScore > 0) {
            DEBUG_PRINTF("Vibration risk: %.2f (freq: %.1fHz, count: %lu)\n",
                         vibrationScore, sensorData->vibrationFrequency, sensorData->vibrationCount);
        }
    }
    
    if (sensorData->weight > 0) {
        float weightScore = 0.0f;
        
        if (WeightHistory_GetCount() >= 3) {
            float weightTrend = Curvature_CalculateFirstDerivative(3);
            if (weightTrend < -0.001f) {
                weightScore = fabs(weightTrend) / 0.01f;
                weightScore = Regression_Clamp(weightScore, 0.0f, 1.0f);
            }
        }
        
        riskScore += weightScore * SWARM_WEIGHT_WEIGHT;
        totalWeight += SWARM_WEIGHT_WEIGHT;
        
        if (weightScore > 0) {
            DEBUG_PRINTF("Weight risk: %.2f\n", weightScore);
        }
    }
    
    float tempScore = 0.0f;
    if (sensorData->temperature >= 18.0f && sensorData->temperature <= 30.0f) {
        tempScore = 1.0f;
    } else if (sensorData->temperature >= 15.0f && sensorData->temperature <= 35.0f) {
        tempScore = 0.5f;
    }
    
    riskScore += tempScore * SWARM_ENV_WEIGHT;
    totalWeight += SWARM_ENV_WEIGHT;
    
    if (totalWeight > 0) {
        riskScore /= totalWeight;
    }
    
    riskScore = Regression_Clamp(riskScore, 0.0f, 1.0f);
    
    DEBUG_PRINTF("Total swarm risk score: %.2f/1.00\n", riskScore);
    
    return riskScore;
}

bool SwarmWarning_Update(const SensorData_t *sensorData, SwarmWarning_t *warning) {
    if (!g_swarmWarningInitialized) {
        if (!SwarmWarning_Init()) {
            return false;
        }
    }
    
    if (sensorData == NULL) return false;
    
    g_swarmWarning.warningTime = millis();
    
    if (sensorData->weight > 0) {
        WeightHistory_Add(sensorData->weight, sensorData->temperature);
    }
    
    g_swarmWarning.vibrationAbnormal = (sensorData->vibrationFrequency > 250.0f) ||
                                        (sensorData->vibrationCount > 200);
    
    if (MicSensor_IsBufferFull()) {
        MicSensor_StopSampling();
        MicFFT_ComputeFFT();
        
        float swarmBandEnergy = MicFFT_GetSwarmBandEnergy();
        
        SwarmDetection_Update(swarmBandEnergy, g_swarmWarning.vibrationAbnormal);
        
        g_swarmWarning.audioEnergyDrop = ExtendedAudioHistory_GetDropPercent();
        g_swarmWarning.audioDropDuration = (float)SwarmDetection_GetDropDuration() / 60000.0f;
        
        g_swarmWarning.minutesToSwarm = SwarmDetection_GetMinutesToSwarm();
    }
    
    if (WeightHistory_GetCount() >= 3) {
        g_swarmWarning.weightTrend = Curvature_CalculateFirstDerivative(3);
    }
    
    DriftDetection_Update(sensorData->weight);
    
    g_swarmWarning.totalRiskScore = SwarmWarning_CalculateRiskScore(sensorData);
    
    float audioDropDurationSec = (float)SwarmDetection_GetDropDuration() / 1000.0f;
    bool audioDropSustained = (audioDropDurationSec >= 600.0f);
    bool vibrationAbnormal = g_swarmWarning.vibrationAbnormal;
    
    if (g_swarmWarning.audioEnergyDrop > 0.0f) {
        g_swarmWarning.minutesToSwarm = SwarmDetection_GetMinutesToSwarm();
    }
    
    DEBUG_PRINTF("Fusion check: audioDrop=%.1fs (needs 600s), vibrationAbnormal=%s, minsToSwarm=%d\n",
                 audioDropDurationSec,
                 vibrationAbnormal ? "YES" : "NO",
                 g_swarmWarning.minutesToSwarm);
    
    if (audioDropSustained && vibrationAbnormal) {
        if (g_swarmWarning.minutesToSwarm <= 60) {
            g_swarmWarning.level = SWARM_WARN_IMMINENT;
            
            if (g_swarmWarning.minutesToSwarm < 10) {
                g_swarmWarning.minutesToSwarm = 10;
            }
            
            snprintf(g_swarmWarning.warningMessage, sizeof(g_swarmWarning.warningMessage),
                     "SWARM IMMINENT! Audio dropped %.0f%% for %.1f min, vibration abnormal. Only %d min remaining!",
                     g_swarmWarning.audioEnergyDrop * 100,
                     g_swarmWarning.audioDropDuration,
                     g_swarmWarning.minutesToSwarm);
            
            DEBUG_PRINTLN("ALERT: Fusion warning triggered! Audio drop + vibration abnormal + time <= 1hr");
        } else {
            g_swarmWarning.level = SWARM_WARN_ATTENTION;
            
            snprintf(g_swarmWarning.warningMessage, sizeof(g_swarmWarning.warningMessage),
                     "High swarm risk detected. ~%d min remaining. Watch closely.",
                     g_swarmWarning.minutesToSwarm);
        }
    } else if (audioDropSustained) {
        g_swarmWarning.level = SWARM_WARN_MONITORING;
        
        snprintf(g_swarmWarning.warningMessage, sizeof(g_swarmWarning.warningMessage),
                 "Audio energy dropping for %.1f min. ~%d min remaining. Monitor vibration levels.",
                 g_swarmWarning.audioDropDuration,
                 g_swarmWarning.minutesToSwarm);
    } else if (vibrationAbnormal) {
        g_swarmWarning.level = SWARM_WARN_MONITORING;
        g_swarmWarning.minutesToSwarm = 99;
        
        snprintf(g_swarmWarning.warningMessage, sizeof(g_swarmWarning.warningMessage),
                 "Vibration abnormal detected. Check for swarm activity.");
    } else {
        g_swarmWarning.level = SWARM_WARN_NONE;
        g_swarmWarning.minutesToSwarm = 99;
        
        snprintf(g_swarmWarning.warningMessage, sizeof(g_swarmWarning.warningMessage),
                 "Normal hive activity. Risk: %.0f%%",
                 g_swarmWarning.totalRiskScore * 100);
    }
    
    if (SwarmDetection_IsSwarmImminent()) {
        g_swarmWarning.level = SWARM_WARN_IMMINENT;
        g_swarmWarning.minutesToSwarm = SwarmDetection_GetMinutesToSwarm();
        
        if (g_swarmWarning.minutesToSwarm > 15) {
            g_swarmWarning.minutesToSwarm = 15;
        }
        
        snprintf(g_swarmWarning.warningMessage, sizeof(g_swarmWarning.warningMessage),
                 "SWARM IMMINENT! ~%d min remaining. Check hive NOW!",
                 g_swarmWarning.minutesToSwarm);
    }
    
    if (warning != NULL) {
        memcpy(warning, &g_swarmWarning, sizeof(SwarmWarning_t));
    }
    
    DEBUG_PRINTF("Swarm warning update: level=%s, risk=%.2f, audioDrop=%.1fs, vibAbnormal=%s, mins=%d\n",
                 SwarmWarning_GetLevelString(g_swarmWarning.level),
                 g_swarmWarning.totalRiskScore,
                 audioDropDurationSec,
                 vibrationAbnormal ? "YES" : "NO",
                 g_swarmWarning.minutesToSwarm);
    
    return (g_swarmWarning.level >= SWARM_WARN_ATTENTION);
}

bool SwarmWarning_IsSwarmImminent(void) {
    return (g_swarmWarning.level == SWARM_WARN_IMMINENT) ||
           SwarmDetection_IsSwarmImminent();
}

SwarmWarningLevel_t SwarmWarning_GetLevel(void) {
    return g_swarmWarning.level;
}

const char* SwarmWarning_GetLevelString(SwarmWarningLevel_t level) {
    switch (level) {
        case SWARM_WARN_NONE: return "NONE";
        case SWARM_WARN_MONITORING: return "MONITORING";
        case SWARM_WARN_ATTENTION: return "ATTENTION";
        case SWARM_WARN_IMMINENT: return "IMMINENT";
        default: return "UNKNOWN";
    }
}

// ==================== 麦克风音频分析集成 ====================

bool AudioAnalysis_StartSampling(void) {
    return MicSensor_StartSampling();
}

bool AudioAnalysis_StopSampling(void) {
    return MicSensor_StopSampling();
}

bool AudioAnalysis_ProcessFrame(void) {
    if (!MicSensor_IsBufferFull()) {
        return false;
    }
    
    MicSensor_StopSampling();
    MicFFT_ComputeFFT();
    MicFFT_DebugPrintResult();
    
    float swarmEnergy = MicFFT_GetSwarmBandEnergy();
    SwarmDetection_Update(swarmEnergy, false);
    
    return true;
}

float AudioAnalysis_GetSwarmBandEnergy(void) {
    return MicFFT_GetSwarmBandEnergy();
}

float AudioAnalysis_GetEnergyDropPercent(void) {
    return SwarmDetection_GetEnergyDropPercent();
}

uint32_t AudioAnalysis_GetDropDuration(void) {
    return SwarmDetection_GetDropDuration();
}

// ==================== 重量曲率校准集成 ====================

bool WeightCalibration_Process(const SensorData_t *sensorData) {
    if (sensorData == NULL) return false;
    
    if (sensorData->weight > 0) {
        WeightHistory_Add(sensorData->weight, sensorData->temperature);
    }
    
    DriftDetection_Update(sensorData->weight);
    
    return AutoCalibration_Process();
}

bool WeightCalibration_NeedsAutoTare(void) {
    return DriftDetection_NeedsCalibration();
}

float WeightCalibration_GetDriftAmount(void) {
    return DriftDetection_GetTotalDrift();
}

float WeightCalibration_GetDriftRate(void) {
    return DriftDetection_GetDriftRate();
}

bool WeightCalibration_PerformAutoTare(void) {
    if (!AutoCalibration_CanCalibrate()) {
        DEBUG_PRINTLN("Cannot calibrate now - cooldown or weight not stable");
        return false;
    }
    
    return AutoCalibration_PerformTare();
}
