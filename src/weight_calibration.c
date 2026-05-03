#include "weight_calibration.h"
#include "config.h"
#include "sensor_hal.h"
#include <Arduino.h>
#include <math.h>
#include <string.h>

// ==================== 全局实例 ====================

WeightSample_t g_weightHistory[WEIGHT_CURVATURE_WINDOW_SIZE * 2];
uint8_t g_weightHistoryIndex = 0;
uint8_t g_weightHistoryCount = 0;

CurvaturePoint_t g_curvatureHistory[WEIGHT_CURVATURE_WINDOW_SIZE];
InflectionPoint_t g_lastInflection;

DriftDetection_t g_driftDetection;
AutoCalibration_t g_autoCalibration;

static bool g_weightCalibInitialized = false;

// ==================== 重量历史管理 ====================

void WeightHistory_Init(void) {
    memset(g_weightHistory, 0, sizeof(g_weightHistory));
    memset(g_curvatureHistory, 0, sizeof(g_curvatureHistory));
    memset(&g_lastInflection, 0, sizeof(g_lastInflection));
    
    g_weightHistoryIndex = 0;
    g_weightHistoryCount = 0;
    
    DEBUG_PRINTLN("Weight history initialized");
}

bool WeightHistory_Add(float weight, float temperature) {
    g_weightHistory[g_weightHistoryIndex].weight = weight;
    g_weightHistory[g_weightHistoryIndex].temperature = temperature;
    g_weightHistory[g_weightHistoryIndex].timestamp = millis();
    
    g_weightHistoryIndex = (g_weightHistoryIndex + 1) % (WEIGHT_CURVATURE_WINDOW_SIZE * 2);
    
    if (g_weightHistoryCount < WEIGHT_CURVATURE_WINDOW_SIZE * 2) {
        g_weightHistoryCount++;
    }
    
    return true;
}

uint8_t WeightHistory_GetCount(void) {
    return g_weightHistoryCount;
}

bool WeightHistory_GetSample(uint8_t index, WeightSample_t* sample) {
    if (sample == NULL) return false;
    if (index >= g_weightHistoryCount) return false;
    
    uint8_t actualIndex = (g_weightHistoryIndex - 1 - index + WEIGHT_CURVATURE_WINDOW_SIZE * 2) 
                            % (WEIGHT_CURVATURE_WINDOW_SIZE * 2);
    
    memcpy(sample, &g_weightHistory[actualIndex], sizeof(WeightSample_t));
    
    return true;
}

void WeightHistory_Clear(void) {
    WeightHistory_Init();
}

// ==================== 曲率计算 (二阶差分方法) ====================

float Weight_CalculateMovingAverage(uint8_t windowSize) {
    if (g_weightHistoryCount < windowSize) return 0.0f;
    
    float sum = 0.0f;
    for (uint8_t i = 0; i < windowSize; i++) {
        WeightSample_t sample;
        if (WeightHistory_GetSample(i, &sample)) {
            sum += sample.weight;
        }
    }
    
    return sum / (float)windowSize;
}

float Weight_CalculateStandardDeviation(uint8_t windowSize) {
    if (g_weightHistoryCount < windowSize) return 0.0f;
    
    float mean = Weight_CalculateMovingAverage(windowSize);
    float sumSq = 0.0f;
    uint8_t validCount = 0;
    
    for (uint8_t i = 0; i < windowSize; i++) {
        WeightSample_t sample;
        if (WeightHistory_GetSample(i, &sample)) {
            float diff = sample.weight - mean;
            sumSq += diff * diff;
            validCount++;
        }
    }
    
    if (validCount < 2) return 0.0f;
    
    return sqrt(sumSq / (float)(validCount - 1));
}

bool Weight_IsStable(uint8_t windowSize, float threshold) {
    float stdDev = Weight_CalculateStandardDeviation(windowSize);
    return (stdDev <= threshold);
}

bool Weight_HasSignificantChange(float thresholdPercent) {
    if (g_weightHistoryCount < 2) return false;
    
    WeightSample_t latest, previous;
    if (!WeightHistory_GetSample(0, &latest)) return false;
    if (!WeightHistory_GetSample(1, &previous)) return false;
    
    if (previous.weight == 0) return false;
    
    float changePercent = fabs(latest.weight - previous.weight) / previous.weight;
    return (changePercent >= thresholdPercent);
}

float Curvature_CalculateFirstDerivative(uint8_t windowSize) {
    if (g_weightHistoryCount < windowSize + 1) return 0.0f;
    
    WeightSample_t latest, earliest;
    if (!WeightHistory_GetSample(0, &latest)) return 0.0f;
    if (!WeightHistory_GetSample(windowSize, &earliest)) return 0.0f;
    
    float weightDiff = latest.weight - earliest.weight;
    uint32_t timeDiff = latest.timestamp - earliest.timestamp;
    
    if (timeDiff == 0) return 0.0f;
    
    return weightDiff / (float)timeDiff * 1000.0f;
}

float Curvature_CalculateSecondDerivative(uint8_t windowSize) {
    if (g_weightHistoryCount < windowSize * 2 + 1) return 0.0f;
    
    float d1_1 = Curvature_CalculateFirstDerivative(windowSize);
    
    uint8_t originalCount = g_weightHistoryCount;
    g_weightHistoryCount -= windowSize;
    
    float d1_2 = Curvature_CalculateFirstDerivative(windowSize);
    
    g_weightHistoryCount = originalCount;
    
    WeightSample_t latest, middle;
    WeightHistory_GetSample(0, &latest);
    WeightHistory_GetSample(windowSize, &middle);
    
    uint32_t timeDiff = latest.timestamp - middle.timestamp;
    if (timeDiff == 0) return 0.0f;
    
    return (d1_1 - d1_2) / (float)timeDiff * 1000.0f;
}

// ==================== 二阶差分计算曲率 ====================
// 二阶差分: Δ²w[i] = w[i] - 2*w[i-1] + w[i-2]
// 曲率 = 二阶差分 / (1 + (一阶差分)^2)^(3/2)

float Curvature_CalculateCurvatureFromSecondDifference(uint8_t index) {
    if (index + 2 >= g_weightHistoryCount) return 0.0f;
    
    WeightSample_t w0, w1, w2;
    if (!WeightHistory_GetSample(index + 2, &w0)) return 0.0f;
    if (!WeightHistory_GetSample(index + 1, &w1)) return 0.0f;
    if (!WeightHistory_GetSample(index, &w2)) return 0.0f;
    
    float firstDifference = w1.weight - w0.weight;
    float secondDifference = w2.weight - 2.0f * w1.weight + w0.weight;
    
    float denominator = pow(1.0f + firstDifference * firstDifference, 1.5f);
    
    if (fabs(denominator) < 0.000001f) {
        return (secondDifference >= 0) ? 1.0e6f : -1.0e6f;
    }
    
    float curvature = secondDifference / denominator;
    
    DEBUG_PRINTF("Curvature from second difference: w0=%.3f, w1=%.3f, w2=%.3f, 1st=%.6f, 2nd=%.6f, k=%.6f\n",
                 w0.weight, w1.weight, w2.weight,
                 firstDifference, secondDifference, curvature);
    
    return curvature;
}

float Curvature_CalculateCurvature(uint8_t index) {
    return Curvature_CalculateCurvatureFromSecondDifference(index);
}

float Curvature_GetLatestCurvature(void) {
    if (g_weightHistoryCount < 3) return 0.0f;
    
    float latestCurvature = Curvature_CalculateCurvature(0);
    
    DEBUG_PRINTF("Latest curvature: %.6f\n", latestCurvature);
    
    return latestCurvature;
}

bool Curvature_IsCurvatureAboveThreshold(float threshold) {
    float latestCurvature = Curvature_GetLatestCurvature();
    
    bool aboveThreshold = (fabs(latestCurvature) > threshold);
    
    DEBUG_PRINTF("Curvature check: |%.6f| > %.6f = %s\n",
                 latestCurvature, threshold, aboveThreshold ? "YES" : "NO");
    
    return aboveThreshold;
}

float Curvature_CalculateSecondDifference(uint8_t index) {
    if (index + 2 >= g_weightHistoryCount) return 0.0f;
    
    WeightSample_t w0, w1, w2;
    if (!WeightHistory_GetSample(index + 2, &w0)) return 0.0f;
    if (!WeightHistory_GetSample(index + 1, &w1)) return 0.0f;
    if (!WeightHistory_GetSample(index, &w2)) return 0.0f;
    
    float secondDifference = w2.weight - 2.0f * w1.weight + w0.weight;
    
    DEBUG_PRINTF("Second difference at index %d: w0=%.3f, w1=%.3f, w2=%.3f, Δ²=%.6f\n",
                 index, w0.weight, w1.weight, w2.weight, secondDifference);
    
    return secondDifference;
}

float Curvature_GetAverageSecondDifference(uint8_t windowSize) {
    if (g_weightHistoryCount < windowSize + 2) return 0.0f;
    
    float sum = 0.0f;
    uint8_t validCount = 0;
    
    for (uint8_t i = 0; i < windowSize && (i + 2) < g_weightHistoryCount; i++) {
        float secondDiff = Curvature_CalculateSecondDifference(i);
        sum += fabs(secondDiff);
        validCount++;
    }
    
    if (validCount == 0) return 0.0f;
    
    float average = sum / (float)validCount;
    
    DEBUG_PRINTF("Average second difference over %d samples: %.6f\n", validCount, average);
    
    return average;
}

bool Curvature_SecondDifferenceAboveThreshold(float threshold) {
    float latestSecondDiff = Curvature_CalculateSecondDifference(0);
    float avgSecondDiff = Curvature_GetAverageSecondDifference(3);
    
    bool latestAbove = (fabs(latestSecondDiff) > threshold);
    bool avgAbove = (avgSecondDiff > threshold * 0.8f);
    
    bool result = latestAbove || avgAbove;
    
    DEBUG_PRINTF("Second diff check: latest=%.6f (%.6f), avg=%.6f (%.6f), result=%s\n",
                 latestSecondDiff, threshold, avgSecondDiff, threshold * 0.8f,
                 result ? "ABOVE" : "BELOW");
    
    return result;
}

bool Curvature_CalculateAll(void) {
    if (g_weightHistoryCount < 3) return false;
    
    memset(g_curvatureHistory, 0, sizeof(g_curvatureHistory));
    
    uint8_t maxIndex = g_weightHistoryCount - 2;
    if (maxIndex > WEIGHT_CURVATURE_WINDOW_SIZE) {
        maxIndex = WEIGHT_CURVATURE_WINDOW_SIZE;
    }
    
    for (uint8_t i = 0; i < maxIndex; i++) {
        g_curvatureHistory[i].curvature = Curvature_CalculateCurvature(i);
        g_curvatureHistory[i].firstDerivative = Curvature_CalculateFirstDerivative(3);
        g_curvatureHistory[i].secondDerivative = Curvature_CalculateSecondDerivative(3);
        
        WeightSample_t sample;
        if (WeightHistory_GetSample(i, &sample)) {
            g_curvatureHistory[i].timestamp = sample.timestamp;
        }
    }
    
    return true;
}

bool Curvature_FindInflectionPoint(InflectionPoint_t* inflection) {
    if (inflection == NULL) return false;
    if (!Curvature_CalculateAll()) return false;
    
    memset(inflection, 0, sizeof(InflectionPoint_t));
    
    bool found = false;
    float maxChange = 0.0f;
    uint8_t maxIndex = 0;
    
    for (uint8_t i = 1; i < WEIGHT_CURVATURE_WINDOW_SIZE; i++) {
        if (g_curvatureHistory[i].timestamp == 0) break;
        if (g_curvatureHistory[i-1].timestamp == 0) break;
        
        float prevCurv = g_curvatureHistory[i-1].curvature;
        float currCurv = g_curvatureHistory[i].curvature;
        
        if ((prevCurv * currCurv) < 0) {
            float change = fabs(currCurv - prevCurv);
            
            if (change > maxChange) {
                maxChange = change;
                maxIndex = i;
                found = true;
                
                if (prevCurv < 0 && currCurv >= 0) {
                    inflection->type = INFLECTION_POSITIVE;
                } else {
                    inflection->type = INFLECTION_NEGATIVE;
                }
            }
        }
    }
    
    if (found) {
        inflection->curvatureChange = maxChange;
        inflection->sampleIndex = maxIndex;
        inflection->timestamp = g_curvatureHistory[maxIndex].timestamp;
        
        if (fabs(maxChange) > WEIGHT_CURVATURE_THRESHOLD) {
            inflection->type = INFLECTION_SIGNIFICANT;
            inflection->isDriftCandidate = true;
        }
        
        memcpy(&g_lastInflection, inflection, sizeof(InflectionPoint_t));
        
        DEBUG_PRINTF("Inflection point found: type=%d, change=%.6f, index=%d\n",
                     inflection->type, inflection->curvatureChange, inflection->sampleIndex);
    }
    
    return found;
}

bool Curvature_IsSignificantDrift(const InflectionPoint_t* inflection) {
    if (inflection == NULL) return false;
    
    if (inflection->type == INFLECTION_SIGNIFICANT) {
        return true;
    }
    
    if (fabs(inflection->curvatureChange) > WEIGHT_CURVATURE_THRESHOLD * 2) {
        return true;
    }
    
    if (g_driftDetection.consecutiveInflexions >= 2) {
        return true;
    }
    
    return false;
}

// ==================== 结晶蜜漂移检测 ====================

void DriftDetection_Init(void) {
    memset(&g_driftDetection, 0, sizeof(DriftDetection_t));
    
    g_driftDetection.state = DRIFT_STATE_NORMAL;
    g_driftDetection.initialWeight = 0.0f;
    g_driftDetection.currentWeight = 0.0f;
    g_driftDetection.totalDrift = 0.0f;
    g_driftDetection.driftStartTime = 0;
    g_driftDetection.lastCalibrationTime = 0;
    g_driftDetection.calibrationPending = false;
    g_driftDetection.calibrationAttempts = 0;
    g_driftDetection.driftRate = 0.0f;
    g_driftDetection.consecutiveInflexions = 0;
    
    DEBUG_PRINTLN("Drift detection initialized");
}

void DriftDetection_Reset(void) {
    DriftDetection_Init();
}

DriftDetectState_t DriftDetection_Update(float currentWeight) {
    g_driftDetection.currentWeight = currentWeight;
    
    if (g_driftDetection.initialWeight == 0.0f) {
        g_driftDetection.initialWeight = currentWeight;
        DEBUG_PRINTF("Drift detection baseline set: %.3f kg\n", currentWeight);
        return DRIFT_STATE_NORMAL;
    }
    
    g_driftDetection.totalDrift = currentWeight - g_driftDetection.initialWeight;
    
    if (g_weightHistoryCount >= 3) {
        bool curvatureAboveThreshold = Curvature_IsCurvatureAboveThreshold(
            WEIGHT_AUTO_TARE_TRIGGER_THRESHOLD);
        bool secondDiffAboveThreshold = Curvature_SecondDifferenceAboveThreshold(
            WEIGHT_SECOND_DIFF_THRESHOLD);
        
        DEBUG_PRINTF("Curvature check: curvatureAbove=%s, secondDiffAbove=%s\n",
                     curvatureAboveThreshold ? "YES" : "NO",
                     secondDiffAboveThreshold ? "YES" : "NO");
        
        if (curvatureAboveThreshold || secondDiffAboveThreshold) {
            g_driftDetection.consecutiveInflexions++;
            
            if (g_driftDetection.consecutiveInflexions >= 2) {
                if (g_driftDetection.state != DRIFT_STATE_DETECTED) {
                    g_driftDetection.state = DRIFT_STATE_DETECTED;
                    g_driftDetection.driftStartTime = millis();
                    DEBUG_PRINTLN("Significant drift detected! Possible honey crystallization");
                }
            }
            
            if (g_driftDetection.consecutiveInflexions >= 3) {
                g_driftDetection.state = DRIFT_STATE_CALIBRATION_NEEDED;
                g_driftDetection.calibrationPending = true;
                DEBUG_PRINTLN("Auto-calibration needed due to honey crystallization drift");
            }
            
            if (curvatureAboveThreshold && g_driftDetection.consecutiveInflexions >= 2) {
                DEBUG_PRINTLN("ALERT: Curvature above threshold - triggering immediate auto-tare check");
                
                if (g_autoCalibration.autoCalibEnabled && 
                    g_autoCalibration.state == CALIB_STATE_IDLE) {
                    g_driftDetection.state = DRIFT_STATE_CALIBRATION_NEEDED;
                    g_driftDetection.calibrationPending = true;
                    DEBUG_PRINTLN("Immediate auto-tare requested due to curvature threshold breach");
                }
            }
        }
    }
    
    InflectionPoint_t inflection;
    if (Curvature_FindInflectionPoint(&inflection)) {
        if (Curvature_IsSignificantDrift(&inflection)) {
            if (g_driftDetection.consecutiveInflexions < 3) {
                g_driftDetection.consecutiveInflexions++;
            }
            
            if (g_driftDetection.consecutiveInflexions >= 2) {
                if (g_driftDetection.state != DRIFT_STATE_DETECTED) {
                    g_driftDetection.state = DRIFT_STATE_DETECTED;
                    g_driftDetection.driftStartTime = inflection.timestamp;
                    DEBUG_PRINTLN("Significant drift detected via inflection point!");
                }
            }
            
            if (g_driftDetection.consecutiveInflexions >= 3) {
                g_driftDetection.state = DRIFT_STATE_CALIBRATION_NEEDED;
                g_driftDetection.calibrationPending = true;
            }
        }
    } else {
        if (g_driftDetection.consecutiveInflexions > 0) {
            g_driftDetection.consecutiveInflexions--;
        }
    }
    
    if (g_driftDetection.driftStartTime > 0) {
        uint32_t timeDiff = millis() - g_driftDetection.driftStartTime;
        if (timeDiff > 0 && fabs(g_driftDetection.totalDrift) > 0.001f) {
            g_driftDetection.driftRate = g_driftDetection.totalDrift / ((float)timeDiff / 3600000.0f);
        }
    }
    
    if (g_driftDetection.state == DRIFT_STATE_NORMAL && g_weightHistoryCount >= 5) {
        g_driftDetection.state = DRIFT_STATE_MONITORING;
    }
    
    DEBUG_PRINTF("Drift update: state=%s, drift=%.4f kg, rate=%.4f kg/hr, inflexions=%d\n",
                 DriftDetection_GetStateString(),
                 g_driftDetection.totalDrift,
                 g_driftDetection.driftRate,
                 g_driftDetection.consecutiveInflexions);
    
    return g_driftDetection.state;
}

bool DriftDetection_IsDriftDetected(void) {
    return (g_driftDetection.state >= DRIFT_STATE_DETECTED);
}

float DriftDetection_GetTotalDrift(void) {
    return g_driftDetection.totalDrift;
}

float DriftDetection_GetDriftRate(void) {
    return g_driftDetection.driftRate;
}

bool DriftDetection_NeedsCalibration(void) {
    if (g_driftDetection.state == DRIFT_STATE_CALIBRATION_NEEDED ||
        g_driftDetection.calibrationPending) {
        return true;
    }
    
    if (g_weightHistoryCount >= 3) {
        bool secondDiffAbove = Curvature_SecondDifferenceAboveThreshold(
            WEIGHT_SECOND_DIFF_THRESHOLD);
        
        bool curvatureAbove = Curvature_IsCurvatureAboveThreshold(
            WEIGHT_AUTO_TARE_TRIGGER_THRESHOLD);
        
        bool significantDrift = false;
        InflectionPoint_t inflection;
        if (Curvature_FindInflectionPoint(&inflection)) {
            if (Curvature_IsSignificantDrift(&inflection)) {
                significantDrift = true;
            }
        }
        
        if (g_driftDetection.consecutiveInflexions >= 3) {
            significantDrift = true;
        }
        
        if (secondDiffAbove || curvatureAbove || significantDrift) {
            DEBUG_PRINTF("Needs calibration check: secondDiff=%s, curvature=%s, significantDrift=%s\n",
                         secondDiffAbove ? "YES" : "NO",
                         curvatureAbove ? "YES" : "NO",
                         significantDrift ? "YES" : "NO");
            
            if (secondDiffAbove && g_weightHistoryCount >= 5) {
                float avgSecondDiff = Curvature_GetAverageSecondDifference(3);
                if (avgSecondDiff > WEIGHT_SECOND_DIFF_THRESHOLD * 1.5f) {
                    DEBUG_PRINTF("Immediate calibration needed: avg second diff %.6f > %.6f\n",
                                 avgSecondDiff, WEIGHT_SECOND_DIFF_THRESHOLD * 1.5f);
                    g_driftDetection.calibrationPending = true;
                    return true;
                }
            }
            
            if (curvatureAbove && g_driftDetection.consecutiveInflexions >= 2) {
                DEBUG_PRINTLN("Curvature above threshold with consecutive inflexions - needs calibration");
                g_driftDetection.calibrationPending = true;
                return true;
            }
        }
    }
    
    return false;
}

const char* DriftDetection_GetStateString(void) {
    switch (g_driftDetection.state) {
        case DRIFT_STATE_NORMAL: return "NORMAL";
        case DRIFT_STATE_MONITORING: return "MONITORING";
        case DRIFT_STATE_DETECTED: return "DETECTED";
        case DRIFT_STATE_CALIBRATION_NEEDED: return "CALIBRATION_NEEDED";
        default: return "UNKNOWN";
    }
}

// ==================== 自动校准 ====================

void AutoCalibration_Init(void) {
    memset(&g_autoCalibration, 0, sizeof(AutoCalibration_t));
    
    g_autoCalibration.state = CALIB_STATE_IDLE;
    g_autoCalibration.stableWeightThreshold = 0.005f;
    g_autoCalibration.stableDurationRequired = 5000;
    g_autoCalibration.autoCalibEnabled = true;
    g_autoCalibration.lastCalibrationTime = 0;
    g_autoCalibration.calibrationCount = 0;
    
    DEBUG_PRINTLN("Auto-calibration initialized");
}

void AutoCalibration_Reset(void) {
    AutoCalibration_Init();
}

bool AutoCalibration_Enable(bool enable) {
    g_autoCalibration.autoCalibEnabled = enable;
    DEBUG_PRINTF("Auto-calibration %s\n", enable ? "enabled" : "disabled");
    return true;
}

bool AutoCalibration_CanCalibrate(void) {
    if (!g_autoCalibration.autoCalibEnabled) {
        DEBUG_PRINTLN("Auto-calibration disabled");
        return false;
    }
    
    if (g_autoCalibration.lastCalibrationTime > 0) {
        uint32_t timeSinceLastCalib = millis() - g_autoCalibration.lastCalibrationTime;
        if (timeSinceLastCalib < WEIGHT_CALIBRATION_COOLDOWN_HOURS * 3600000UL) {
            DEBUG_PRINTLN("Auto-calibration in cooldown period");
            return false;
        }
    }
    
    if (!Weight_IsStable(5, g_autoCalibration.stableWeightThreshold)) {
        DEBUG_PRINTLN("Weight not stable enough for calibration");
        return false;
    }
    
    return true;
}

uint32_t AutoCalibration_GetTimeSinceLastCalib(void) {
    if (g_autoCalibration.lastCalibrationTime == 0) return 0;
    return millis() - g_autoCalibration.lastCalibrationTime;
}

bool AutoCalibration_PerformTare(void) {
    DEBUG_PRINTLN("Performing auto-tare for honey crystallization drift...");
    
    if (!g_hx711Sensor.tare) {
        DEBUG_PRINTLN("Tare function not available");
        return false;
    }
    
    g_autoCalibration.preCalibWeight = g_driftDetection.currentWeight;
    
    if (g_hx711Sensor.tare()) {
        g_autoCalibration.postCalibWeight = 0.0f;
        g_autoCalibration.calibrationOffset = g_autoCalibration.preCalibWeight;
        g_autoCalibration.lastCalibrationTime = millis();
        g_autoCalibration.calibrationCount++;
        g_autoCalibration.state = CALIB_STATE_SUCCESS;
        
        g_driftDetection.initialWeight = 0.0f;
        g_driftDetection.totalDrift = 0.0f;
        g_driftDetection.state = DRIFT_STATE_NORMAL;
        g_driftDetection.calibrationPending = false;
        g_driftDetection.consecutiveInflexions = 0;
        
        DEBUG_PRINTF("Auto-tare successful: offset=%.3f kg, total calibrations: %lu\n",
                     g_autoCalibration.calibrationOffset,
                     g_autoCalibration.calibrationCount);
        
        return true;
    } else {
        g_autoCalibration.state = CALIB_STATE_FAILED;
        g_autoCalibration.calibrationAttempts++;
        DEBUG_PRINTLN("Auto-tare failed");
        return false;
    }
}

bool AutoCalibration_Process(void) {
    if (!g_autoCalibration.autoCalibEnabled) {
        return false;
    }
    
    switch (g_autoCalibration.state) {
        case CALIB_STATE_IDLE:
            if (DriftDetection_NeedsCalibration()) {
                g_autoCalibration.state = CALIB_STATE_WAITING_STABLE;
                g_autoCalibration.stateStartTime = millis();
                DEBUG_PRINTLN("Auto-calibration: waiting for stable weight...");
            }
            break;
            
        case CALIB_STATE_WAITING_STABLE:
            if (Weight_IsStable(5, g_autoCalibration.stableWeightThreshold)) {
                uint32_t stableTime = millis() - g_autoCalibration.stateStartTime;
                if (stableTime >= g_autoCalibration.stableDurationRequired) {
                    g_autoCalibration.state = CALIB_STATE_TARE_IN_PROGRESS;
                    DEBUG_PRINTLN("Auto-calibration: weight stable, performing tare...");
                    
                    if (AutoCalibration_PerformTare()) {
                        g_autoCalibration.state = CALIB_STATE_VERIFICATION;
                    }
                }
            } else {
                g_autoCalibration.stateStartTime = millis();
            }
            break;
            
        case CALIB_STATE_TARE_IN_PROGRESS:
            break;
            
        case CALIB_STATE_VERIFICATION:
            g_autoCalibration.state = CALIB_STATE_IDLE;
            DEBUG_PRINTLN("Auto-calibration complete");
            return true;
            
        case CALIB_STATE_SUCCESS:
        case CALIB_STATE_FAILED:
            g_autoCalibration.state = CALIB_STATE_IDLE;
            break;
    }
    
    return false;
}

const char* AutoCalibration_GetStateString(void) {
    switch (g_autoCalibration.state) {
        case CALIB_STATE_IDLE: return "IDLE";
        case CALIB_STATE_WAITING_STABLE: return "WAITING_STABLE";
        case CALIB_STATE_TARE_IN_PROGRESS: return "TARE_IN_PROGRESS";
        case CALIB_STATE_VERIFICATION: return "VERIFICATION";
        case CALIB_STATE_SUCCESS: return "SUCCESS";
        case CALIB_STATE_FAILED: return "FAILED";
        default: return "UNKNOWN";
    }
}

// ==================== 调试功能 ====================

void WeightCalibration_DumpHistory(void) {
    DEBUG_PRINTLN("\n=== Weight History ===");
    DEBUG_PRINTF("Count: %d, Index: %d\n", g_weightHistoryCount, g_weightHistoryIndex);
    
    for (uint8_t i = 0; i < g_weightHistoryCount; i++) {
        WeightSample_t sample;
        if (WeightHistory_GetSample(i, &sample)) {
            DEBUG_PRINTF("[%d] W:%.3f kg, T:%.1fC, TS:%lu\n",
                         i, sample.weight, sample.temperature, sample.timestamp);
        }
    }
}

void WeightCalibration_DumpCurvature(void) {
    DEBUG_PRINTLN("\n=== Curvature Analysis ===");
    
    for (uint8_t i = 0; i < WEIGHT_CURVATURE_WINDOW_SIZE; i++) {
        if (g_curvatureHistory[i].timestamp == 0) break;
        
        DEBUG_PRINTF("[%d] C:%.6f, d1:%.6f, d2:%.6f, TS:%lu\n",
                     i,
                     g_curvatureHistory[i].curvature,
                     g_curvatureHistory[i].firstDerivative,
                     g_curvatureHistory[i].secondDerivative,
                     g_curvatureHistory[i].timestamp);
    }
    
    DEBUG_PRINTF("\nLast Inflection: type=%d, change=%.6f, drift=%s\n",
                 g_lastInflection.type,
                 g_lastInflection.curvatureChange,
                 g_lastInflection.isDriftCandidate ? "YES" : "NO");
}

void WeightCalibration_DumpStatus(void) {
    DEBUG_PRINTLN("\n=== Weight Calibration Status ===");
    
    DEBUG_PRINTF("Drift Detection:\n");
    DEBUG_PRINTF("  State: %s\n", DriftDetection_GetStateString());
    DEBUG_PRINTF("  Initial Weight: %.3f kg\n", g_driftDetection.initialWeight);
    DEBUG_PRINTF("  Current Weight: %.3f kg\n", g_driftDetection.currentWeight);
    DEBUG_PRINTF("  Total Drift: %.3f kg\n", g_driftDetection.totalDrift);
    DEBUG_PRINTF("  Drift Rate: %.4f kg/hr\n", g_driftDetection.driftRate);
    DEBUG_PRINTF("  Consecutive Inflexions: %d\n", g_driftDetection.consecutiveInflexions);
    DEBUG_PRINTF("  Calibration Pending: %s\n", g_driftDetection.calibrationPending ? "YES" : "NO");
    
    DEBUG_PRINTF("\nAuto Calibration:\n");
    DEBUG_PRINTF("  State: %s\n", AutoCalibration_GetStateString());
    DEBUG_PRINTF("  Enabled: %s\n", g_autoCalibration.autoCalibEnabled ? "YES" : "NO");
    DEBUG_PRINTF("  Calibration Count: %lu\n", g_autoCalibration.calibrationCount);
    DEBUG_PRINTF("  Time Since Last: %lu ms\n", AutoCalibration_GetTimeSinceLastCalib());
    DEBUG_PRINTF("  Last Offset: %.3f kg\n", g_autoCalibration.calibrationOffset);
    
    DEBUG_PRINTF("\nWeight Statistics:\n");
    DEBUG_PRINTF("  Moving Average (5): %.3f kg\n", Weight_CalculateMovingAverage(5));
    DEBUG_PRINTF("  Std Deviation (5): %.3f kg\n", Weight_CalculateStandardDeviation(5));
    DEBUG_PRINTF("  Is Stable: %s\n", Weight_IsStable(5, 0.005f) ? "YES" : "NO");
}
