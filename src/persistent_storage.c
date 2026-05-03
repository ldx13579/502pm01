#include "persistent_storage.h"
#include "config.h"
#include <Arduino.h>
#include <EEPROM.h>
#include <string.h>
#include <math.h>

// ==================== 全局实例 ====================

StorageHeader_t g_storageHeader;
FeatureVector_t g_currentFeature;
RegressionModel_t g_regressionModel;

static bool g_storageInitialized = false;

// ==================== EEPROM辅助函数 ====================

static void EEPROM_ReadBytes(int address, void* data, size_t length) {
    uint8_t* ptr = (uint8_t*)data;
    for (size_t i = 0; i < length; i++) {
        ptr[i] = EEPROM.read(address + i);
    }
}

static void EEPROM_WriteBytes(int address, const void* data, size_t length) {
    const uint8_t* ptr = (const uint8_t*)data;
    for (size_t i = 0; i < length; i++) {
        EEPROM.write(address + i, ptr[i]);
    }
}

// ==================== 存储头读写 ====================

static bool Storage_ReadHeader(void) {
    EEPROM_ReadBytes(ADDR_MAGIC, &g_storageHeader.magic, 4);
    EEPROM_ReadBytes(ADDR_VERSION, &g_storageHeader.version, 2);
    EEPROM_ReadBytes(ADDR_HEAD_INDEX, &g_storageHeader.headIndex, 2);
    EEPROM_ReadBytes(ADDR_TAIL_INDEX, &g_storageHeader.tailIndex, 2);
    EEPROM_ReadBytes(ADDR_ENTRY_COUNT, &g_storageHeader.entryCount, 2);
    EEPROM_ReadBytes(ADDR_CALIBRATION_OFFSET, &g_storageHeader.calibrationOffset, 4);
    EEPROM_ReadBytes(ADDR_CALIBRATION_SCALE, &g_storageHeader.calibrationScale, 4);
    
    DEBUG_PRINTLN("Storage header read from EEPROM");
    return true;
}

static bool Storage_WriteHeader(void) {
    EEPROM_WriteBytes(ADDR_MAGIC, &g_storageHeader.magic, 4);
    EEPROM_WriteBytes(ADDR_VERSION, &g_storageHeader.version, 2);
    EEPROM_WriteBytes(ADDR_HEAD_INDEX, &g_storageHeader.headIndex, 2);
    EEPROM_WriteBytes(ADDR_TAIL_INDEX, &g_storageHeader.tailIndex, 2);
    EEPROM_WriteBytes(ADDR_ENTRY_COUNT, &g_storageHeader.entryCount, 2);
    EEPROM_WriteBytes(ADDR_CALIBRATION_OFFSET, &g_storageHeader.calibrationOffset, 4);
    EEPROM_WriteBytes(ADDR_CALIBRATION_SCALE, &g_storageHeader.calibrationScale, 4);
    
    EEPROM.commit();
    
    DEBUG_PRINTLN("Storage header written to EEPROM");
    return true;
}

// ==================== 条目读写 ====================

static bool Storage_ReadEntry(uint16_t index, FeatureVector_t* entry) {
    if (entry == NULL) return false;
    if (index >= MAX_STORAGE_ENTRIES) return false;
    
    int address = ADDR_DATA_START + index * ENTRY_SIZE;
    EEPROM_ReadBytes(address, entry, sizeof(FeatureVector_t));
    
    return true;
}

static bool Storage_WriteEntry(uint16_t index, const FeatureVector_t* entry) {
    if (entry == NULL) return false;
    if (index >= MAX_STORAGE_ENTRIES) return false;
    
    int address = ADDR_DATA_START + index * ENTRY_SIZE;
    EEPROM_WriteBytes(address, entry, sizeof(FeatureVector_t));
    EEPROM.commit();
    
    DEBUG_PRINTF("Entry written to index %d\n", index);
    return true;
}

// ==================== 存储初始化 ====================

bool Storage_Init(void) {
    DEBUG_PRINTLN("Initializing persistent storage...");
    DEBUG_PRINTF("EEPROM size: %d bytes, Max entries: %d\n", 
                 EEPROM_SIZE, MAX_STORAGE_ENTRIES);
    DEBUG_PRINTF("Entry size: %d bytes, Data start: %d\n", 
                 ENTRY_SIZE, ADDR_DATA_START);
    
    // 初始化EEPROM
    EEPROM.begin(EEPROM_SIZE);
    
    // 读取头信息
    Storage_ReadHeader();
    
    // 检查魔数
    if (g_storageHeader.magic != STORAGE_MAGIC) {
        DEBUG_PRINTLN("Magic number not found, formatting storage...");
        if (!Storage_Format()) {
            DEBUG_PRINTLN("Storage format failed");
            return false;
        }
    }
    
    // 检查版本
    if (g_storageHeader.version != STORAGE_VERSION) {
        DEBUG_PRINTF("Version mismatch: stored=%d, current=%d, formatting...\n",
                     g_storageHeader.version, STORAGE_VERSION);
        if (!Storage_Format()) {
            return false;
        }
    }
    
    // 检查完整性
    if (!Storage_CheckIntegrity()) {
        DEBUG_PRINTLN("Storage integrity check failed, resetting...");
        Storage_ResetCounters();
    }
    
    // 加载回归模型
    Storage_LoadRegressionModel(&g_regressionModel);
    
    // 初始化当前特征向量
    FeatureVector_Init(&g_currentFeature);
    
    g_storageInitialized = true;
    
    DEBUG_PRINTLN("=== Storage Status ===");
    DEBUG_PRINTF("Magic: 0x%08lX\n", g_storageHeader.magic);
    DEBUG_PRINTF("Version: %d\n", g_storageHeader.version);
    DEBUG_PRINTF("Head: %d, Tail: %d, Count: %d\n",
                 g_storageHeader.headIndex, g_storageHeader.tailIndex, g_storageHeader.entryCount);
    DEBUG_PRINTF("Calibration: offset=%.2f, scale=%.2f\n",
                 g_storageHeader.calibrationOffset, g_storageHeader.calibrationScale);
    DEBUG_PRINTLN("Persistent storage initialized");
    
    return true;
}

void Storage_Deinit(void) {
    if (g_storageInitialized) {
        // 保存任何待写入的数据
        EEPROM.commit();
        EEPROM.end();
        g_storageInitialized = false;
    }
    DEBUG_PRINTLN("Persistent storage deinitialized");
}

bool Storage_Format(void) {
    DEBUG_PRINTLN("Formatting persistent storage...");
    
    // 清除所有数据
    for (int i = 0; i < EEPROM_SIZE; i++) {
        EEPROM.write(i, 0xFF);
    }
    
    // 初始化头信息
    g_storageHeader.magic = STORAGE_MAGIC;
    g_storageHeader.version = STORAGE_VERSION;
    g_storageHeader.headIndex = 0;
    g_storageHeader.tailIndex = 0;
    g_storageHeader.entryCount = 0;
    g_storageHeader.calibrationOffset = HX711_OFFSET;
    g_storageHeader.calibrationScale = HX711_CALIBRATION_FACTOR;
    g_storageHeader.lastUpdateTime = 0;
    g_storageHeader.bootCount = 0;
    
    // 写入头信息
    Storage_WriteHeader();
    
    // 重置回归模型
    Storage_ResetRegressionModel();
    
    DEBUG_PRINTLN("Storage format complete");
    return true;
}

bool Storage_CheckIntegrity(void) {
    // 检查魔数
    if (g_storageHeader.magic != STORAGE_MAGIC) {
        return false;
    }
    
    // 检查版本
    if (g_storageHeader.version != STORAGE_VERSION) {
        return false;
    }
    
    // 检查索引范围
    if (g_storageHeader.headIndex >= MAX_STORAGE_ENTRIES ||
        g_storageHeader.tailIndex >= MAX_STORAGE_ENTRIES) {
        return false;
    }
    
    // 检查计数一致性
    if (g_storageHeader.entryCount > MAX_STORAGE_ENTRIES) {
        return false;
    }
    
    return true;
}

void Storage_ResetCounters(void) {
    g_storageHeader.headIndex = 0;
    g_storageHeader.tailIndex = 0;
    g_storageHeader.entryCount = 0;
    Storage_WriteHeader();
    DEBUG_PRINTLN("Storage counters reset");
}

// ==================== 数据读写 ====================

bool Storage_AddEntry(const FeatureVector_t* entry) {
    if (entry == NULL) return false;
    if (!g_storageInitialized) return false;
    
    // 检查是否已满
    if (g_storageHeader.entryCount >= MAX_STORAGE_ENTRIES) {
        // 循环覆盖：移动尾指针
        g_storageHeader.tailIndex = (g_storageHeader.tailIndex + 1) % MAX_STORAGE_ENTRIES;
    } else {
        // 增加计数
        g_storageHeader.entryCount++;
    }
    
    // 写入新条目到头位置
    if (!Storage_WriteEntry(g_storageHeader.headIndex, entry)) {
        return false;
    }
    
    // 移动头指针
    g_storageHeader.headIndex = (g_storageHeader.headIndex + 1) % MAX_STORAGE_ENTRIES;
    
    // 更新头信息
    g_storageHeader.lastUpdateTime = millis();
    Storage_WriteHeader();
    
    DEBUG_PRINTF("Entry added at index %d, total count: %d\n",
                 (g_storageHeader.headIndex - 1 + MAX_STORAGE_ENTRIES) % MAX_STORAGE_ENTRIES,
                 g_storageHeader.entryCount);
    
    return true;
}

bool Storage_GetLatest(FeatureVector_t* entry) {
    if (entry == NULL) return false;
    if (g_storageHeader.entryCount == 0) return false;
    
    // 最新条目是head前一个位置
    uint16_t latestIndex = (g_storageHeader.headIndex - 1 + MAX_STORAGE_ENTRIES) % MAX_STORAGE_ENTRIES;
    return Storage_ReadEntry(latestIndex, entry);
}

bool Storage_GetEntry(uint16_t index, FeatureVector_t* entry) {
    if (entry == NULL) return false;
    if (index >= g_storageHeader.entryCount) return false;
    
    // 计算实际索引：从最新到最旧
    uint16_t actualIndex = (g_storageHeader.headIndex - 1 - index + MAX_STORAGE_ENTRIES) % MAX_STORAGE_ENTRIES;
    return Storage_ReadEntry(actualIndex, entry);
}

bool Storage_GetEntryByAge(uint16_t hoursAgo, FeatureVector_t* entry) {
    if (entry == NULL) return false;
    if (hoursAgo >= MAX_HISTORY_HOURS) return false;
    
    // 简单实现：遍历查找最接近的时间戳
    // 实际应用中可能需要更高效的搜索
    FeatureVector_t temp;
    uint32_t targetAge = hoursAgo * 3600 * 1000;  // 转换为毫秒
    uint32_t now = millis();
    
    for (uint16_t i = 0; i < g_storageHeader.entryCount; i++) {
        if (!Storage_GetEntry(i, &temp)) continue;
        
        uint32_t age = now - temp.timestamp;
        if (age <= targetAge + 3600000) {  // 1小时容差
            memcpy(entry, &temp, sizeof(FeatureVector_t));
            return true;
        }
    }
    
    return false;
}

uint16_t Storage_GetEntryCount(void) {
    return g_storageHeader.entryCount;
}

uint16_t Storage_GetHeadIndex(void) {
    return g_storageHeader.headIndex;
}

uint16_t Storage_GetTailIndex(void) {
    return g_storageHeader.tailIndex;
}

bool Storage_IsFull(void) {
    return (g_storageHeader.entryCount >= MAX_STORAGE_ENTRIES);
}

bool Storage_IsEmpty(void) {
    return (g_storageHeader.entryCount == 0);
}

// ==================== 数据迭代 ====================

bool Storage_Iterate(StorageIterator_t iterator, void* context) {
    if (iterator == NULL) return false;
    
    for (uint16_t i = 0; i < g_storageHeader.entryCount; i++) {
        FeatureVector_t entry;
        if (!Storage_GetEntry(i, &entry)) continue;
        
        if (!iterator(&entry, context)) {
            return false;  // 迭代被中断
        }
    }
    
    return true;
}

bool Storage_IterateLastN(uint16_t count, StorageIterator_t iterator, void* context) {
    if (iterator == NULL) return false;
    if (count > g_storageHeader.entryCount) {
        count = g_storageHeader.entryCount;
    }
    
    for (uint16_t i = 0; i < count; i++) {
        FeatureVector_t entry;
        if (!Storage_GetEntry(i, &entry)) continue;
        
        if (!iterator(&entry, context)) {
            return false;
        }
    }
    
    return true;
}

// ==================== 统计计算 ====================

bool Storage_CalculateStats(uint16_t lastNHours, StatisticsSummary_t* stats) {
    if (stats == NULL) return false;
    if (g_storageHeader.entryCount == 0) return false;
    
    memset(stats, 0, sizeof(StatisticsSummary_t));
    
    float sumWeight = 0, sumVibration = 0, sumTemp = 0, sumHumidity = 0, sumActivity = 0;
    float maxSwarmRisk = 0;
    uint16_t count = 0;
    uint32_t now = millis();
    uint32_t maxAge = lastNHours * 3600 * 1000;  // 转换为毫秒
    
    for (uint16_t i = 0; i < g_storageHeader.entryCount; i++) {
        FeatureVector_t entry;
        if (!Storage_GetEntry(i, &entry)) continue;
        
        // 检查时间范围
        uint32_t age = now - entry.timestamp;
        if (age > maxAge && lastNHours > 0) continue;
        
        sumWeight += entry.weightChangeRate;
        sumVibration += entry.vibrationFrequency;
        sumTemp += entry.avgTemperature;
        sumHumidity += entry.avgHumidity;
        sumActivity += entry.activityScore;
        
        if (entry.swarmRiskScore > maxSwarmRisk) {
            maxSwarmRisk = entry.swarmRiskScore;
        }
        
        if (count == 0) {
            stats->timeSpanHours = age / 3600000;
        }
        count++;
    }
    
    if (count == 0) return false;
    
    stats->avgWeightChange = sumWeight / count;
    stats->avgVibrationFreq = sumVibration / count;
    stats->avgTemperature = sumTemp / count;
    stats->avgHumidity = sumHumidity / count;
    stats->avgActivity = sumActivity / count;
    stats->maxSwarmRisk = maxSwarmRisk;
    stats->entryCount = count;
    
    // 计算趋势
    float weightTrend, vibrationTrend, tempTrend;
    Storage_CalculateTrend(lastNHours, &weightTrend, &vibrationTrend, &tempTrend);
    stats->weightTrend = weightTrend;
    stats->vibrationTrend = vibrationTrend;
    stats->temperatureTrend = tempTrend;
    
    return true;
}

bool Storage_CalculateTrend(uint16_t lastNHours, 
                              float* weightTrend, 
                              float* vibrationTrend,
                              float* tempTrend) {
    if (weightTrend == NULL || vibrationTrend == NULL || tempTrend == NULL) return false;
    if (g_storageHeader.entryCount < 2) {
        *weightTrend = 0;
        *vibrationTrend = 0;
        *tempTrend = 0;
        return false;
    }
    
    // 简单线性回归计算趋势
    // 使用最早和最新的数据点
    
    FeatureVector_t first, last;
    uint32_t now = millis();
    uint32_t maxAge = lastNHours * 3600 * 1000;
    
    // 获取最新数据
    if (!Storage_GetLatest(&last)) {
        return false;
    }
    
    // 查找符合时间范围的最早数据
    bool foundFirst = false;
    for (uint16_t i = g_storageHeader.entryCount - 1; i > 0; i--) {
        FeatureVector_t temp;
        if (!Storage_GetEntry(i, &temp)) continue;
        
        uint32_t age = now - temp.timestamp;
        if (age <= maxAge || lastNHours == 0) {
            memcpy(&first, &temp, sizeof(FeatureVector_t));
            foundFirst = true;
            break;
        }
    }
    
    if (!foundFirst) {
        // 如果找不到符合条件的最早数据，使用前一个
        if (g_storageHeader.entryCount >= 2) {
            Storage_GetEntry(1, &first);
            foundFirst = true;
        }
    }
    
    if (!foundFirst) {
        *weightTrend = 0;
        *vibrationTrend = 0;
        *tempTrend = 0;
        return false;
    }
    
    // 计算变化量
    *weightTrend = last.weightChangeRate - first.weightChangeRate;
    *vibrationTrend = last.vibrationFrequency - first.vibrationFrequency;
    *tempTrend = last.avgTemperature - first.avgTemperature;
    
    DEBUG_PRINTF("Trend calculation:\n");
    DEBUG_PRINTF("  Weight: first=%.4f, last=%.4f, trend=%.4f\n",
                 first.weightChangeRate, last.weightChangeRate, *weightTrend);
    DEBUG_PRINTF("  Vibration: first=%.2f, last=%.2f, trend=%.2f\n",
                 first.vibrationFrequency, last.vibrationFrequency, *vibrationTrend);
    DEBUG_PRINTF("  Temperature: first=%.1f, last=%.1f, trend=%.2f\n",
                 first.avgTemperature, last.avgTemperature, *tempTrend);
    
    return true;
}

float Storage_CalculateWeightChangeRate(uint16_t hours) {
    if (g_storageHeader.entryCount < 2) return 0.0f;
    
    StatisticsSummary_t stats;
    if (Storage_CalculateStats(hours, &stats)) {
        return stats.weightTrend;
    }
    return 0.0f;
}

float Storage_CalculateVibrationChangeRate(uint16_t hours) {
    if (g_storageHeader.entryCount < 2) return 0.0f;
    
    StatisticsSummary_t stats;
    if (Storage_CalculateStats(hours, &stats)) {
        return stats.vibrationTrend;
    }
    return 0.0f;
}

// ==================== 校准参数存储 ====================

bool Storage_SaveCalibration(float offset, float scale) {
    g_storageHeader.calibrationOffset = offset;
    g_storageHeader.calibrationScale = scale;
    return Storage_WriteHeader();
}

bool Storage_LoadCalibration(float* offset, float* scale) {
    if (offset == NULL || scale == NULL) return false;
    
    *offset = g_storageHeader.calibrationOffset;
    *scale = g_storageHeader.calibrationScale;
    return true;
}

// ==================== 回归模型存储 ====================

bool Storage_SaveRegressionModel(const RegressionModel_t* model) {
    if (model == NULL) return false;
    
    // 保存在EEPROM的保留区域 (从ADDR_RESERVED开始)
    int address = ADDR_RESERVED;
    EEPROM_WriteBytes(address, model, sizeof(RegressionModel_t));
    EEPROM.commit();
    
    memcpy(&g_regressionModel, model, sizeof(RegressionModel_t));
    
    DEBUG_PRINTLN("Regression model saved to EEPROM");
    return true;
}

bool Storage_LoadRegressionModel(RegressionModel_t* model) {
    if (model == NULL) return false;
    
    int address = ADDR_RESERVED;
    EEPROM_ReadBytes(address, model, sizeof(RegressionModel_t));
    
    // 检查是否有有效数据 (通过检查合理的数值范围)
    if (model->learningRate <= 0 || model->learningRate > 1.0f) {
        // 无效数据，使用默认值
        Storage_ResetRegressionModel();
        memcpy(model, &g_regressionModel, sizeof(RegressionModel_t));
        return false;
    }
    
    DEBUG_PRINTLN("Regression model loaded from EEPROM");
    return true;
}

bool Storage_ResetRegressionModel(void) {
    memset(&g_regressionModel, 0, sizeof(RegressionModel_t));
    
    // 默认参数
    g_regressionModel.weightSlope = 0.0f;
    g_regressionModel.weightIntercept = 0.0f;
    g_regressionModel.vibrationSlope = 0.0f;
    g_regressionModel.vibrationIntercept = 0.0f;
    g_regressionModel.escapeThreshold = 0.7f;
    g_regressionModel.honeyThreshold = 0.6f;
    g_regressionModel.trainingSamples = 0;
    g_regressionModel.lastTrainingTime = 0;
    g_regressionModel.learningRate = 0.01f;
    
    return Storage_SaveRegressionModel(&g_regressionModel);
}

// ==================== 特征向量辅助函数 ====================

void FeatureVector_Init(FeatureVector_t* vec) {
    if (vec == NULL) return;
    memset(vec, 0, sizeof(FeatureVector_t));
    vec->timestamp = millis();
}

void FeatureVector_FromSensorData(FeatureVector_t* vec, const SensorData_t* sensor) {
    if (vec == NULL || sensor == NULL) return;
    
    FeatureVector_Init(vec);
    
    vec->weightTotal = sensor->weight;
    vec->vibrationFrequency = sensor->vibrationFrequency;
    vec->avgTemperature = sensor->temperature;
    vec->avgHumidity = sensor->humidity;
    vec->batteryVoltage = sensor->batteryVoltage;
    vec->solarVoltage = sensor->solarVoltage;
    vec->sampleCount = 1;
    vec->wakeupReason = sensor->wakeupReason;
}

void FeatureVector_AddFFTData(FeatureVector_t* vec, const FFT_Result_t* fftResult) {
    if (vec == NULL || fftResult == NULL) return;
    
    vec->vibrationEnergy = fftResult->totalEnergy;
    vec->spectralCentroid = fftResult->spectralCentroid;
    vec->spectralEntropy = fftResult->spectralEntropy;
    vec->dominantFrequency = fftResult->dominantFrequency;
    vec->totalEnergy = fftResult->totalEnergy;
    vec->beeBandEnergy = fftResult->beeBandEnergy;
    vec->swarmBandRatio = fftResult->swarmBandRatio;
}

bool FeatureVector_IsValid(const FeatureVector_t* vec) {
    if (vec == NULL) return false;
    
    // 检查基本字段的合理性
    if (vec->avgTemperature < -40.0f || vec->avgTemperature > 80.0f) return false;
    if (vec->avgHumidity < 0.0f || vec->avgHumidity > 100.0f) return false;
    if (vec->weightTotal < -10.0f || vec->weightTotal > MAX_WEIGHT_KG) return false;
    
    return true;
}

// ==================== 调试功能 ====================

void Storage_DumpHeader(void) {
    DEBUG_PRINTLN("\n=== Storage Header ===");
    DEBUG_PRINTF("Magic: 0x%08lX\n", g_storageHeader.magic);
    DEBUG_PRINTF("Version: %d\n", g_storageHeader.version);
    DEBUG_PRINTF("Head Index: %d\n", g_storageHeader.headIndex);
    DEBUG_PRINTF("Tail Index: %d\n", g_storageHeader.tailIndex);
    DEBUG_PRINTF("Entry Count: %d\n", g_storageHeader.entryCount);
    DEBUG_PRINTF("Calibration Offset: %.2f\n", g_storageHeader.calibrationOffset);
    DEBUG_PRINTF("Calibration Scale: %.2f\n", g_storageHeader.calibrationScale);
    DEBUG_PRINTF("Last Update: %lu\n", g_storageHeader.lastUpdateTime);
    DEBUG_PRINTF("Boot Count: %lu\n", g_storageHeader.bootCount);
}

void Storage_DumpEntry(uint16_t index) {
    FeatureVector_t entry;
    if (!Storage_GetEntry(index, &entry)) {
        DEBUG_PRINTF("Failed to read entry %d\n", index);
        return;
    }
    
    DEBUG_PRINTF("\n=== Entry %d ===", index);
    DEBUG_PRINTF("Timestamp: %lu\n", entry.timestamp);
    DEBUG_PRINTF("Weight: rate=%.4f, total=%.3f kg\n", entry.weightChangeRate, entry.weightTotal);
    DEBUG_PRINTF("Vibration: freq=%.2f Hz, energy=%.4f\n", entry.vibrationFrequency, entry.vibrationEnergy);
    DEBUG_PRINTF("Spectral: centroid=%.2f, entropy=%.4f\n", entry.spectralCentroid, entry.spectralEntropy);
    DEBUG_PRINTF("Risk: swarm=%.1f, activity=%.1f\n", entry.swarmRiskScore, entry.activityScore);
    DEBUG_PRINTF("Environment: T=%.1fC, H=%.1f%%\n", entry.avgTemperature, entry.avgHumidity);
    DEBUG_PRINTF("Power: battery=%.2fV, solar=%.2fV\n", entry.batteryVoltage, entry.solarVoltage);
    DEBUG_PRINTF("FFT: dominant=%.2fHz, beeEnergy=%.4f, swarmRatio=%.4f\n",
                 entry.dominantFrequency, entry.beeBandEnergy, entry.swarmBandRatio);
}

void Storage_DumpAllEntries(void) {
    DEBUG_PRINTF("\n=== All Entries (%d total) ===\n", g_storageHeader.entryCount);
    
    for (uint16_t i = 0; i < g_storageHeader.entryCount; i++) {
        Storage_DumpEntry(i);
    }
}

void Storage_PrintStats(const StatisticsSummary_t* stats) {
    if (stats == NULL) return;
    
    DEBUG_PRINTLN("\n=== Statistics Summary ===");
    DEBUG_PRINTF("Entry Count: %lu\n", stats->entryCount);
    DEBUG_PRINTF("Time Span: %lu hours\n", stats->timeSpanHours);
    DEBUG_PRINTF("Avg Weight Change: %.4f\n", stats->avgWeightChange);
    DEBUG_PRINTF("Avg Vibration Freq: %.2f Hz\n", stats->avgVibrationFreq);
    DEBUG_PRINTF("Avg Temperature: %.1f C\n", stats->avgTemperature);
    DEBUG_PRINTF("Avg Humidity: %.1f %%\n", stats->avgHumidity);
    DEBUG_PRINTF("Max Swarm Risk: %.1f\n", stats->maxSwarmRisk);
    DEBUG_PRINTF("Avg Activity: %.1f\n", stats->avgActivity);
    DEBUG_PRINTF("Trends: weight=%.4f, vibration=%.2f, temp=%.2f\n",
                 stats->weightTrend, stats->vibrationTrend, stats->temperatureTrend);
}
