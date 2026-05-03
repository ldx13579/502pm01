#include "data_acquisition.h"
#include "sensor_hal.h"
#include "config.h"
#include <Arduino.h>
#include <math.h>
#include <string.h>

// ==================== 全局实例 ====================

DataFilter_t g_dataFilter;
DataHistory_t g_dataHistory;
RTCUserData_t g_rtcUserData;
RTC_Storage_t g_rtcStorage;

// ==================== 数据采集实现 ====================

bool DataAcquisition_Init(void) {
    DEBUG_PRINTLN("Initializing data acquisition...");
    
    // 初始化滤波器
    DataFilter_Init(&g_dataFilter);
    
    // 初始化历史数据
    DataHistory_Init(&g_dataHistory);
    
    // 初始化RTC数据
    RTCData_Init();
    
    DEBUG_PRINTLN("Data acquisition initialized");
    return true;
}

void DataAcquisition_Deinit(void) {
    DEBUG_PRINTLN("Data acquisition deinitialized");
}

bool DataAcquisition_CollectData(SensorData_t *rawData) {
    if (rawData == NULL) return false;
    
    DEBUG_PRINTLN("Collecting sensor data...");
    
    // 读取所有传感器数据
    return SensorManager_ReadAll(rawData);
}

bool DataAcquisition_FilterData(const SensorData_t *rawData, SensorData_t *filteredData) {
    if (rawData == NULL || filteredData == NULL) return false;
    
    // 复制原始数据结构
    memcpy(filteredData, rawData, sizeof(SensorData_t));
    
    // 应用滤波
    filteredData->temperature = DataFilter_ApplyTemperature(rawData->temperature);
    filteredData->humidity = DataFilter_ApplyHumidity(rawData->humidity);
    filteredData->weight = DataFilter_ApplyWeight(rawData->weight);
    filteredData->vibrationFrequency = DataFilter_ApplyVibration(rawData->vibrationFrequency);
    
    DEBUG_PRINTLN("Data filtering complete");
    return true;
}

bool DataAcquisition_ProcessData(SensorData_t *processedData) {
    SensorData_t rawData;
    
    // 采集原始数据
    if (!DataAcquisition_CollectData(&rawData)) {
        DEBUG_PRINTLN("Failed to collect raw data");
        return false;
    }
    
    // 滤波处理
    if (!DataAcquisition_FilterData(&rawData, processedData)) {
        DEBUG_PRINTLN("Failed to filter data");
        return false;
    }
    
    // 添加到历史数据
    DataHistory_AddEntry(processedData);
    
    // 更新RTC数据
    g_rtcUserData.lastWeight = processedData->weight;
    g_rtcUserData.lastVibrationFreq = processedData->vibrationFrequency;
    g_rtcUserData.lastVibrationCount = processedData->vibrationCount;
    g_rtcUserData.lastUpdateTime = millis();
    RTCData_Save();
    
    DEBUG_PRINTLN("Data processing complete");
    return true;
}

// ==================== 数据滤波实现 ====================

void DataFilter_Init(DataFilter_t *filter) {
    if (filter == NULL) return;
    
    memset(filter->tempBuffer, 0, sizeof(filter->tempBuffer));
    memset(filter->humBuffer, 0, sizeof(filter->humBuffer));
    memset(filter->weightBuffer, 0, sizeof(filter->weightBuffer));
    memset(filter->vibFreqBuffer, 0, sizeof(filter->vibFreqBuffer));
    filter->bufferIndex = 0;
    
    DEBUG_PRINTLN("Data filter initialized");
}

float DataFilter_ApplyTemperature(float value) {
    return CalculateMovingAverage(g_dataFilter.tempBuffer, FILTER_WINDOW_SIZE, value);
}

float DataFilter_ApplyHumidity(float value) {
    return CalculateMovingAverage(g_dataFilter.humBuffer, FILTER_WINDOW_SIZE, value);
}

float DataFilter_ApplyWeight(float value) {
    return CalculateMovingAverage(g_dataFilter.weightBuffer, FILTER_WINDOW_SIZE, value);
}

float DataFilter_ApplyVibration(float value) {
    return CalculateMovingAverage(g_dataFilter.vibFreqBuffer, FILTER_WINDOW_SIZE, value);
}

// ==================== 历史数据管理实现 ====================

void DataHistory_Init(DataHistory_t *history) {
    if (history == NULL) return;
    
    memset(history->data, 0, sizeof(history->data));
    history->head = 0;
    history->count = 0;
    
    DEBUG_PRINTLN("Data history initialized");
}

bool DataHistory_AddEntry(const SensorData_t *data) {
    if (data == NULL) return false;
    
    memcpy(&g_dataHistory.data[g_dataHistory.head], data, sizeof(SensorData_t));
    
    g_dataHistory.head = (g_dataHistory.head + 1) % MAX_HISTORY_ENTRIES;
    if (g_dataHistory.count < MAX_HISTORY_ENTRIES) {
        g_dataHistory.count++;
    }
    
    DEBUG_PRINTF("Added entry to history (total: %d)\n", g_dataHistory.count);
    return true;
}

bool DataHistory_GetLatest(SensorData_t *data) {
    if (data == NULL || g_dataHistory.count == 0) return false;
    
    uint8_t latestIndex = (g_dataHistory.head - 1 + MAX_HISTORY_ENTRIES) % MAX_HISTORY_ENTRIES;
    memcpy(data, &g_dataHistory.data[latestIndex], sizeof(SensorData_t));
    
    return true;
}

bool DataHistory_GetEntry(uint8_t index, SensorData_t *data) {
    if (data == NULL || index >= g_dataHistory.count) return false;
    
    // 从最新到最旧访问
    uint8_t actualIndex = (g_dataHistory.head - 1 - index + MAX_HISTORY_ENTRIES) % MAX_HISTORY_ENTRIES;
    memcpy(data, &g_dataHistory.data[actualIndex], sizeof(SensorData_t));
    
    return true;
}

uint8_t DataHistory_GetCount(void) {
    return g_dataHistory.count;
}

void DataHistory_Clear(void) {
    memset(g_dataHistory.data, 0, sizeof(g_dataHistory.data));
    g_dataHistory.head = 0;
    g_dataHistory.count = 0;
    DEBUG_PRINTLN("Data history cleared");
}

// ==================== 统计分析实现 ====================

static bool CalculateStatsFromHistory(float (*getter)(const SensorData_t*), DataStats_t *stats) {
    if (stats == NULL || g_dataHistory.count < 2) return false;
    
    float sum = 0.0f;
    float sumSq = 0.0f;
    float minVal = 1e20f;
    float maxVal = -1e20f;
    
    for (uint8_t i = 0; i < g_dataHistory.count; i++) {
        SensorData_t entry;
        DataHistory_GetEntry(i, &entry);
        float value = getter(&entry);
        
        sum += value;
        sumSq += value * value;
        
        if (value < minVal) minVal = value;
        if (value > maxVal) maxVal = value;
    }
    
    stats->avgValue = sum / g_dataHistory.count;
    stats->minValue = minVal;
    stats->maxValue = maxVal;
    
    // 标准差
    float variance = (sumSq / g_dataHistory.count) - (stats->avgValue * stats->avgValue);
    stats->stdDev = sqrt(fabs(variance));
    
    // 趋势 (最新值 - 最早值)
    if (g_dataHistory.count >= 2) {
        SensorData_t first, last;
        DataHistory_GetEntry(0, &last);                    // 最新
        DataHistory_GetEntry(g_dataHistory.count - 1, &first);  // 最早
        stats->trend = getter(&last) - getter(&first);
    } else {
        stats->trend = 0.0f;
    }
    
    return true;
}

static float GetTemperature(const SensorData_t *data) { return data->temperature; }
static float GetHumidity(const SensorData_t *data) { return data->humidity; }
static float GetWeight(const SensorData_t *data) { return data->weight; }
static float GetVibration(const SensorData_t *data) { return data->vibrationFrequency; }

bool DataStats_CalculateTemperature(DataStats_t *stats) {
    return CalculateStatsFromHistory(GetTemperature, stats);
}

bool DataStats_CalculateHumidity(DataStats_t *stats) {
    return CalculateStatsFromHistory(GetHumidity, stats);
}

bool DataStats_CalculateWeight(DataStats_t *stats) {
    return CalculateStatsFromHistory(GetWeight, stats);
}

bool DataStats_CalculateVibration(DataStats_t *stats) {
    return CalculateStatsFromHistory(GetVibration, stats);
}

float DataStats_CalculateWeightChangeRate(void) {
    if (g_dataHistory.count < 2) return 0.0f;
    
    SensorData_t first, last;
    DataHistory_GetEntry(0, &last);
    DataHistory_GetEntry(g_dataHistory.count - 1, &first);
    
    float weightChange = last.weight - first.weight;
    float timeDiffHours = (float)(last.timestamp - first.timestamp) / (1000.0f * 3600.0f);
    
    if (timeDiffHours <= 0.0f) return 0.0f;
    
    return weightChange / timeDiffHours;  // kg/hour
}

float DataStats_CalculateVibrationTrend(void) {
    if (g_dataHistory.count < 2) return 0.0f;
    
    DataStats_t stats;
    if (DataStats_CalculateVibration(&stats)) {
        return stats.trend;
    }
    return 0.0f;
}

// ==================== JSON格式转换 ====================

bool DataFormat_ToJSON(const SensorData_t *data, char *jsonBuffer, uint16_t bufferSize) {
    if (data == NULL || jsonBuffer == NULL || bufferSize == 0) return false;
    
    int written = snprintf(jsonBuffer, bufferSize,
        "{\"device_id\":\"%s\","
        "\"timestamp\":%lu,"
        "\"temperature\":%.2f,"
        "\"humidity\":%.2f,"
        "\"weight\":%.3f,"
        "\"vibration_freq\":%.2f,"
        "\"vibration_count\":%u,"
        "\"battery_voltage\":%.2f,"
        "\"solar_voltage\":%.2f,"
        "\"wakeup_reason\":%d,"
        "\"version\":\"%s\"}",
        DEVICE_ID,
        data->timestamp,
        data->temperature,
        data->humidity,
        data->weight,
        data->vibrationFrequency,
        data->vibrationCount,
        data->batteryVoltage,
        data->solarVoltage,
        data->wakeupReason,
        FIRMWARE_VERSION
    );
    
    return (written > 0 && written < bufferSize);
}

bool DataFormat_StatsToJSON(const HourlyStats_t *stats, char *jsonBuffer, uint16_t bufferSize) {
    if (stats == NULL || jsonBuffer == NULL || bufferSize == 0) return false;
    
    int written = snprintf(jsonBuffer, bufferSize,
        "{\"device_id\":\"%s\","
        "\"avg_temperature\":%.2f,"
        "\"avg_humidity\":%.2f,"
        "\"weight_change\":%.3f,"
        "\"vibration_trend\":%.2f,"
        "\"sample_count\":%lu}",
        DEVICE_ID,
        stats->avgTemperature,
        stats->avgHumidity,
        stats->weightChange,
        stats->vibrationTrend,
        stats->sampleCount
    );
    
    return (written > 0 && written < bufferSize);
}

bool DataFormat_PredictionToJSON(const PredictionResult_t *pred, char *jsonBuffer, uint16_t bufferSize) {
    if (pred == NULL || jsonBuffer == NULL || bufferSize == 0) return false;
    
    int written = snprintf(jsonBuffer, bufferSize,
        "{\"device_id\":\"%s\","
        "\"escape_risk\":%s,"
        "\"escape_probability\":%.2f,"
        "\"hours_to_escape\":%d,"
        "\"honey_production\":%s,"
        "\"honey_production_rate\":%.3f}",
        DEVICE_ID,
        pred->escapeRisk ? "true" : "false",
        pred->escapeProbability,
        pred->hoursToEscape,
        pred->honeyProduction ? "true" : "false",
        pred->honeyProductionRate
    );
    
    return (written > 0 && written < bufferSize);
}

// ==================== RTC数据存储 (环形缓冲区实现) ====================

void RTCData_Init(void) {
    DEBUG_PRINTLN("Initializing RTC storage...");
    
    // 初始化RTC存储结构
    memset(&g_rtcStorage, 0, sizeof(RTC_Storage_t));
    
    // 设置魔数
    g_rtcStorage.control.magic = RTC_MAGIC_NUMBER;
    
    // 初始化环形缓冲区指针
    g_rtcStorage.control.headIndex = 0;
    g_rtcStorage.control.tailIndex = 0;
    g_rtcStorage.control.entryCount = 0;
    
    // 初始化其他字段
    g_rtcStorage.control.lastWeight = 0;
    g_rtcStorage.control.bootCount = 0;
    g_rtcStorage.control.lastUpdateTime = 0;
    g_rtcStorage.control.wakeupReason = WAKEUP_REASON_FIRST_BOOT;
    
    // 兼容旧的g_rtcUserData结构
    memset(&g_rtcUserData, 0, sizeof(RTCUserData_t));
    g_rtcUserData.magic = RTC_DATA_MAGIC;
    g_rtcUserData.bootCount = 0;
    g_rtcUserData.wakeupReason = WAKEUP_REASON_FIRST_BOOT;
    
    DEBUG_PRINTF("RTC storage initialized: %d entry capacity\n", RTC_BUFFER_ENTRIES);
}

// ==================== RTC环形缓冲区实现 ====================

bool RTCBuffer_AddEntry(const RTC_FeatureEntry_t* entry) {
    if (entry == NULL) {
        return false;
    }
    
    // 检查魔数是否有效
    if (g_rtcStorage.control.magic != RTC_MAGIC_NUMBER) {
        DEBUG_PRINTLN("RTC buffer magic invalid, reinitializing...");
        RTCData_Init();
    }
    
    uint8_t head = g_rtcStorage.control.headIndex;
    
    // 复制数据到缓冲区
    memcpy(&g_rtcStorage.entries[head], entry, sizeof(RTC_FeatureEntry_t));
    
    // 更新时间戳
    g_rtcStorage.entries[head].timestamp = millis();
    
    // 更新头指针 (环形)
    head = (head + 1) % RTC_BUFFER_ENTRIES;
    
    // 检查是否需要覆盖最旧数据
    if (g_rtcStorage.control.entryCount >= RTC_BUFFER_ENTRIES) {
        // 缓冲区已满，覆盖最旧数据
        g_rtcStorage.control.tailIndex = (g_rtcStorage.control.tailIndex + 1) % RTC_BUFFER_ENTRIES;
        DEBUG_PRINTLN("RTC buffer full, overwriting oldest entry");
    } else {
        // 增加计数
        g_rtcStorage.control.entryCount++;
    }
    
    g_rtcStorage.control.headIndex = head;
    g_rtcStorage.control.lastUpdateTime = millis();
    
    DEBUG_PRINTF("RTC entry added at index %d, count: %d\n",
                 (head - 1 + RTC_BUFFER_ENTRIES) % RTC_BUFFER_ENTRIES,
                 g_rtcStorage.control.entryCount);
    
    return true;
}

bool RTCBuffer_GetLatest(RTC_FeatureEntry_t* entry) {
    if (entry == NULL) {
        return false;
    }
    
    if (g_rtcStorage.control.entryCount == 0) {
        return false;
    }
    
    // 最新条目在headIndex - 1位置
    uint8_t latestIndex = (g_rtcStorage.control.headIndex - 1 + RTC_BUFFER_ENTRIES) % RTC_BUFFER_ENTRIES;
    memcpy(entry, &g_rtcStorage.entries[latestIndex], sizeof(RTC_FeatureEntry_t));
    
    return true;
}

bool RTCBuffer_GetEntry(uint8_t index, RTC_FeatureEntry_t* entry) {
    if (entry == NULL) {
        return false;
    }
    
    if (index >= g_rtcStorage.control.entryCount) {
        return false;
    }
    
    // 计算实际索引 (从最新到最旧)
    // index 0 = 最新, index 1 = 次新, ...
    uint8_t actualIndex = (g_rtcStorage.control.headIndex - 1 - index + RTC_BUFFER_ENTRIES) % RTC_BUFFER_ENTRIES;
    
    // 确保在有效范围内
    if (g_rtcStorage.control.entryCount < RTC_BUFFER_ENTRIES) {
        // 缓冲区未满时，从tailIndex开始
        if (actualIndex >= g_rtcStorage.control.entryCount) {
            return false;
        }
    }
    
    memcpy(entry, &g_rtcStorage.entries[actualIndex], sizeof(RTC_FeatureEntry_t));
    
    return true;
}

uint8_t RTCBuffer_GetCount(void) {
    return g_rtcStorage.control.entryCount;
}

void RTCBuffer_Clear(void) {
    g_rtcStorage.control.headIndex = 0;
    g_rtcStorage.control.tailIndex = 0;
    g_rtcStorage.control.entryCount = 0;
    
    memset(g_rtcStorage.entries, 0, sizeof(g_rtcStorage.entries));
    
    DEBUG_PRINTLN("RTC buffer cleared");
}

void RTCBuffer_Dump(void) {
    DEBUG_PRINTLN("\n========== RTC Buffer Dump ==========");
    DEBUG_PRINTF("Magic: 0x%08lX\n", g_rtcStorage.control.magic);
    DEBUG_PRINTF("Head: %d, Tail: %d, Count: %d\n",
                 g_rtcStorage.control.headIndex,
                 g_rtcStorage.control.tailIndex,
                 g_rtcStorage.control.entryCount);
    DEBUG_PRINTF("Boot count: %lu\n", g_rtcStorage.control.bootCount);
    DEBUG_PRINTF("Last update: %lu ms\n", g_rtcStorage.control.lastUpdateTime);
    DEBUG_PRINTF("Last weight: %lu (0.1g)\n", g_rtcStorage.control.lastWeight);
    
    if (g_rtcStorage.control.entryCount > 0) {
        DEBUG_PRINTLN("\n--- Entries ---");
        for (uint8_t i = 0; i < g_rtcStorage.control.entryCount; i++) {
            RTC_FeatureEntry_t entry;
            if (RTCBuffer_GetEntry(i, &entry)) {
                DEBUG_PRINTF("[%d] TS:%lu, W:%.4f, V:%.1fHz, T:%.1fC, B:%.2fV, Risk:%.1f\n",
                             i,
                             entry.timestamp,
                             entry.weightChangeRate,
                             entry.vibrationFrequency,
                             entry.avgTemperature,
                             entry.batteryVoltage,
                             entry.swarmRiskScore);
            }
        }
    }
    DEBUG_PRINTLN("=======================================\n");
}

// ==================== 旧版RTC数据函数 (向后兼容) ====================

bool RTCData_Save(void) {
    // 更新旧版g_rtcUserData (用于向后兼容)
    g_rtcUserData.magic = RTC_DATA_MAGIC;
    g_rtcUserData.bootCount = g_rtcStorage.control.bootCount;
    g_rtcUserData.wakeupReason = g_rtcStorage.control.wakeupReason;
    g_rtcUserData.lastWeight = (float)g_rtcStorage.control.lastWeight * 0.1f;
    g_rtcUserData.lastUpdateTime = g_rtcStorage.control.lastUpdateTime;
    
    DEBUG_PRINTF("RTC data saved: bootCount=%lu, entries=%d\n",
                 g_rtcStorage.control.bootCount,
                 g_rtcStorage.control.entryCount);
    
    return true;
}

bool RTCData_Load(void) {
    // 检查魔数
    if (g_rtcStorage.control.magic != RTC_MAGIC_NUMBER) {
        DEBUG_PRINTLN("RTC magic not found, starting fresh");
        return false;
    }
    
    // 同步旧版g_rtcUserData
    g_rtcUserData.magic = RTC_DATA_MAGIC;
    g_rtcUserData.bootCount = g_rtcStorage.control.bootCount;
    g_rtcUserData.wakeupReason = g_rtcStorage.control.wakeupReason;
    g_rtcUserData.lastWeight = (float)g_rtcStorage.control.lastWeight * 0.1f;
    g_rtcUserData.lastUpdateTime = g_rtcStorage.control.lastUpdateTime;
    
    DEBUG_PRINTF("RTC data loaded: bootCount=%lu, entries=%d\n",
                 g_rtcStorage.control.bootCount,
                 g_rtcStorage.control.entryCount);
    
    return true;
}
