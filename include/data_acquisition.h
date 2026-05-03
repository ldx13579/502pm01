#ifndef DATA_ACQUISITION_H
#define DATA_ACQUISITION_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// ==================== 数据采集配置 ====================

#define FILTER_WINDOW_SIZE        5
#define MAX_HISTORY_ENTRIES       HISTORY_MAX_ENTRIES

// ==================== 数据结构定义 ====================

typedef struct {
    float tempBuffer[FILTER_WINDOW_SIZE];
    float humBuffer[FILTER_WINDOW_SIZE];
    float weightBuffer[FILTER_WINDOW_SIZE];
    float vibFreqBuffer[FILTER_WINDOW_SIZE];
    uint8_t bufferIndex;
} DataFilter_t;

typedef struct {
    SensorData_t data[MAX_HISTORY_ENTRIES];
    uint8_t head;
    uint8_t count;
} DataHistory_t;

typedef struct {
    float minValue;
    float maxValue;
    float avgValue;
    float stdDev;
    float trend;
} DataStats_t;

// ==================== 全局实例 ====================

extern DataFilter_t g_dataFilter;
extern DataHistory_t g_dataHistory;

// ==================== 数据采集函数 ====================

bool DataAcquisition_Init(void);
void DataAcquisition_Deinit(void);

bool DataAcquisition_CollectData(SensorData_t *rawData);
bool DataAcquisition_FilterData(const SensorData_t *rawData, SensorData_t *filteredData);
bool DataAcquisition_ProcessData(SensorData_t *processedData);

// ==================== 数据滤波函数 ====================

void DataFilter_Init(DataFilter_t *filter);
float DataFilter_ApplyTemperature(float value);
float DataFilter_ApplyHumidity(float value);
float DataFilter_ApplyWeight(float value);
float DataFilter_ApplyVibration(float value);

// ==================== 历史数据管理 ====================

void DataHistory_Init(DataHistory_t *history);
bool DataHistory_AddEntry(const SensorData_t *data);
bool DataHistory_GetLatest(SensorData_t *data);
bool DataHistory_GetEntry(uint8_t index, SensorData_t *data);
uint8_t DataHistory_GetCount(void);
void DataHistory_Clear(void);

// ==================== 统计分析函数 ====================

bool DataStats_CalculateTemperature(DataStats_t *stats);
bool DataStats_CalculateHumidity(DataStats_t *stats);
bool DataStats_CalculateWeight(DataStats_t *stats);
bool DataStats_CalculateVibration(DataStats_t *stats);

float DataStats_CalculateWeightChangeRate(void);
float DataStats_CalculateVibrationTrend(void);

// ==================== 数据格式转换 ====================

bool DataFormat_ToJSON(const SensorData_t *data, char *jsonBuffer, uint16_t bufferSize);
bool DataFormat_StatsToJSON(const HourlyStats_t *stats, char *jsonBuffer, uint16_t bufferSize);
bool DataFormat_PredictionToJSON(const PredictionResult_t *pred, char *jsonBuffer, uint16_t bufferSize);

// ==================== RTC数据存储 ====================

typedef struct {
    uint32_t magic;
    float lastWeight;
    float lastVibrationFreq;
    uint32_t lastVibrationCount;
    uint32_t bootCount;
    uint8_t wakeupReason;
    uint32_t lastUpdateTime;
} RTCUserData_t;

extern RTCUserData_t g_rtcUserData;

bool RTCData_Save(void);
bool RTCData_Load(void);
void RTCData_Init(void);

#endif // DATA_ACQUISITION_H
