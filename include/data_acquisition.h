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

#define RTC_MAGIC_NUMBER      0x5EEC0BEE
#define RTC_BUFFER_ENTRIES    8        // RTC缓冲区条目数 (约128字节/条目，共1KB)
#define RTC_ENTRY_SIZE        128      // 每个条目的大小

// RTC压缩特征向量 (用于RTC环形缓冲区)
typedef struct {
    float weightChangeRate;      // 重量变化率
    float vibrationFrequency;    // 振动频率
    float spectralCentroid;      // 频谱质心
    float swarmRiskScore;        // 分蜂风险分数
    float avgTemperature;        // 平均温度
    float batteryVoltage;        // 电池电压
    
    uint32_t timestamp;          // 时间戳
    uint16_t vibrationCount;     // 振动计数
    uint8_t wakeupReason;        // 唤醒原因
    uint8_t reserved[5];         // 保留字节，对齐到32字节
} RTC_FeatureEntry_t;

// RTC环形缓冲区控制结构
typedef struct {
    uint32_t magic;              // 魔数 0x5EEC0BEE
    uint8_t headIndex;           // 头索引 (下一个写入位置)
    uint8_t tailIndex;           // 尾索引 (最旧数据位置)
    uint8_t entryCount;          // 有效条目数
    uint8_t reserved1;           // 保留
    
    uint32_t lastWeight;         // 上次重量 (整数表示，单位0.1g)
    uint32_t bootCount;          // 启动计数
    uint32_t lastUpdateTime;     // 最后更新时间
    
    uint8_t wakeupReason;        // 唤醒原因
    uint8_t reserved2[3];        // 保留，对齐到32字节
} RTC_BufferControl_t;

// RTC完整数据结构 (控制结构 + 环形缓冲区)
typedef struct {
    RTC_BufferControl_t control;
    RTC_FeatureEntry_t entries[RTC_BUFFER_ENTRIES];
} RTC_Storage_t;

extern RTC_Storage_t g_rtcStorage;
extern RTCUserData_t g_rtcUserData;

bool RTCData_Save(void);
bool RTCData_Load(void);
void RTCData_Init(void);

// RTC环形缓冲区函数
bool RTCBuffer_AddEntry(const RTC_FeatureEntry_t* entry);
bool RTCBuffer_GetLatest(RTC_FeatureEntry_t* entry);
bool RTCBuffer_GetEntry(uint8_t index, RTC_FeatureEntry_t* entry);
uint8_t RTCBuffer_GetCount(void);
void RTCBuffer_Clear(void);
void RTCBuffer_Dump(void);

#endif // DATA_ACQUISITION_H
