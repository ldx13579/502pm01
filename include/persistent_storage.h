#ifndef PERSISTENT_STORAGE_H
#define PERSISTENT_STORAGE_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"
#include "fft_analyzer.h"

// ==================== 存储配置 ====================

// ESP8266 EEPROM仿真使用Flash的一个扇区 (通常4096字节)
// 我们使用EEPROM库访问

#define STORAGE_MAGIC           0x48495645  // "HIVE"
#define STORAGE_VERSION         2
#define MAX_HISTORY_HOURS       (7 * 24)     // 7天 = 168小时

// 每个特征向量的大小
#define FEATURE_VECTOR_SIZE     64

// EEPROM地址映射
#define EEPROM_SIZE             4096
#define ADDR_MAGIC              0
#define ADDR_VERSION            4
#define ADDR_HEAD_INDEX         8
#define ADDR_TAIL_INDEX         10
#define ADDR_ENTRY_COUNT        12
#define ADDR_CALIBRATION_OFFSET 16
#define ADDR_CALIBRATION_SCALE  24
#define ADDR_RESERVED           32
#define ADDR_DATA_START         64

// 每个数据条目占用的字节数
#define ENTRY_SIZE              128

// 最多存储的条目数
#define MAX_STORAGE_ENTRIES     ((EEPROM_SIZE - ADDR_DATA_START) / ENTRY_SIZE)

// ==================== 数据结构定义 ====================

// 增强版特征向量 (包含FFT频谱特征)
typedef struct {
    float weightChangeRate;
    float weightTotal;
    float vibrationFrequency;
    float vibrationEnergy;
    float spectralCentroid;
    float spectralEntropy;
    float swarmRiskScore;
    float activityScore;
    float avgTemperature;
    float avgHumidity;
    float batteryVoltage;
    float solarVoltage;
    
    float dominantFrequency;
    float totalEnergy;
    float beeBandEnergy;
    float swarmBandRatio;
    
    uint32_t timestamp;
    uint32_t sampleCount;
    uint8_t wakeupReason;
    uint8_t reserved[3];
} FeatureVector_t;

// 存储头信息
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t headIndex;
    uint16_t tailIndex;
    uint16_t entryCount;
    float calibrationOffset;
    float calibrationScale;
    uint32_t lastUpdateTime;
    uint32_t bootCount;
} StorageHeader_t;

// 统计摘要
typedef struct {
    float avgWeightChange;
    float avgVibrationFreq;
    float avgTemperature;
    float avgHumidity;
    float maxSwarmRisk;
    float avgActivity;
    
    float weightTrend;
    float vibrationTrend;
    float temperatureTrend;
    
    uint32_t entryCount;
    uint32_t timeSpanHours;
} StatisticsSummary_t;

// 回归模型参数 (用于在线学习)
typedef struct {
    float weightSlope;
    float weightIntercept;
    float vibrationSlope;
    float vibrationIntercept;
    
    float escapeThreshold;
    float honeyThreshold;
    
    uint32_t trainingSamples;
    uint32_t lastTrainingTime;
    float learningRate;
} RegressionModel_t;

// ==================== 全局实例 ====================

extern StorageHeader_t g_storageHeader;
extern FeatureVector_t g_currentFeature;
extern RegressionModel_t g_regressionModel;

// ==================== 存储初始化 ====================

bool Storage_Init(void);
void Storage_Deinit(void);
bool Storage_Format(void);
bool Storage_CheckIntegrity(void);
void Storage_ResetCounters(void);

// ==================== 数据读写 ====================

bool Storage_AddEntry(const FeatureVector_t* entry);
bool Storage_GetLatest(FeatureVector_t* entry);
bool Storage_GetEntry(uint16_t index, FeatureVector_t* entry);
bool Storage_GetEntryByAge(uint16_t hoursAgo, FeatureVector_t* entry);

uint16_t Storage_GetEntryCount(void);
uint16_t Storage_GetHeadIndex(void);
uint16_t Storage_GetTailIndex(void);
bool Storage_IsFull(void);
bool Storage_IsEmpty(void);

// ==================== 数据迭代 ====================

typedef bool (*StorageIterator_t)(const FeatureVector_t* entry, void* context);
bool Storage_Iterate(StorageIterator_t iterator, void* context);
bool Storage_IterateLastN(uint16_t count, StorageIterator_t iterator, void* context);

// ==================== 统计计算 ====================

bool Storage_CalculateStats(uint16_t lastNHours, StatisticsSummary_t* stats);
bool Storage_CalculateTrend(uint16_t lastNHours, 
                              float* weightTrend, 
                              float* vibrationTrend,
                              float* tempTrend);
float Storage_CalculateWeightChangeRate(uint16_t hours);
float Storage_CalculateVibrationChangeRate(uint16_t hours);

// ==================== 校准参数存储 ====================

bool Storage_SaveCalibration(float offset, float scale);
bool Storage_LoadCalibration(float* offset, float* scale);

// ==================== 回归模型存储 ====================

bool Storage_SaveRegressionModel(const RegressionModel_t* model);
bool Storage_LoadRegressionModel(RegressionModel_t* model);
bool Storage_ResetRegressionModel(void);

// ==================== 特征向量辅助函数 ====================

void FeatureVector_Init(FeatureVector_t* vec);
void FeatureVector_FromSensorData(FeatureVector_t* vec, const SensorData_t* sensor);
void FeatureVector_AddFFTData(FeatureVector_t* vec, const FFT_Result_t* fftResult);
bool FeatureVector_IsValid(const FeatureVector_t* vec);

// ==================== 调试功能 ====================

void Storage_DumpHeader(void);
void Storage_DumpEntry(uint16_t index);
void Storage_DumpAllEntries(void);
void Storage_PrintStats(const StatisticsSummary_t* stats);

#endif // PERSISTENT_STORAGE_H
