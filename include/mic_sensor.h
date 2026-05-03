#ifndef MIC_SENSOR_H
#define MIC_SENSOR_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// ==================== 麦克风FFT配置 ====================

#define MIC_FFT_SAMPLE_COUNT      MIC_FFT_SIZE
#define MIC_FFT_BIN_COUNT         (MIC_FFT_SAMPLE_COUNT / 2)
#define MIC_FFT_SAMPLE_RATE       MIC_SAMPLE_RATE_HZ
#define MIC_FFT_FREQ_RESOLUTION   ((float)MIC_FFT_SAMPLE_RATE / (float)MIC_FFT_SAMPLE_COUNT)

// ==================== 数据结构定义 ====================

typedef struct {
    float real;
    float imag;
} MIC_Complex_t;

typedef struct {
    float frequency;
    float magnitude;
    float phase;
    uint8_t binIndex;
} MIC_FFT_Bin_t;

typedef struct {
    MIC_FFT_Bin_t bins[MIC_FFT_BIN_COUNT];
    float totalEnergy;
    float dominantFrequency;
    float dominantMagnitude;
    float averageMagnitude;
    float spectralCentroid;
    float spectralVariance;
    float spectralEntropy;
    uint8_t peakCount;
    
    float swarmBandEnergy;
    float swarmBandRatio;
    float swarmBandEnergyNormalized;
} MIC_FFT_Result_t;

typedef struct {
    int16_t raw[MIC_FFT_SAMPLE_COUNT];
    float windowed[MIC_FFT_SAMPLE_COUNT];
    MIC_Complex_t complex[MIC_FFT_SAMPLE_COUNT];
    uint16_t sampleIndex;
    bool isReady;
    uint32_t sampleStartTime;
} MIC_FFT_Buffer_t;

// ==================== 能量历史记录 ====================

typedef struct {
    float energy;
    uint32_t timestamp;
    uint8_t segmentIndex;
    bool isProcessed;
} AudioEnergySegment_t;

#define AUDIO_ENERGY_HISTORY_SIZE   AUDIO_HISTORY_SEGMENTS

// ==================== 扩展音频能量历史记录 (用于连续下降检测) ====================

#define EXTENDED_AUDIO_HISTORY_SIZE  128  // 扩展历史，足够10分钟检测

typedef struct {
    float energy;
    uint32_t timestamp;
    bool isDrop;
} ExtendedAudioHistory_t;

// ==================== 分蜂热检测状态 ====================

typedef enum {
    SWARM_STATE_NORMAL = 0,
    SWARM_STATE_ENERGY_DROPPING = 1,
    SWARM_STATE_PRE_SWARM = 2,
    SWARM_STATE_SWARM_IMMINENT = 3
} SwarmDetectState_t;

typedef struct {
    SwarmDetectState_t state;
    float baselineEnergy;
    float currentEnergy;
    float energyDropPercent;
    
    uint32_t dropStartTime;
    uint32_t dropDuration;
    
    bool vibrationAbnormal;
    uint8_t alertLevel;
    
    uint32_t lastUpdateTime;
} SwarmDetection_t;

// ==================== 全局实例 ====================

extern MIC_FFT_Buffer_t g_micFFTBuffer;
extern MIC_FFT_Result_t g_micFFTResult;
extern SwarmDetection_t g_swarmDetection;
extern AudioEnergySegment_t g_audioEnergyHistory[AUDIO_ENERGY_HISTORY_SIZE];
extern uint8_t g_audioEnergyHistoryIndex;
extern uint8_t g_audioEnergyHistoryCount;

extern ExtendedAudioHistory_t g_extendedAudioHistory[EXTENDED_AUDIO_HISTORY_SIZE];
extern uint8_t g_extendedAudioIndex;
extern uint8_t g_extendedAudioCount;

// ==================== 麦克风初始化 ====================

bool MicSensor_Init(void);
void MicSensor_Deinit(void);
void MicSensor_Reset(void);

// ==================== 采样控制 ====================

bool MicSensor_StartSampling(void);
bool MicSensor_StopSampling(void);
bool MicSensor_IsSampling(void);
bool MicSensor_AddSample(int16_t sample);
bool MicSensor_IsBufferFull(void);

// ==================== FFT核心算法 ====================

void MicFFT_Init(void);
void MicFFT_ApplyHannWindow(void);
void MicFFT_ApplyHammingWindow(void);
void MicFFT_NormalizeSamples(void);
void MicFFT_Compute(MIC_Complex_t* data, uint16_t n);
void MicFFT_ComputeFFT(void);
void MicFFT_CalculateMagnitude(void);
void MicFFT_AnalyzeSpectrum(void);

// ==================== 蜂群音频分析 ====================

float MicFFT_CalculateSpectralCentroid(void);
float MicFFT_CalculateSpectralVariance(float centroid);
float MicFFT_CalculateSpectralEntropy(void);
float MicFFT_CalculateBandEnergy(float minFreq, float maxFreq);
float MicFFT_GetSwarmBandEnergy(void);
float MicFFT_GetSwarmBandRatio(void);

// ==================== 分蜂热检测 ====================

void SwarmDetection_Init(void);
void SwarmDetection_Reset(void);
bool SwarmDetection_Update(float currentEnergy, bool vibrationAbnormal);
float SwarmDetection_GetEnergyDropPercent(void);
uint32_t SwarmDetection_GetDropDuration(void);
SwarmDetectState_t SwarmDetection_GetState(void);
bool SwarmDetection_IsSwarmImminent(void);
const char* SwarmDetection_GetStateString(void);

uint16_t SwarmDetection_CalculateMinutesToSwarm(float energyDropPercent, 
                                                  float dropDurationMinutes,
                                                  bool vibrationAbnormal);
uint16_t SwarmDetection_GetMinutesToSwarm(void);

// ==================== 能量历史管理 ====================

void AudioEnergyHistory_Init(void);
void AudioEnergyHistory_Add(float energy);
float AudioEnergyHistory_GetAverage(uint8_t windowSize);
float AudioEnergyHistory_GetBaseline(void);
bool AudioEnergyHistory_GetSegment(uint8_t index, AudioEnergySegment_t* segment);
uint8_t AudioEnergyHistory_GetCount(void);

// ==================== 扩展音频历史与连续下降检测 ====================

void ExtendedAudioHistory_Init(void);
void ExtendedAudioHistory_Add(float energy);
bool ExtendedAudioHistory_CheckContinuousDrop(uint16_t minConsecutive, float dropThreshold);
uint16_t ExtendedAudioHistory_GetMaxConsecutiveDrop(float dropThreshold);
uint32_t ExtendedAudioHistory_GetTotalDropDuration(void);
float ExtendedAudioHistory_GetDropPercent(void);

// ==================== 结果获取 ====================

const MIC_FFT_Result_t* MicFFT_GetResult(void);
float MicFFT_GetDominantFrequency(void);
float MicFFT_GetTotalEnergy(void);
float MicFFT_GetSwarmRiskScore(void);
void MicFFT_DebugPrintResult(void);

// ==================== 定时器中断 ====================

void IRAM_ATTR MicSensor_TimerISR(void);
void MicSensor_EnableTimerInterrupt(void);
void MicSensor_DisableTimerInterrupt(void);

#endif
