#ifndef FFT_ANALYZER_H
#define FFT_ANALYZER_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// ==================== FFT配置 ====================

#define FFT_SAMPLE_COUNT        128     // FFT采样点数 (必须是2的幂)
#define FFT_BIN_COUNT           (FFT_SAMPLE_COUNT / 2)
#define FFT_SAMPLE_RATE         200     // 采样频率 Hz
#define FFT_FREQ_RESOLUTION     ((float)FFT_SAMPLE_RATE / (float)FFT_SAMPLE_COUNT)

// 蜂群振动频率范围 (根据生物学研究)
#define BEE_MIN_FREQ            50.0f   // 最小蜂群振动频率
#define BEE_MAX_FREQ            400.0f  // 最大蜂群振动频率
#define BEE_SWARM_FREQ_MIN      200.0f  // 分蜂/逃逸时的低频范围
#define BEE_SWARM_FREQ_MAX      350.0f  // 分蜂/逃逸时的高频范围

// ==================== 数据结构定义 ====================

typedef struct {
    float real;
    float imag;
} Complex_t;

typedef struct {
    float frequency;     // 频率 (Hz)
    float magnitude;     // 幅度
    float phase;         // 相位
    uint8_t binIndex;    // FFT频点索引
} FFT_Bin_t;

typedef struct {
    FFT_Bin_t bins[FFT_BIN_COUNT];
    float totalEnergy;           // 总能量
    float dominantFrequency;     // 主导频率
    float dominantMagnitude;     // 主导幅度
    float averageMagnitude;      // 平均幅度
    float spectralCentroid;      // 频谱质心
    float spectralVariance;      // 频谱方差
    float spectralEntropy;       // 频谱熵
    uint8_t peakCount;           // 峰值数量
    float beeBandEnergy;         // 蜂群频段能量
    float swarmBandRatio;        // 分蜂频段能量比
} FFT_Result_t;

typedef struct {
    int16_t raw[FFT_SAMPLE_COUNT];       // 原始采样值
    float windowed[FFT_SAMPLE_COUNT];    // 加窗后的值
    Complex_t complex[FFT_SAMPLE_COUNT]; // 复数形式
    uint16_t sampleIndex;
    bool isReady;
    uint32_t sampleStartTime;
} FFT_Buffer_t;

typedef struct {
    float frequency;
    float magnitude;
    float bandwidth;
} SpectralPeak_t;

// ==================== 全局实例 ====================

extern FFT_Buffer_t g_fftBuffer;
extern FFT_Result_t g_fftResult;

// ==================== FFT初始化 ====================

void FFT_Init(void);
void FFT_Deinit(void);
void FFT_Reset(void);

// ==================== 采样控制 ====================

bool FFT_StartSampling(void);
bool FFT_StopSampling(void);
bool FFT_IsSampling(void);
bool FFT_AddSample(int16_t sample);
bool FFT_IsBufferFull(void);

// ==================== 加窗函数 ====================

void FFT_ApplyHannWindow(void);
void FFT_ApplyHammingWindow(void);
void FFT_ApplyBlackmanWindow(void);
void FFT_NormalizeSamples(void);

// ==================== FFT核心算法 ====================

void FFT_Compute(Complex_t* data, uint16_t n);
void FFT_ComputeFFT(void);
void FFT_ComputeInverseFFT(Complex_t* data, uint16_t n);

// ==================== 频谱分析 ====================

void FFT_CalculateMagnitude(void);
void FFT_FindPeaks(SpectralPeak_t* peaks, uint8_t maxPeaks, uint8_t* peakCount);
void FFT_AnalyzeSpectrum(void);
float FFT_CalculateSpectralCentroid(void);
float FFT_CalculateSpectralVariance(float centroid);
float FFT_CalculateSpectralEntropy(void);
float FFT_CalculateBandEnergy(float minFreq, float maxFreq);
float FFT_CalculateBandRatio(float minFreq1, float maxFreq1, float minFreq2, float maxFreq2);

// ==================== 蜂群特定分析 ====================

float FFT_GetBeeActivityScore(void);
float FFT_GetSwarmRiskScore(void);
bool FFT_DetectSwarmPattern(float* confidence);
bool FFT_DetectNormalActivity(float* stability);

// ==================== 结果获取 ====================

const FFT_Result_t* FFT_GetResult(void);
float FFT_GetDominantFrequency(void);
float FFT_GetTotalEnergy(void);
float FFT_GetSpectralEntropy(void);
uint8_t FFT_GetPeakCount(void);

// ==================== 辅助函数 ====================

uint16_t FFT_ReverseBits(uint16_t value, uint16_t bits);
float FFT_GetFrequencyForBin(uint8_t bin);
uint8_t FFT_GetBinForFrequency(float frequency);
void FFT_DebugPrintResult(void);

#endif // FFT_ANALYZER_H
