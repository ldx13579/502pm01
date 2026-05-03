#include "fft_analyzer.h"
#include "config.h"
#include <Arduino.h>
#include <math.h>
#include <string.h>

// ==================== 全局实例 ====================

FFT_Buffer_t g_fftBuffer;
FFT_Result_t g_fftResult;

static bool g_isSampling = false;
static float g_pi = 3.14159265358979323846f;

// ==================== FFT初始化 ====================

void FFT_Init(void) {
    DEBUG_PRINTLN("Initializing FFT analyzer...");
    
    memset(&g_fftBuffer, 0, sizeof(FFT_Buffer_t));
    memset(&g_fftResult, 0, sizeof(FFT_Result_t));
    
    g_fftBuffer.sampleIndex = 0;
    g_fftBuffer.isReady = false;
    g_isSampling = false;
    
    DEBUG_PRINTF("FFT configuration: %d samples, %d Hz sample rate\n",
                 FFT_SAMPLE_COUNT, FFT_SAMPLE_RATE);
    DEBUG_PRINTF("Frequency resolution: %.2f Hz/bin\n", FFT_FREQ_RESOLUTION);
    DEBUG_PRINTLN("FFT analyzer initialized");
}

void FFT_Deinit(void) {
    FFT_StopSampling();
    DEBUG_PRINTLN("FFT analyzer deinitialized");
}

void FFT_Reset(void) {
    memset(&g_fftBuffer, 0, sizeof(FFT_Buffer_t));
    memset(&g_fftResult, 0, sizeof(FFT_Result_t));
    g_fftBuffer.sampleIndex = 0;
    g_fftBuffer.isReady = false;
    DEBUG_PRINTLN("FFT buffer reset");
}

// ==================== 采样控制 ====================

bool FFT_StartSampling(void) {
    if (g_isSampling) {
        DEBUG_PRINTLN("FFT already sampling");
        return true;
    }
    
    FFT_Reset();
    g_isSampling = true;
    g_fftBuffer.sampleStartTime = millis();
    
    DEBUG_PRINTLN("FFT sampling started");
    return true;
}

bool FFT_StopSampling(void) {
    if (!g_isSampling) {
        return true;
    }
    
    g_isSampling = false;
    DEBUG_PRINTLN("FFT sampling stopped");
    return true;
}

bool FFT_IsSampling(void) {
    return g_isSampling;
}

bool FFT_AddSample(int16_t sample) {
    if (!g_isSampling) {
        return false;
    }
    
    if (g_fftBuffer.sampleIndex >= FFT_SAMPLE_COUNT) {
        g_fftBuffer.isReady = true;
        return false;
    }
    
    // 移除直流偏置 (减去ADC中点)
    g_fftBuffer.raw[g_fftBuffer.sampleIndex] = sample;
    g_fftBuffer.sampleIndex++;
    
    if (g_fftBuffer.sampleIndex >= FFT_SAMPLE_COUNT) {
        g_fftBuffer.isReady = true;
        DEBUG_PRINTLN("FFT buffer full");
    }
    
    return true;
}

bool FFT_IsBufferFull(void) {
    return g_fftBuffer.isReady;
}

// ==================== 加窗函数 ====================

void FFT_ApplyHannWindow(void) {
    for (uint16_t i = 0; i < FFT_SAMPLE_COUNT; i++) {
        float multiplier = 0.5f * (1.0f - cos(2.0f * g_pi * (float)i / (float)(FFT_SAMPLE_COUNT - 1)));
        g_fftBuffer.windowed[i] = (float)g_fftBuffer.raw[i] * multiplier;
    }
    DEBUG_PRINTLN("Hann window applied");
}

void FFT_ApplyHammingWindow(void) {
    const float alpha = 0.54f;
    const float beta = 0.46f;
    
    for (uint16_t i = 0; i < FFT_SAMPLE_COUNT; i++) {
        float multiplier = alpha - beta * cos(2.0f * g_pi * (float)i / (float)(FFT_SAMPLE_COUNT - 1));
        g_fftBuffer.windowed[i] = (float)g_fftBuffer.raw[i] * multiplier;
    }
    DEBUG_PRINTLN("Hamming window applied");
}

void FFT_ApplyBlackmanWindow(void) {
    const float alpha0 = 0.42f;
    const float alpha1 = 0.5f;
    const float alpha2 = 0.08f;
    
    for (uint16_t i = 0; i < FFT_SAMPLE_COUNT; i++) {
        float n = (float)i / (float)(FFT_SAMPLE_COUNT - 1);
        float multiplier = alpha0 - alpha1 * cos(2.0f * g_pi * n) + alpha2 * cos(4.0f * g_pi * n);
        g_fftBuffer.windowed[i] = (float)g_fftBuffer.raw[i] * multiplier;
    }
    DEBUG_PRINTLN("Blackman window applied");
}

void FFT_NormalizeSamples(void) {
    // 计算直流分量
    float sum = 0.0f;
    for (uint16_t i = 0; i < FFT_SAMPLE_COUNT; i++) {
        sum += g_fftBuffer.windowed[i];
    }
    float dcOffset = sum / (float)FFT_SAMPLE_COUNT;
    
    // 移除直流分量
    for (uint16_t i = 0; i < FFT_SAMPLE_COUNT; i++) {
        g_fftBuffer.windowed[i] -= dcOffset;
    }
    
    // 填充复数数组
    for (uint16_t i = 0; i < FFT_SAMPLE_COUNT; i++) {
        g_fftBuffer.complex[i].real = g_fftBuffer.windowed[i];
        g_fftBuffer.complex[i].imag = 0.0f;
    }
    
    DEBUG_PRINTF("DC offset removed: %.2f\n", dcOffset);
}

// ==================== FFT核心算法 (Cooley-Tukey) ====================

uint16_t FFT_ReverseBits(uint16_t value, uint16_t bits) {
    uint16_t reversed = 0;
    for (uint16_t i = 0; i < bits; i++) {
        reversed <<= 1;
        reversed |= (value & 1);
        value >>= 1;
    }
    return reversed;
}

void FFT_Compute(Complex_t* data, uint16_t n) {
    // 计算需要的位数
    uint16_t bits = 0;
    while ((1 << bits) < n) {
        bits++;
    }
    
    // 位反转置换
    for (uint16_t i = 0; i < n; i++) {
        uint16_t j = FFT_ReverseBits(i, bits);
        if (j > i) {
            Complex_t temp = data[i];
            data[i] = data[j];
            data[j] = temp;
        }
    }
    
    // Cooley-Tukey FFT
    for (uint16_t m = 2; m <= n; m <<= 1) {
        float angle = -2.0f * g_pi / (float)m;
        Complex_t wm;
        wm.real = cos(angle);
        wm.imag = sin(angle);
        
        for (uint16_t k = 0; k < n; k += m) {
            Complex_t w;
            w.real = 1.0f;
            w.imag = 0.0f;
            
            for (uint16_t j = 0; j < m / 2; j++) {
                Complex_t t;
                t.real = w.real * data[k + j + m / 2].real - w.imag * data[k + j + m / 2].imag;
                t.imag = w.real * data[k + j + m / 2].imag + w.imag * data[k + j + m / 2].real;
                
                Complex_t u = data[k + j];
                
                data[k + j].real = u.real + t.real;
                data[k + j].imag = u.imag + t.imag;
                data[k + j + m / 2].real = u.real - t.real;
                data[k + j + m / 2].imag = u.imag - t.imag;
                
                // 更新旋转因子
                float temp = w.real;
                w.real = w.real * wm.real - w.imag * wm.imag;
                w.imag = temp * wm.imag + w.imag * wm.real;
            }
        }
    }
}

void FFT_ComputeFFT(void) {
    DEBUG_PRINTLN("Computing FFT...");
    
    // 1. 应用窗函数 (Hann窗口是振动分析的良好选择)
    FFT_ApplyHannWindow();
    
    // 2. 归一化和移除直流分量
    FFT_NormalizeSamples();
    
    // 3. 执行FFT
    FFT_Compute(g_fftBuffer.complex, FFT_SAMPLE_COUNT);
    
    // 4. 计算幅度
    FFT_CalculateMagnitude();
    
    // 5. 分析频谱
    FFT_AnalyzeSpectrum();
    
    DEBUG_PRINTLN("FFT computation complete");
}

void FFT_ComputeInverseFFT(Complex_t* data, uint16_t n) {
    // 共轭复数
    for (uint16_t i = 0; i < n; i++) {
        data[i].imag = -data[i].imag;
    }
    
    // 执行FFT
    FFT_Compute(data, n);
    
    // 缩放并再次共轭
    for (uint16_t i = 0; i < n; i++) {
        data[i].real /= (float)n;
        data[i].imag /= -(float)n;
    }
}

// ==================== 频谱分析 ====================

void FFT_CalculateMagnitude(void) {
    float maxMagnitude = 0.0f;
    uint8_t maxIndex = 0;
    float totalEnergy = 0.0f;
    float sumMagnitude = 0.0f;
    
    // 只处理前一半 (Nyquist频率)
    for (uint8_t i = 0; i < FFT_BIN_COUNT; i++) {
        float real = g_fftBuffer.complex[i].real;
        float imag = g_fftBuffer.complex[i].imag;
        
        // 计算幅度 (考虑窗口补偿因子 2.0)
        float magnitude = 2.0f * sqrt(real * real + imag * imag) / (float)FFT_SAMPLE_COUNT;
        
        // 计算相位
        float phase = atan2(imag, real);
        
        g_fftResult.bins[i].frequency = FFT_GetFrequencyForBin(i);
        g_fftResult.bins[i].magnitude = magnitude;
        g_fftResult.bins[i].phase = phase;
        g_fftResult.bins[i].binIndex = i;
        
        // 累计能量
        totalEnergy += magnitude * magnitude;
        sumMagnitude += magnitude;
        
        // 寻找最大值
        if (magnitude > maxMagnitude) {
            maxMagnitude = magnitude;
            maxIndex = i;
        }
    }
    
    // 存储结果
    g_fftResult.totalEnergy = totalEnergy;
    g_fftResult.dominantFrequency = FFT_GetFrequencyForBin(maxIndex);
    g_fftResult.dominantMagnitude = maxMagnitude;
    g_fftResult.averageMagnitude = sumMagnitude / (float)FFT_BIN_COUNT;
    
    DEBUG_PRINTF("Dominant frequency: %.2f Hz, Magnitude: %.4f\n",
                 g_fftResult.dominantFrequency, g_fftResult.dominantMagnitude);
    DEBUG_PRINTF("Total energy: %.4f, Average magnitude: %.4f\n",
                 g_fftResult.totalEnergy, g_fftResult.averageMagnitude);
}

void FFT_FindPeaks(SpectralPeak_t* peaks, uint8_t maxPeaks, uint8_t* peakCount) {
    if (peaks == NULL || peakCount == NULL) return;
    
    *peakCount = 0;
    const float noiseFloor = g_fftResult.averageMagnitude * 1.5f;
    
    for (uint8_t i = 2; i < FFT_BIN_COUNT - 2; i++) {
        float current = g_fftResult.bins[i].magnitude;
        
        // 检查是否是局部最大值
        if (current > noiseFloor &&
            current > g_fftResult.bins[i-1].magnitude &&
            current > g_fftResult.bins[i+1].magnitude &&
            current > g_fftResult.bins[i-2].magnitude &&
            current > g_fftResult.bins[i+2].magnitude) {
            
            if (*peakCount < maxPeaks) {
                peaks[*peakCount].frequency = g_fftResult.bins[i].frequency;
                peaks[*peakCount].magnitude = current;
                
                // 估算带宽 (简化)
                peaks[*peakCount].bandwidth = FFT_FREQ_RESOLUTION * 2;
                (*peakCount)++;
            }
        }
    }
    
    DEBUG_PRINTF("Found %d spectral peaks\n", *peakCount);
}

void FFT_AnalyzeSpectrum(void) {
    DEBUG_PRINTLN("Analyzing spectrum...");
    
    // 1. 计算频谱质心
    g_fftResult.spectralCentroid = FFT_CalculateSpectralCentroid();
    
    // 2. 计算频谱方差
    g_fftResult.spectralVariance = FFT_CalculateSpectralVariance(g_fftResult.spectralCentroid);
    
    // 3. 计算频谱熵
    g_fftResult.spectralEntropy = FFT_CalculateSpectralEntropy();
    
    // 4. 计算蜂群频段能量
    g_fftResult.beeBandEnergy = FFT_CalculateBandEnergy(BEE_MIN_FREQ, BEE_MAX_FREQ);
    
    // 5. 计算分蜂频段能量比
    g_fftResult.swarmBandRatio = FFT_CalculateBandRatio(
        BEE_SWARM_FREQ_MIN, BEE_SWARM_FREQ_MAX,
        BEE_MIN_FREQ, BEE_MAX_FREQ
    );
    
    // 6. 寻找峰值
    SpectralPeak_t peaks[10];
    FFT_FindPeaks(peaks, 10, &g_fftResult.peakCount);
    
    DEBUG_PRINTLN("=== Spectrum Analysis ===");
    DEBUG_PRINTF("Spectral Centroid: %.2f Hz\n", g_fftResult.spectralCentroid);
    DEBUG_PRINTF("Spectral Variance: %.4f\n", g_fftResult.spectralVariance);
    DEBUG_PRINTF("Spectral Entropy: %.4f\n", g_fftResult.spectralEntropy);
    DEBUG_PRINTF("Bee Band Energy: %.4f\n", g_fftResult.beeBandEnergy);
    DEBUG_PRINTF("Swarm Band Ratio: %.4f\n", g_fftResult.swarmBandRatio);
    DEBUG_PRINTF("Peak Count: %d\n", g_fftResult.peakCount);
}

float FFT_CalculateSpectralCentroid(void) {
    if (g_fftResult.totalEnergy == 0) return 0.0f;
    
    float weightedSum = 0.0f;
    
    for (uint8_t i = 1; i < FFT_BIN_COUNT; i++) {
        float freq = FFT_GetFrequencyForBin(i);
        float mag = g_fftResult.bins[i].magnitude;
        weightedSum += freq * mag;
    }
    
    return weightedSum / (g_fftResult.averageMagnitude * FFT_BIN_COUNT);
}

float FFT_CalculateSpectralVariance(float centroid) {
    if (g_fftResult.totalEnergy == 0) return 0.0f;
    
    float variance = 0.0f;
    float totalWeight = 0.0f;
    
    for (uint8_t i = 1; i < FFT_BIN_COUNT; i++) {
        float freq = FFT_GetFrequencyForBin(i);
        float mag = g_fftResult.bins[i].magnitude;
        float diff = freq - centroid;
        
        variance += diff * diff * mag;
        totalWeight += mag;
    }
    
    if (totalWeight == 0) return 0.0f;
    return variance / totalWeight;
}

float FFT_CalculateSpectralEntropy(void) {
    float entropy = 0.0f;
    float totalMagnitude = 0.0f;
    
    // 计算总幅度
    for (uint8_t i = 1; i < FFT_BIN_COUNT; i++) {
        totalMagnitude += g_fftResult.bins[i].magnitude;
    }
    
    if (totalMagnitude == 0) return 0.0f;
    
    // 计算熵
    for (uint8_t i = 1; i < FFT_BIN_COUNT; i++) {
        float prob = g_fftResult.bins[i].magnitude / totalMagnitude;
        if (prob > 0.0001f) {
            entropy -= prob * log(prob);
        }
    }
    
    // 归一化 (最大熵为log(n))
    float maxEntropy = log((float)(FFT_BIN_COUNT - 1));
    if (maxEntropy > 0) {
        entropy /= maxEntropy;
    }
    
    return entropy;
}

float FFT_CalculateBandEnergy(float minFreq, float maxFreq) {
    float energy = 0.0f;
    
    uint8_t startBin = FFT_GetBinForFrequency(minFreq);
    uint8_t endBin = FFT_GetBinForFrequency(maxFreq);
    
    // 限制范围
    if (startBin < 1) startBin = 1;
    if (endBin >= FFT_BIN_COUNT) endBin = FFT_BIN_COUNT - 1;
    
    for (uint8_t i = startBin; i <= endBin; i++) {
        float mag = g_fftResult.bins[i].magnitude;
        energy += mag * mag;
    }
    
    return energy;
}

float FFT_CalculateBandRatio(float minFreq1, float maxFreq1, float minFreq2, float maxFreq2) {
    float energy1 = FFT_CalculateBandEnergy(minFreq1, maxFreq1);
    float energy2 = FFT_CalculateBandEnergy(minFreq2, maxFreq2);
    
    if (energy2 == 0) return 0.0f;
    return energy1 / energy2;
}

// ==================== 蜂群特定分析 ====================

float FFT_GetBeeActivityScore(void) {
    // 综合多个指标计算蜂群活跃度分数 (0-100)
    
    float score = 0.0f;
    
    // 1. 蜂群频段能量 (40%)
    if (g_fftResult.beeBandEnergy > 0) {
        float energyScore = log10(g_fftResult.beeBandEnergy + 1.0f) * 20.0f;
        score += ClampFloat(energyScore, 0.0f, 40.0f);
    }
    
    // 2. 主导幅度 (30%)
    float magScore = g_fftResult.dominantMagnitude * 500.0f;
    score += ClampFloat(magScore, 0.0f, 30.0f);
    
    // 3. 频谱熵 (20%) - 熵越低表示信号越规律
    float entropyScore = (1.0f - g_fftResult.spectralEntropy) * 20.0f;
    score += ClampFloat(entropyScore, 0.0f, 20.0f);
    
    // 4. 峰值数量 (10%)
    float peakScore = (float)g_fftResult.peakCount * 3.0f;
    score += ClampFloat(peakScore, 0.0f, 10.0f);
    
    DEBUG_PRINTF("Bee activity score: %.1f/100\n", score);
    return ClampFloat(score, 0.0f, 100.0f);
}

float FFT_GetSwarmRiskScore(void) {
    // 计算分蜂/逃逸风险分数 (0-100)
    
    float score = 0.0f;
    
    // 1. 分蜂频段能量比 (40%)
    // 分蜂时蜂群振动频率会向200-350Hz范围移动
    float ratioScore = g_fftResult.swarmBandRatio * 80.0f;
    score += ClampFloat(ratioScore, 0.0f, 40.0f);
    
    // 2. 频谱质心位置 (30%)
    // 如果质心在分蜂频率范围内，增加风险
    float centroidScore = 0.0f;
    if (g_fftResult.spectralCentroid >= BEE_SWARM_FREQ_MIN && 
        g_fftResult.spectralCentroid <= BEE_SWARM_FREQ_MAX) {
        centroidScore = 30.0f;
    } else if (g_fftResult.spectralCentroid > BEE_SWARM_FREQ_MIN * 0.8f &&
               g_fftResult.spectralCentroid < BEE_SWARM_FREQ_MAX * 1.2f) {
        centroidScore = 15.0f;
    }
    score += centroidScore;
    
    // 3. 频谱方差 (20%)
    // 分蜂前振动会变得不规律，方差增加
    float varianceScore = sqrt(g_fftResult.spectralVariance) * 0.1f;
    score += ClampFloat(varianceScore, 0.0f, 20.0f);
    
    // 4. 主导频率检查 (10%)
    float domFreqScore = 0.0f;
    if (g_fftResult.dominantFrequency >= BEE_SWARM_FREQ_MIN &&
        g_fftResult.dominantFrequency <= BEE_SWARM_FREQ_MAX) {
        domFreqScore = 10.0f;
    }
    score += domFreqScore;
    
    DEBUG_PRINTF("Swarm risk score: %.1f/100\n", score);
    return ClampFloat(score, 0.0f, 100.0f);
}

bool FFT_DetectSwarmPattern(float* confidence) {
    if (confidence == NULL) return false;
    
    float riskScore = FFT_GetSwarmRiskScore();
    *confidence = riskScore / 100.0f;
    
    // 风险分数超过70认为有分蜂模式
    bool detected = (riskScore >= 70.0f);
    
    DEBUG_PRINTF("Swarm pattern detection: %s (confidence: %.1f%%)\n",
                 detected ? "DETECTED" : "NOT DETECTED", *confidence * 100.0f);
    
    return detected;
}

bool FFT_DetectNormalActivity(float* stability) {
    if (stability == NULL) return false;
    
    float activityScore = FFT_GetBeeActivityScore();
    
    // 正常活跃度应该在30-80之间
    bool isNormal = (activityScore >= 30.0f && activityScore <= 80.0f);
    
    // 稳定性基于频谱熵
    *stability = 1.0f - g_fftResult.spectralEntropy;
    
    DEBUG_PRINTF("Normal activity: %s (stability: %.1f%%)\n",
                 isNormal ? "YES" : "NO", *stability * 100.0f);
    
    return isNormal;
}

// ==================== 结果获取 ====================

const FFT_Result_t* FFT_GetResult(void) {
    return &g_fftResult;
}

float FFT_GetDominantFrequency(void) {
    return g_fftResult.dominantFrequency;
}

float FFT_GetTotalEnergy(void) {
    return g_fftResult.totalEnergy;
}

float FFT_GetSpectralEntropy(void) {
    return g_fftResult.spectralEntropy;
}

uint8_t FFT_GetPeakCount(void) {
    return g_fftResult.peakCount;
}

// ==================== 辅助函数 ====================

float FFT_GetFrequencyForBin(uint8_t bin) {
    return (float)bin * FFT_FREQ_RESOLUTION;
}

uint8_t FFT_GetBinForFrequency(float frequency) {
    return (uint8_t)(frequency / FFT_FREQ_RESOLUTION + 0.5f);
}

void FFT_DebugPrintResult(void) {
    DEBUG_PRINTLN("\n=== FFT Result ===");
    DEBUG_PRINTF("Dominant Frequency: %.2f Hz\n", g_fftResult.dominantFrequency);
    DEBUG_PRINTF("Dominant Magnitude: %.4f\n", g_fftResult.dominantMagnitude);
    DEBUG_PRINTF("Total Energy: %.4f\n", g_fftResult.totalEnergy);
    DEBUG_PRINTF("Average Magnitude: %.4f\n", g_fftResult.averageMagnitude);
    DEBUG_PRINTF("Spectral Centroid: %.2f Hz\n", g_fftResult.spectralCentroid);
    DEBUG_PRINTF("Spectral Variance: %.4f\n", g_fftResult.spectralVariance);
    DEBUG_PRINTF("Spectral Entropy: %.4f\n", g_fftResult.spectralEntropy);
    DEBUG_PRINTF("Bee Band Energy: %.4f\n", g_fftResult.beeBandEnergy);
    DEBUG_PRINTF("Swarm Band Ratio: %.4f\n", g_fftResult.swarmBandRatio);
    DEBUG_PRINTF("Peak Count: %d\n", g_fftResult.peakCount);
    DEBUG_PRINTF("Bee Activity Score: %.1f\n", FFT_GetBeeActivityScore());
    DEBUG_PRINTF("Swarm Risk Score: %.1f\n", FFT_GetSwarmRiskScore());
    
    // 打印前20个频点
    DEBUG_PRINTLN("\nFirst 20 frequency bins:");
    for (uint8_t i = 0; i < 20 && i < FFT_BIN_COUNT; i++) {
        DEBUG_PRINTF("  [%d] %.1f Hz: %.4f\n", 
                     i, g_fftResult.bins[i].frequency, g_fftResult.bins[i].magnitude);
    }
}
