#include "mic_sensor.h"
#include "config.h"
#include <Arduino.h>
#include <user_interface.h>
#include <math.h>
#include <string.h>

// ==================== 全局实例 ====================

MIC_FFT_Buffer_t g_micFFTBuffer;
MIC_FFT_Result_t g_micFFTResult;
SwarmDetection_t g_swarmDetection;

AudioEnergySegment_t g_audioEnergyHistory[AUDIO_ENERGY_HISTORY_SIZE];
uint8_t g_audioEnergyHistoryIndex = 0;
uint8_t g_audioEnergyHistoryCount = 0;

ExtendedAudioHistory_t g_extendedAudioHistory[EXTENDED_AUDIO_HISTORY_SIZE];
uint8_t g_extendedAudioIndex = 0;
uint8_t g_extendedAudioCount = 0;

static bool g_micInitialized = false;
static volatile bool g_isSampling = false;
static bool g_timerEnabled = false;
static float g_pi = 3.14159265358979323846f;

// ==================== 定时器中断配置 ====================

#define MIC_TIMER_FREQ          MIC_SAMPLE_RATE_HZ
#define MIC_TIMER_RELOAD        (80000000UL / 16 / MIC_TIMER_FREQ)

// ==================== 定时器中断服务程序 ====================

void IRAM_ATTR MicSensor_TimerISR(void) {
    if (!g_isSampling) return;
    
    int16_t rawValue = system_adc_read();
    int16_t sample = rawValue - 512;
    
    if (g_micFFTBuffer.sampleIndex < MIC_FFT_SAMPLE_COUNT) {
        g_micFFTBuffer.raw[g_micFFTBuffer.sampleIndex] = sample;
        g_micFFTBuffer.sampleIndex++;
    }
    
    if (g_micFFTBuffer.sampleIndex >= MIC_FFT_SAMPLE_COUNT) {
        g_micFFTBuffer.isReady = true;
    }
}

// ==================== 定时器中断控制 ====================

void MicSensor_EnableTimerInterrupt(void) {
    if (g_timerEnabled) return;
    
    DEBUG_PRINTLN("Enabling timer1 interrupt for microphone sampling...");
    
    timer1_disable();
    timer1_attachInterrupt(MicSensor_TimerISR);
    
    uint32_t reloadValue = MIC_TIMER_RELOAD;
    
    timer1_enable(TIM_DIV16, TIM_EDGE, TIM_LOOP);
    timer1_write(reloadValue);
    
    g_timerEnabled = true;
    
    DEBUG_PRINTF("Microphone Timer1 enabled: reload=%u, freq=%d Hz\n",
                 reloadValue, MIC_TIMER_FREQ);
}

void MicSensor_DisableTimerInterrupt(void) {
    if (!g_timerEnabled) return;
    
    DEBUG_PRINTLN("Disabling microphone timer1 interrupt...");
    
    timer1_disable();
    g_timerEnabled = false;
    
    DEBUG_PRINTLN("Microphone Timer1 disabled");
}

// ==================== 麦克风初始化 ====================

bool MicSensor_Init(void) {
    DEBUG_PRINTLN("Initializing microphone sensor...");
    
    pinMode(MIC_SENSOR_PIN, INPUT);
    
    memset(&g_micFFTBuffer, 0, sizeof(MIC_FFT_Buffer_t));
    memset(&g_micFFTResult, 0, sizeof(MIC_FFT_Result_t));
    
    g_micFFTBuffer.sampleIndex = 0;
    g_micFFTBuffer.isReady = false;
    g_isSampling = false;
    g_timerEnabled = false;
    
    SwarmDetection_Init();
    
    memset(g_micEnergyHistory, 0, sizeof(g_micEnergyHistory));
    g_micEnergyHistoryIndex = 0;
    
    g_micInitialized = true;
    
    DEBUG_PRINTF("Microphone initialized: %d samples, %d Hz sample rate\n",
                 MIC_FFT_SAMPLE_COUNT, MIC_FFT_SAMPLE_RATE);
    DEBUG_PRINTF("Frequency resolution: %.2f Hz/bin\n", MIC_FFT_FREQ_RESOLUTION);
    DEBUG_PRINTF("Swarm band: %.0f-%.0f Hz\n", SWARM_BAND_MIN_FREQ, SWARM_BAND_MAX_FREQ);
    
    return true;
}

void MicSensor_Deinit(void) {
    MicSensor_StopSampling();
    MicSensor_DisableTimerInterrupt();
    g_micInitialized = false;
    DEBUG_PRINTLN("Microphone sensor deinitialized");
}

void MicSensor_Reset(void) {
    memset(&g_micFFTBuffer, 0, sizeof(MIC_FFT_Buffer_t));
    memset(&g_micFFTResult, 0, sizeof(MIC_FFT_Result_t));
    g_micFFTBuffer.sampleIndex = 0;
    g_micFFTBuffer.isReady = false;
    DEBUG_PRINTLN("Microphone buffer reset");
}

// ==================== 采样控制 ====================

bool MicSensor_StartSampling(void) {
    if (!g_micInitialized) {
        return false;
    }
    
    if (g_isSampling) {
        DEBUG_PRINTLN("Microphone already sampling");
        return true;
    }
    
    MicFFT_Init();
    MicSensor_Reset();
    
    g_isSampling = true;
    g_micFFTBuffer.sampleStartTime = millis();
    
    MicSensor_EnableTimerInterrupt();
    
    DEBUG_PRINTLN("Microphone sampling started");
    return true;
}

bool MicSensor_StopSampling(void) {
    if (!g_micInitialized) {
        return false;
    }
    
    MicSensor_DisableTimerInterrupt();
    g_isSampling = false;
    
    DEBUG_PRINTLN("Microphone sampling stopped");
    DEBUG_PRINTF("Samples collected: %d\n", g_micFFTBuffer.sampleIndex);
    
    return true;
}

bool MicSensor_IsSampling(void) {
    return g_isSampling;
}

bool MicSensor_AddSample(int16_t sample) {
    if (!g_isSampling) {
        return false;
    }
    
    if (g_micFFTBuffer.sampleIndex >= MIC_FFT_SAMPLE_COUNT) {
        g_micFFTBuffer.isReady = true;
        return false;
    }
    
    g_micFFTBuffer.raw[g_micFFTBuffer.sampleIndex] = sample;
    g_micFFTBuffer.sampleIndex++;
    
    if (g_micFFTBuffer.sampleIndex >= MIC_FFT_SAMPLE_COUNT) {
        g_micFFTBuffer.isReady = true;
    }
    
    return true;
}

bool MicSensor_IsBufferFull(void) {
    return g_micFFTBuffer.isReady;
}

// ==================== FFT核心算法 ====================

void MicFFT_Init(void) {
    DEBUG_PRINTLN("Initializing microphone FFT analyzer...");
    
    memset(&g_micFFTBuffer, 0, sizeof(MIC_FFT_Buffer_t));
    memset(&g_micFFTResult, 0, sizeof(MIC_FFT_Result_t));
    
    g_micFFTBuffer.sampleIndex = 0;
    g_micFFTBuffer.isReady = false;
    
    DEBUG_PRINTLN("Microphone FFT analyzer initialized");
}

uint16_t MicFFT_ReverseBits(uint16_t value, uint16_t bits) {
    uint16_t reversed = 0;
    for (uint16_t i = 0; i < bits; i++) {
        reversed <<= 1;
        reversed |= (value & 1);
        value >>= 1;
    }
    return reversed;
}

void MicFFT_Compute(MIC_Complex_t* data, uint16_t n) {
    uint16_t bits = 0;
    while ((1 << bits) < n) {
        bits++;
    }
    
    for (uint16_t i = 0; i < n; i++) {
        uint16_t j = MicFFT_ReverseBits(i, bits);
        if (j > i) {
            MIC_Complex_t temp = data[i];
            data[i] = data[j];
            data[j] = temp;
        }
    }
    
    for (uint16_t m = 2; m <= n; m <<= 1) {
        float angle = -2.0f * g_pi / (float)m;
        MIC_Complex_t wm;
        wm.real = cos(angle);
        wm.imag = sin(angle);
        
        for (uint16_t k = 0; k < n; k += m) {
            MIC_Complex_t w;
            w.real = 1.0f;
            w.imag = 0.0f;
            
            for (uint16_t j = 0; j < m / 2; j++) {
                MIC_Complex_t t;
                t.real = w.real * data[k + j + m / 2].real - w.imag * data[k + j + m / 2].imag;
                t.imag = w.real * data[k + j + m / 2].imag + w.imag * data[k + j + m / 2].real;
                
                MIC_Complex_t u = data[k + j];
                
                data[k + j].real = u.real + t.real;
                data[k + j].imag = u.imag + t.imag;
                data[k + j + m / 2].real = u.real - t.real;
                data[k + j + m / 2].imag = u.imag - t.imag;
                
                float temp = w.real;
                w.real = w.real * wm.real - w.imag * wm.imag;
                w.imag = temp * wm.imag + w.imag * wm.real;
            }
        }
    }
}

void MicFFT_ApplyHannWindow(void) {
    for (uint16_t i = 0; i < MIC_FFT_SAMPLE_COUNT; i++) {
        float multiplier = 0.5f * (1.0f - cos(2.0f * g_pi * (float)i / (float)(MIC_FFT_SAMPLE_COUNT - 1)));
        g_micFFTBuffer.windowed[i] = (float)g_micFFTBuffer.raw[i] * multiplier;
    }
}

void MicFFT_ApplyHammingWindow(void) {
    const float alpha = 0.54f;
    const float beta = 0.46f;
    
    for (uint16_t i = 0; i < MIC_FFT_SAMPLE_COUNT; i++) {
        float multiplier = alpha - beta * cos(2.0f * g_pi * (float)i / (float)(MIC_FFT_SAMPLE_COUNT - 1));
        g_micFFTBuffer.windowed[i] = (float)g_micFFTBuffer.raw[i] * multiplier;
    }
}

void MicFFT_NormalizeSamples(void) {
    float sum = 0.0f;
    for (uint16_t i = 0; i < MIC_FFT_SAMPLE_COUNT; i++) {
        sum += g_micFFTBuffer.windowed[i];
    }
    float dcOffset = sum / (float)MIC_FFT_SAMPLE_COUNT;
    
    for (uint16_t i = 0; i < MIC_FFT_SAMPLE_COUNT; i++) {
        g_micFFTBuffer.windowed[i] -= dcOffset;
    }
    
    for (uint16_t i = 0; i < MIC_FFT_SAMPLE_COUNT; i++) {
        g_micFFTBuffer.complex[i].real = g_micFFTBuffer.windowed[i];
        g_micFFTBuffer.complex[i].imag = 0.0f;
    }
    
    DEBUG_PRINTF("DC offset removed: %.2f\n", dcOffset);
}

void MicFFT_CalculateMagnitude(void) {
    float maxMagnitude = 0.0f;
    uint8_t maxIndex = 0;
    float totalEnergy = 0.0f;
    float sumMagnitude = 0.0f;
    
    for (uint8_t i = 0; i < MIC_FFT_BIN_COUNT; i++) {
        float real = g_micFFTBuffer.complex[i].real;
        float imag = g_micFFTBuffer.complex[i].imag;
        
        float magnitude = 2.0f * sqrt(real * real + imag * imag) / (float)MIC_FFT_SAMPLE_COUNT;
        float phase = atan2(imag, real);
        
        g_micFFTResult.bins[i].frequency = (float)i * MIC_FFT_FREQ_RESOLUTION;
        g_micFFTResult.bins[i].magnitude = magnitude;
        g_micFFTResult.bins[i].phase = phase;
        g_micFFTResult.bins[i].binIndex = i;
        
        totalEnergy += magnitude * magnitude;
        sumMagnitude += magnitude;
        
        if (magnitude > maxMagnitude) {
            maxMagnitude = magnitude;
            maxIndex = i;
        }
    }
    
    g_micFFTResult.totalEnergy = totalEnergy;
    g_micFFTResult.dominantFrequency = (float)maxIndex * MIC_FFT_FREQ_RESOLUTION;
    g_micFFTResult.dominantMagnitude = maxMagnitude;
    g_micFFTResult.averageMagnitude = sumMagnitude / (float)MIC_FFT_BIN_COUNT;
    
    DEBUG_PRINTF("Dominant frequency: %.2f Hz, Magnitude: %.4f\n",
                 g_micFFTResult.dominantFrequency, g_micFFTResult.dominantMagnitude);
}

float MicFFT_GetFrequencyForBin(uint8_t bin) {
    return (float)bin * MIC_FFT_FREQ_RESOLUTION;
}

uint8_t MicFFT_GetBinForFrequency(float frequency) {
    return (uint8_t)(frequency / MIC_FFT_FREQ_RESOLUTION + 0.5f);
}

float MicFFT_CalculateSpectralCentroid(void) {
    if (g_micFFTResult.totalEnergy == 0) return 0.0f;
    
    float weightedSum = 0.0f;
    float totalMagnitude = 0.0f;
    
    for (uint8_t i = 1; i < MIC_FFT_BIN_COUNT; i++) {
        float freq = MicFFT_GetFrequencyForBin(i);
        float mag = g_micFFTResult.bins[i].magnitude;
        weightedSum += freq * mag;
        totalMagnitude += mag;
    }
    
    if (totalMagnitude == 0) return 0.0f;
    return weightedSum / totalMagnitude;
}

float MicFFT_CalculateSpectralVariance(float centroid) {
    if (g_micFFTResult.totalEnergy == 0) return 0.0f;
    
    float variance = 0.0f;
    float totalWeight = 0.0f;
    
    for (uint8_t i = 1; i < MIC_FFT_BIN_COUNT; i++) {
        float freq = MicFFT_GetFrequencyForBin(i);
        float mag = g_micFFTResult.bins[i].magnitude;
        float diff = freq - centroid;
        
        variance += diff * diff * mag;
        totalWeight += mag;
    }
    
    if (totalWeight == 0) return 0.0f;
    return variance / totalWeight;
}

float MicFFT_CalculateSpectralEntropy(void) {
    float entropy = 0.0f;
    float totalMagnitude = 0.0f;
    
    for (uint8_t i = 1; i < MIC_FFT_BIN_COUNT; i++) {
        totalMagnitude += g_micFFTResult.bins[i].magnitude;
    }
    
    if (totalMagnitude == 0) return 0.0f;
    
    for (uint8_t i = 1; i < MIC_FFT_BIN_COUNT; i++) {
        float prob = g_micFFTResult.bins[i].magnitude / totalMagnitude;
        if (prob > 0.0001f) {
            entropy -= prob * log(prob);
        }
    }
    
    float maxEntropy = log((float)(MIC_FFT_BIN_COUNT - 1));
    if (maxEntropy > 0) {
        entropy /= maxEntropy;
    }
    
    return entropy;
}

float MicFFT_CalculateBandEnergy(float minFreq, float maxFreq) {
    float energy = 0.0f;
    
    uint8_t startBin = MicFFT_GetBinForFrequency(minFreq);
    uint8_t endBin = MicFFT_GetBinForFrequency(maxFreq);
    
    if (startBin < 1) startBin = 1;
    if (endBin >= MIC_FFT_BIN_COUNT) endBin = MIC_FFT_BIN_COUNT - 1;
    
    for (uint8_t i = startBin; i <= endBin; i++) {
        float mag = g_micFFTResult.bins[i].magnitude;
        energy += mag * mag;
    }
    
    return energy;
}

float MicFFT_GetSwarmBandEnergy(void) {
    g_micFFTResult.swarmBandEnergy = MicFFT_CalculateBandEnergy(SWARM_BAND_MIN_FREQ, SWARM_BAND_MAX_FREQ);
    return g_micFFTResult.swarmBandEnergy;
}

float MicFFT_GetSwarmBandRatio(void) {
    float swarmEnergy = MicFFT_GetSwarmBandEnergy();
    float totalEnergy = MicFFT_CalculateBandEnergy(50.0f, 500.0f);
    
    if (totalEnergy == 0) return 0.0f;
    
    g_micFFTResult.swarmBandRatio = swarmEnergy / totalEnergy;
    g_micFFTResult.swarmBandEnergyNormalized = g_micFFTResult.swarmBandRatio;
    
    return g_micFFTResult.swarmBandRatio;
}

void MicFFT_AnalyzeSpectrum(void) {
    DEBUG_PRINTLN("Analyzing microphone spectrum...");
    
    g_micFFTResult.spectralCentroid = MicFFT_CalculateSpectralCentroid();
    g_micFFTResult.spectralVariance = MicFFT_CalculateSpectralVariance(g_micFFTResult.spectralCentroid);
    g_micFFTResult.spectralEntropy = MicFFT_CalculateSpectralEntropy();
    
    g_micFFTResult.swarmBandEnergy = MicFFT_GetSwarmBandEnergy();
    g_micFFTResult.swarmBandRatio = MicFFT_GetSwarmBandRatio();
    
    DEBUG_PRINTLN("=== Microphone Spectrum Analysis ===");
    DEBUG_PRINTF("Spectral Centroid: %.2f Hz\n", g_micFFTResult.spectralCentroid);
    DEBUG_PRINTF("Spectral Variance: %.4f\n", g_micFFTResult.spectralVariance);
    DEBUG_PRINTF("Spectral Entropy: %.4f\n", g_micFFTResult.spectralEntropy);
    DEBUG_PRINTF("Swarm Band Energy: %.4f\n", g_micFFTResult.swarmBandEnergy);
    DEBUG_PRINTF("Swarm Band Ratio: %.4f\n", g_micFFTResult.swarmBandRatio);
}

void MicFFT_ComputeFFT(void) {
    DEBUG_PRINTLN("Computing microphone FFT...");
    
    MicFFT_ApplyHannWindow();
    MicFFT_NormalizeSamples();
    MicFFT_Compute(g_micFFTBuffer.complex, MIC_FFT_SAMPLE_COUNT);
    MicFFT_CalculateMagnitude();
    MicFFT_AnalyzeSpectrum();
    
    DEBUG_PRINTLN("Microphone FFT computation complete");
}

// ==================== 分蜂热检测 ====================

void SwarmDetection_Init(void) {
    memset(&g_swarmDetection, 0, sizeof(SwarmDetection_t));
    g_swarmDetection.state = SWARM_STATE_NORMAL;
    g_swarmDetection.baselineEnergy = 0.0f;
    g_swarmDetection.currentEnergy = 0.0f;
    g_swarmDetection.energyDropPercent = 0.0f;
    g_swarmDetection.dropStartTime = 0;
    g_swarmDetection.dropDuration = 0;
    g_swarmDetection.vibrationAbnormal = false;
    g_swarmDetection.alertLevel = 0;
    g_swarmDetection.lastUpdateTime = 0;
    
    AudioEnergyHistory_Init();
    ExtendedAudioHistory_Init();
    
    DEBUG_PRINTLN("Swarm detection initialized with extended audio history");
}

void SwarmDetection_Reset(void) {
    SwarmDetection_Init();
    DEBUG_PRINTLN("Swarm detection reset");
}

bool SwarmDetection_Update(float currentEnergy, bool vibrationAbnormal) {
    g_swarmDetection.currentEnergy = currentEnergy;
    g_swarmDetection.vibrationAbnormal = vibrationAbnormal;
    g_swarmDetection.lastUpdateTime = millis();
    
    AudioEnergyHistory_Add(currentEnergy);
    ExtendedAudioHistory_Add(currentEnergy);
    
    if (g_swarmDetection.baselineEnergy == 0.0f) {
        g_swarmDetection.baselineEnergy = AudioEnergyHistory_GetBaseline();
        if (g_swarmDetection.baselineEnergy > 0) {
            DEBUG_PRINTF("Swarm detection baseline set: %.4f\n", g_swarmDetection.baselineEnergy);
        }
        return false;
    }
    
    float baseline = AudioEnergyHistory_GetBaseline();
    if (baseline > 0) {
        g_swarmDetection.baselineEnergy = baseline;
    }
    
    if (g_swarmDetection.baselineEnergy > 0) {
        g_swarmDetection.energyDropPercent = ExtendedAudioHistory_GetDropPercent();
    }
    
    bool isContinuousDrop = ExtendedAudioHistory_CheckContinuousDrop(
        AUDIO_MIN_DROP_CONSECUTIVE, SWARM_ENERGY_DROP_THRESHOLD);
    
    uint16_t maxConsecutiveDrop = ExtendedAudioHistory_GetMaxConsecutiveDrop(SWARM_ENERGY_DROP_THRESHOLD);
    
    if (isContinuousDrop) {
        if (g_swarmDetection.dropStartTime == 0) {
            g_swarmDetection.dropStartTime = millis();
        }
        g_swarmDetection.dropDuration = ExtendedAudioHistory_GetTotalDropDuration();
        
        DEBUG_PRINTF("Continuous drop detected: %u consecutive segments, duration: %ums\n",
                     maxConsecutiveDrop, g_swarmDetection.dropDuration);
    }
    
    if (g_swarmDetection.energyDropPercent >= SWARM_ENERGY_DROP_THRESHOLD) {
        if (g_swarmDetection.state == SWARM_STATE_NORMAL) {
            g_swarmDetection.state = SWARM_STATE_ENERGY_DROPPING;
            if (g_swarmDetection.dropStartTime == 0) {
                g_swarmDetection.dropStartTime = millis();
            }
            DEBUG_PRINTF("Swarm energy dropping detected: %.1f%%\n", 
                         g_swarmDetection.energyDropPercent * 100);
        }
    } else {
        if (g_swarmDetection.state == SWARM_STATE_ENERGY_DROPPING) {
            g_swarmDetection.state = SWARM_STATE_NORMAL;
            g_swarmDetection.dropStartTime = 0;
            g_swarmDetection.dropDuration = 0;
            DEBUG_PRINTLN("Swarm energy recovered, returning to normal");
        }
    }
    
    if (isContinuousDrop && g_swarmDetection.energyDropPercent >= SWARM_ENERGY_DROP_THRESHOLD) {
        switch (g_swarmDetection.state) {
            case SWARM_STATE_NORMAL:
                g_swarmDetection.state = SWARM_STATE_ENERGY_DROPPING;
                break;
                
            case SWARM_STATE_ENERGY_DROPPING:
                if (g_swarmDetection.dropDuration >= SWARM_DROP_DURATION_MIN) {
                    if (vibrationAbnormal) {
                        g_swarmDetection.state = SWARM_STATE_SWARM_IMMINENT;
                        g_swarmDetection.alertLevel = 2;
                        DEBUG_PRINTLN("WARNING: Swarm imminent! Continuous drop + vibration abnormal");
                    } else {
                        g_swarmDetection.state = SWARM_STATE_PRE_SWARM;
                        g_swarmDetection.alertLevel = 1;
                        DEBUG_PRINTLN("Pre-swarm state detected (continuous drop sustained)");
                    }
                }
                break;
                
            case SWARM_STATE_PRE_SWARM:
                if (vibrationAbnormal) {
                    g_swarmDetection.state = SWARM_STATE_SWARM_IMMINENT;
                    g_swarmDetection.alertLevel = 2;
                    DEBUG_PRINTLN("WARNING: Swarm imminent! Vibration abnormal detected");
                }
                break;
                
            case SWARM_STATE_SWARM_IMMINENT:
                break;
        }
    } else if (!isContinuousDrop && g_swarmDetection.energyDropPercent < SWARM_ENERGY_DROP_THRESHOLD) {
        if (g_swarmDetection.state != SWARM_STATE_NORMAL && g_swarmDetection.state != SWARM_STATE_SWARM_IMMINENT) {
            g_swarmDetection.state = SWARM_STATE_NORMAL;
            g_swarmDetection.dropStartTime = 0;
            g_swarmDetection.dropDuration = 0;
            g_swarmDetection.alertLevel = 0;
        }
    }
    
    return (g_swarmDetection.state >= SWARM_STATE_PRE_SWARM);
}

float SwarmDetection_GetEnergyDropPercent(void) {
    return g_swarmDetection.energyDropPercent;
}

uint32_t SwarmDetection_GetDropDuration(void) {
    if (g_swarmDetection.dropStartTime == 0) return 0;
    return millis() - g_swarmDetection.dropStartTime;
}

SwarmDetectState_t SwarmDetection_GetState(void) {
    return g_swarmDetection.state;
}

bool SwarmDetection_IsSwarmImminent(void) {
    return (g_swarmDetection.state == SWARM_STATE_SWARM_IMMINENT);
}

const char* SwarmDetection_GetStateString(void) {
    switch (g_swarmDetection.state) {
        case SWARM_STATE_NORMAL: return "NORMAL";
        case SWARM_STATE_ENERGY_DROPPING: return "ENERGY_DROPPING";
        case SWARM_STATE_PRE_SWARM: return "PRE_SWARM";
        case SWARM_STATE_SWARM_IMMINENT: return "SWARM_IMMINENT";
        default: return "UNKNOWN";
    }
}

uint16_t SwarmDetection_CalculateMinutesToSwarm(float energyDropPercent, 
                                                  float dropDurationMinutes,
                                                  bool vibrationAbnormal) {
    if (energyDropPercent <= 0.0f) {
        return SWARM_BASE_MINUTES_TO_SWARM;
    }
    
    float minutes = (float)SWARM_BASE_MINUTES_TO_SWARM;
    
    float dropFactor = energyDropPercent * 100.0f * SWARM_DROP_WEIGHT_PER_PERCENT;
    minutes -= dropFactor;
    
    float durationFactor = dropDurationMinutes * SWARM_DURATION_WEIGHT_PER_MINUTE;
    minutes -= durationFactor;
    
    if (vibrationAbnormal) {
        minutes -= (float)SWARM_VIBRATION_PENALTY_MINUTES;
    }
    
    if (g_swarmDetection.state == SWARM_STATE_PRE_SWARM) {
        minutes *= 0.7f;
    }
    
    if (g_swarmDetection.state == SWARM_STATE_SWARM_IMMINENT) {
        minutes = (float)SWARM_MIN_MINUTES_TO_SWARM + 5.0f;
    }
    
    if (minutes < (float)SWARM_MIN_MINUTES_TO_SWARM) {
        minutes = (float)SWARM_MIN_MINUTES_TO_SWARM;
    }
    
    DEBUG_PRINTF("Calculate minutes: drop=%.1f%%, duration=%.1fmin, vib=%s -> %.1f min\n",
                 energyDropPercent * 100.0f,
                 dropDurationMinutes,
                 vibrationAbnormal ? "YES" : "NO",
                 minutes);
    
    return (uint16_t)minutes;
}

uint16_t SwarmDetection_GetMinutesToSwarm(void) {
    float energyDropPercent = g_swarmDetection.energyDropPercent;
    float dropDurationMinutes = (float)SwarmDetection_GetDropDuration() / 60000.0f;
    bool vibrationAbnormal = g_swarmDetection.vibrationAbnormal;
    
    return SwarmDetection_CalculateMinutesToSwarm(
        energyDropPercent,
        dropDurationMinutes,
        vibrationAbnormal
    );
}

// ==================== 能量历史管理 (队尾存储30个5秒片段) ====================

void AudioEnergyHistory_Init(void) {
    memset(g_audioEnergyHistory, 0, sizeof(g_audioEnergyHistory));
    g_audioEnergyHistoryIndex = 0;
    g_audioEnergyHistoryCount = 0;
    
    DEBUG_PRINTLN("Audio energy history initialized (queue-tail storage)");
}

void AudioEnergyHistory_Add(float energy) {
    g_audioEnergyHistory[g_audioEnergyHistoryIndex].energy = energy;
    g_audioEnergyHistory[g_audioEnergyHistoryIndex].timestamp = millis();
    g_audioEnergyHistory[g_audioEnergyHistoryIndex].segmentIndex = g_audioEnergyHistoryIndex;
    g_audioEnergyHistory[g_audioEnergyHistoryIndex].isProcessed = false;
    
    g_audioEnergyHistoryIndex = (g_audioEnergyHistoryIndex + 1) % AUDIO_ENERGY_HISTORY_SIZE;
    
    if (g_audioEnergyHistoryCount < AUDIO_ENERGY_HISTORY_SIZE) {
        g_audioEnergyHistoryCount++;
    }
}

float AudioEnergyHistory_GetAverage(uint8_t windowSize) {
    if (g_audioEnergyHistoryCount == 0) return 0.0f;
    
    if (windowSize > g_audioEnergyHistoryCount) {
        windowSize = g_audioEnergyHistoryCount;
    }
    
    float sum = 0.0f;
    uint8_t count = 0;
    
    for (uint8_t i = 0; i < windowSize; i++) {
        int16_t actualIndex = (g_audioEnergyHistoryIndex - 1 - i + AUDIO_ENERGY_HISTORY_SIZE) 
                                % AUDIO_ENERGY_HISTORY_SIZE;
        
        if (g_audioEnergyHistory[actualIndex].timestamp > 0) {
            sum += g_audioEnergyHistory[actualIndex].energy;
            count++;
        }
    }
    
    if (count == 0) return 0.0f;
    return sum / (float)count;
}

float AudioEnergyHistory_GetBaseline(void) {
    if (g_audioEnergyHistoryCount < 5) {
        if (g_swarmDetection.baselineEnergy > 0) {
            return g_swarmDetection.baselineEnergy;
        }
        return 0.0f;
    }
    
    return AudioEnergyHistory_GetAverage(10);
}

bool AudioEnergyHistory_GetSegment(uint8_t index, AudioEnergySegment_t* segment) {
    if (segment == NULL) return false;
    if (index >= g_audioEnergyHistoryCount) return false;
    
    int16_t actualIndex = (g_audioEnergyHistoryIndex - 1 - index + AUDIO_ENERGY_HISTORY_SIZE) 
                            % AUDIO_ENERGY_HISTORY_SIZE;
    
    memcpy(segment, &g_audioEnergyHistory[actualIndex], sizeof(AudioEnergySegment_t));
    return true;
}

uint8_t AudioEnergyHistory_GetCount(void) {
    return g_audioEnergyHistoryCount;
}

// ==================== 扩展音频历史与连续下降检测 ====================

void ExtendedAudioHistory_Init(void) {
    memset(g_extendedAudioHistory, 0, sizeof(g_extendedAudioHistory));
    g_extendedAudioIndex = 0;
    g_extendedAudioCount = 0;
    
    DEBUG_PRINTLN("Extended audio history initialized for continuous drop detection");
}

void ExtendedAudioHistory_Add(float energy) {
    float baseline = AudioEnergyHistory_GetBaseline();
    
    g_extendedAudioHistory[g_extendedAudioIndex].energy = energy;
    g_extendedAudioHistory[g_extendedAudioIndex].timestamp = millis();
    
    if (baseline > 0) {
        float dropPercent = (baseline - energy) / baseline;
        g_extendedAudioHistory[g_extendedAudioIndex].isDrop = (dropPercent >= SWARM_ENERGY_DROP_THRESHOLD);
    } else {
        g_extendedAudioHistory[g_extendedAudioIndex].isDrop = false;
    }
    
    g_extendedAudioIndex = (g_extendedAudioIndex + 1) % EXTENDED_AUDIO_HISTORY_SIZE;
    
    if (g_extendedAudioCount < EXTENDED_AUDIO_HISTORY_SIZE) {
        g_extendedAudioCount++;
    }
    
    DEBUG_PRINTF("Extended history added: energy=%.4f, isDrop=%s, index=%d\n",
                 energy,
                 g_extendedAudioHistory[(g_extendedAudioIndex - 1 + EXTENDED_AUDIO_HISTORY_SIZE) % EXTENDED_AUDIO_HISTORY_SIZE].isDrop ? "YES" : "NO",
                 g_extendedAudioIndex);
}

bool ExtendedAudioHistory_CheckContinuousDrop(uint16_t minConsecutive, float dropThreshold) {
    if (g_extendedAudioCount < minConsecutive) {
        return false;
    }
    
    uint16_t currentStreak = 0;
    float baseline = AudioEnergyHistory_GetBaseline();
    
    if (baseline == 0) {
        return false;
    }
    
    for (int16_t i = 0; i < g_extendedAudioCount; i++) {
        int16_t actualIndex = (g_extendedAudioIndex - 1 - i + EXTENDED_AUDIO_HISTORY_SIZE) 
                                % EXTENDED_AUDIO_HISTORY_SIZE;
        
        float energy = g_extendedAudioHistory[actualIndex].energy;
        float dropPercent = (baseline - energy) / baseline;
        
        if (dropPercent >= dropThreshold) {
            currentStreak++;
            if (currentStreak >= minConsecutive) {
                return true;
            }
        } else {
            currentStreak = 0;
        }
    }
    
    return false;
}

uint16_t ExtendedAudioHistory_GetMaxConsecutiveDrop(float dropThreshold) {
    if (g_extendedAudioCount == 0) {
        return 0;
    }
    
    uint16_t maxStreak = 0;
    uint16_t currentStreak = 0;
    float baseline = AudioEnergyHistory_GetBaseline();
    
    if (baseline == 0) {
        return 0;
    }
    
    for (int16_t i = 0; i < g_extendedAudioCount; i++) {
        int16_t actualIndex = (g_extendedAudioIndex - 1 - i + EXTENDED_AUDIO_HISTORY_SIZE) 
                                % EXTENDED_AUDIO_HISTORY_SIZE;
        
        float energy = g_extendedAudioHistory[actualIndex].energy;
        float dropPercent = (baseline - energy) / baseline;
        
        if (dropPercent >= dropThreshold) {
            currentStreak++;
            if (currentStreak > maxStreak) {
                maxStreak = currentStreak;
            }
        } else {
            currentStreak = 0;
        }
    }
    
    return maxStreak;
}

uint32_t ExtendedAudioHistory_GetTotalDropDuration(void) {
    uint16_t maxStreak = ExtendedAudioHistory_GetMaxConsecutiveDrop(SWARM_ENERGY_DROP_THRESHOLD);
    
    return maxStreak * AUDIO_SEGMENT_DURATION_MS;
}

float ExtendedAudioHistory_GetDropPercent(void) {
    if (g_extendedAudioCount == 0) {
        return 0.0f;
    }
    
    float baseline = AudioEnergyHistory_GetBaseline();
    if (baseline == 0) {
        return 0.0f;
    }
    
    int16_t latestIndex = (g_extendedAudioIndex - 1 + EXTENDED_AUDIO_HISTORY_SIZE) 
                            % EXTENDED_AUDIO_HISTORY_SIZE;
    
    float currentEnergy = g_extendedAudioHistory[latestIndex].energy;
    float dropPercent = (baseline - currentEnergy) / baseline;
    
    if (dropPercent < 0) dropPercent = 0;
    if (dropPercent > 1) dropPercent = 1;
    
    return dropPercent;
}

// ==================== 结果获取 ====================

const MIC_FFT_Result_t* MicFFT_GetResult(void) {
    return &g_micFFTResult;
}

float MicFFT_GetDominantFrequency(void) {
    return g_micFFTResult.dominantFrequency;
}

float MicFFT_GetTotalEnergy(void) {
    return g_micFFTResult.totalEnergy;
}

float MicFFT_GetSwarmRiskScore(void) {
    float score = 0.0f;
    
    float dropPercent = SwarmDetection_GetEnergyDropPercent();
    if (dropPercent > 0) {
        score += dropPercent * 50.0f;
    }
    
    uint32_t dropDuration = SwarmDetection_GetDropDuration();
    if (dropDuration > 0) {
        float durationScore = (float)dropDuration / (float)SWARM_DROP_DURATION_MIN * 30.0f;
        if (durationScore > 30.0f) durationScore = 30.0f;
        score += durationScore;
    }
    
    if (g_swarmDetection.vibrationAbnormal) {
        score += 20.0f;
    }
    
    if (score > 0) {
        DEBUG_PRINTF("Swarm risk score: %.1f/100 (drop:%.1f%%, duration:%us, vib:%s)\n",
                     score,
                     dropPercent * 100,
                     dropDuration / 1000,
                     g_swarmDetection.vibrationAbnormal ? "YES" : "NO");
    }
    
    if (score > 100.0f) score = 100.0f;
    return score;
}

void MicFFT_DebugPrintResult(void) {
    DEBUG_PRINTLN("\n=== Microphone FFT Result ===");
    DEBUG_PRINTF("Dominant Frequency: %.2f Hz\n", g_micFFTResult.dominantFrequency);
    DEBUG_PRINTF("Dominant Magnitude: %.4f\n", g_micFFTResult.dominantMagnitude);
    DEBUG_PRINTF("Total Energy: %.4f\n", g_micFFTResult.totalEnergy);
    DEBUG_PRINTF("Average Magnitude: %.4f\n", g_micFFTResult.averageMagnitude);
    DEBUG_PRINTF("Spectral Centroid: %.2f Hz\n", g_micFFTResult.spectralCentroid);
    DEBUG_PRINTF("Spectral Variance: %.4f\n", g_micFFTResult.spectralVariance);
    DEBUG_PRINTF("Spectral Entropy: %.4f\n", g_micFFTResult.spectralEntropy);
    DEBUG_PRINTF("Swarm Band Energy: %.4f\n", g_micFFTResult.swarmBandEnergy);
    DEBUG_PRINTF("Swarm Band Ratio: %.4f\n", g_micFFTResult.swarmBandRatio);
    
    DEBUG_PRINTF("\nSwarm Detection Status:\n");
    DEBUG_PRINTF("  State: %s\n", SwarmDetection_GetStateString());
    DEBUG_PRINTF("  Baseline Energy: %.4f\n", g_swarmDetection.baselineEnergy);
    DEBUG_PRINTF("  Current Energy: %.4f\n", g_swarmDetection.currentEnergy);
    DEBUG_PRINTF("  Energy Drop: %.1f%%\n", g_swarmDetection.energyDropPercent * 100);
    DEBUG_PRINTF("  Drop Duration: %lu ms\n", g_swarmDetection.dropDuration);
    DEBUG_PRINTF("  Vibration Abnormal: %s\n", g_swarmDetection.vibrationAbnormal ? "YES" : "NO");
    DEBUG_PRINTF("  Alert Level: %d\n", g_swarmDetection.alertLevel);
    DEBUG_PRINTF("  Risk Score: %.1f\n", MicFFT_GetSwarmRiskScore());
    
    DEBUG_PRINTF("\nFirst 20 frequency bins (swarm band: %.0f-%.0f Hz):\n",
                 SWARM_BAND_MIN_FREQ, SWARM_BAND_MAX_FREQ);
    for (uint8_t i = 0; i < 20 && i < MIC_FFT_BIN_COUNT; i++) {
        float freq = g_micFFTResult.bins[i].frequency;
        bool inSwarmBand = (freq >= SWARM_BAND_MIN_FREQ && freq <= SWARM_BAND_MAX_FREQ);
        DEBUG_PRINTF("  [%d] %.1f Hz: %.4f %s\n",
                     i, freq, g_micFFTResult.bins[i].magnitude,
                     inSwarmBand ? "<-- SWARM BAND" : "");
    }
}
