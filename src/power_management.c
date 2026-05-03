#include "power_management.h"
#include "config.h"
#include "data_acquisition.h"
#include <Arduino.h>
#include <string.h>

// ==================== 全局状态变量 ====================

PowerState_t g_powerState = POWER_STATE_NORMAL;
SleepMode_t g_currentSleepMode = SLEEP_MODE_NONE;
WakeupSource_t g_lastWakeupSource = WAKEUP_SOURCE_FIRST_BOOT;
BatteryInfo_t g_batteryInfo;
SolarInfo_t g_solarInfo;

static bool g_wakeupTimerEnabled = false;
static uint32_t g_wakeupTimerSeconds = 0;
static bool g_chargingActive = false;
static float g_lastTemperature = 25.0f;

// ==================== 电源管理初始化 ====================

bool PowerManagement_Init(void) {
    DEBUG_PRINTLN("Initializing power management...");
    
    // 初始化电池管理
    Battery_Init();
    
    // 初始化太阳能管理
    Solar_Init();
    
    // 检测唤醒源
    g_lastWakeupSource = PowerManagement_DetectWakeupSource();
    
    // 更新RTC数据中的唤醒原因
    g_rtcUserData.wakeupReason = (uint8_t)g_lastWakeupSource;
    g_rtcUserData.bootCount++;
    
    // 初始化电源状态
    PowerManagement_SetState(POWER_STATE_NORMAL);
    
    DEBUG_PRINTF("Wakeup source: %s\n", 
                 PowerManagement_GetWakeupSourceString(g_lastWakeupSource));
    DEBUG_PRINTLN("Power management initialized");
    
    return true;
}

void PowerManagement_Deinit(void) {
    DEBUG_PRINTLN("Deinitializing power management...");
    
    // 禁用充电
    Charging_Stop();
    
    // 禁用外部中断
    PowerManagement_DisableExternalWakeup(WAKEUP_INTERRUPT_PIN);
    
    DEBUG_PRINTLN("Power management deinitialized");
}

void PowerManagement_Update(void) {
    // 更新电池状态
    Battery_Update();
    
    // 更新太阳能状态
    Solar_Update();
    
    // 检查电池状态并更新电源状态
    if (Battery_IsCritical()) {
        if (g_powerState != POWER_STATE_CRITICAL) {
            PowerManagement_SetState(POWER_STATE_CRITICAL);
            DEBUG_PRINTLN("Battery critical - entering emergency state");
        }
    } else if (Battery_IsLow()) {
        if (g_powerState != POWER_STATE_LOW_BATTERY) {
            PowerManagement_SetState(POWER_STATE_LOW_BATTERY);
            DEBUG_PRINTLN("Battery low - reducing power consumption");
        }
    } else if (Charging_IsActive()) {
        if (g_powerState != POWER_STATE_CHARGING) {
            PowerManagement_SetState(POWER_STATE_CHARGING);
        }
    } else {
        if (g_powerState == POWER_STATE_LOW_BATTERY || 
            g_powerState == POWER_STATE_CRITICAL) {
            PowerManagement_SetState(POWER_STATE_NORMAL);
            DEBUG_PRINTLN("Battery recovered - returning to normal state");
        }
    }
}

// ==================== 睡眠模式控制 ====================

void PowerManagement_EnterDeepSleep(uint32_t seconds) {
    DEBUG_PRINTF("Entering deep sleep for %lu seconds...\n", seconds);
    
    g_currentSleepMode = SLEEP_MODE_DEEP;
    PowerManagement_SetState(POWER_STATE_SLEEP);
    
    // 保存关键数据到RTC
    RTCData_Save();
    
    // 关闭传感器
    SensorManager_PowerOff();
    
    // 关闭网络
    Network_Shutdown();
    
    // 配置定时器唤醒
    if (seconds > 0) {
        PowerManagement_SetWakeupTimer(seconds);
    }
    
    // 实际项目中使用ESP.deepSleep()
    // ESP.deepSleep(seconds * 1000000ULL, WAKE_RF_DEFAULT);
    
    DEBUG_PRINTLN("Deep sleep configured (simulation)");
}

void PowerManagement_EnterLightSleep(uint32_t milliseconds) {
    DEBUG_PRINTF("Entering light sleep for %lu ms...\n", milliseconds);
    
    g_currentSleepMode = SLEEP_MODE_LIGHT;
    
    // 实际项目中使用ESP.deepSleep()的轻度睡眠模式
    // 或者使用WiFi.forceSleepBegin()
    
    delay(milliseconds);
    
    g_currentSleepMode = SLEEP_MODE_NONE;
    DEBUG_PRINTLN("Light sleep complete");
}

void PowerManagement_EnterModemSleep(void) {
    DEBUG_PRINTLN("Entering modem sleep...");
    
    g_currentSleepMode = SLEEP_MODE_MODEM;
    Network_EnableModemSleep();
    
    DEBUG_PRINTLN("Modem sleep active");
}

void PowerManagement_WakeFromSleep(void) {
    DEBUG_PRINTLN("Waking from sleep...");
    
    if (g_currentSleepMode == SLEEP_MODE_MODEM) {
        Network_DisableModemSleep();
    }
    
    g_currentSleepMode = SLEEP_MODE_NONE;
    PowerManagement_SetState(POWER_STATE_NORMAL);
    
    DEBUG_PRINTLN("Wakeup complete");
}

SleepMode_t PowerManagement_GetCurrentSleepMode(void) {
    return g_currentSleepMode;
}

// ==================== 定时器唤醒配置 ====================

void PowerManagement_SetWakeupTimer(uint32_t seconds) {
    if (seconds == 0) {
        PowerManagement_DisableWakeupTimer();
        return;
    }
    
    // 限制最大睡眠时间
    if (seconds > DEEP_SLEEP_MAX_SECONDS) {
        seconds = DEEP_SLEEP_MAX_SECONDS;
    }
    
    g_wakeupTimerSeconds = seconds;
    g_wakeupTimerEnabled = true;
    
    DEBUG_PRINTF("Wakeup timer set: %lu seconds\n", seconds);
    
    // 实际项目中:
    // ESP.deepSleep(seconds * 1000000ULL);
}

void PowerManagement_DisableWakeupTimer(void) {
    g_wakeupTimerEnabled = false;
    g_wakeupTimerSeconds = 0;
    DEBUG_PRINTLN("Wakeup timer disabled");
}

bool PowerManagement_IsWakeupTimerEnabled(void) {
    return g_wakeupTimerEnabled;
}

// ==================== 外部中断唤醒配置 ====================

bool PowerManagement_EnableExternalWakeup(uint8_t pin, uint8_t mode) {
    DEBUG_PRINTF("Enabling external wakeup on pin %d, mode: %d\n", pin, mode);
    
    // 配置引脚为输入
    pinMode(pin, INPUT_PULLUP);
    
    // 实际项目中配置外部中断
    // attachInterrupt(digitalPinToInterrupt(pin), ISR, mode);
    
    DEBUG_PRINTLN("External wakeup enabled");
    return true;
}

void PowerManagement_DisableExternalWakeup(uint8_t pin) {
    DEBUG_PRINTF("Disabling external wakeup on pin %d\n", pin);
    
    // 实际项目中:
    // detachInterrupt(digitalPinToInterrupt(pin));
    
    DEBUG_PRINTLN("External wakeup disabled");
}

bool PowerManagement_IsExternalWakeupEnabled(uint8_t pin) {
    // 简化实现
    return (pin == WAKEUP_INTERRUPT_PIN);
}

// ==================== 电池管理 ====================

bool Battery_Init(void) {
    DEBUG_PRINTLN("Initializing battery management...");
    
    memset(&g_batteryInfo, 0, sizeof(BatteryInfo_t));
    g_batteryInfo.voltage = BATTERY_NORMAL_VOLTAGE;
    g_batteryInfo.percentage = 100.0f;
    g_batteryInfo.isLow = false;
    g_batteryInfo.isCritical = false;
    g_batteryInfo.isCharging = false;
    
    // 配置ADC引脚
    pinMode(BATTERY_ADC_PIN, INPUT);
    
    DEBUG_PRINTLN("Battery management initialized");
    return true;
}

void Battery_Update(void) {
    unsigned long currentTime = millis();
    
    // 按间隔采样
    if (currentTime - g_batteryInfo.lastSampleTime < BATTERY_SAMPLE_INTERVAL_MS) {
        return;
    }
    
    g_batteryInfo.voltage = Battery_ReadVoltage();
    g_batteryInfo.percentage = Battery_GetPercentage();
    g_batteryInfo.lastSampleTime = currentTime;
    
    // 检查电池状态
    g_batteryInfo.isLow = (g_batteryInfo.voltage <= BATTERY_LOW_THRESHOLD_VOLTAGE);
    g_batteryInfo.isCritical = (g_batteryInfo.voltage <= BATTERY_CRITICAL_THRESHOLD);
    
    DEBUG_PRINTF("Battery: %.2fV (%.1f%%), Low:%s, Critical:%s\n",
                 g_batteryInfo.voltage, g_batteryInfo.percentage,
                 g_batteryInfo.isLow ? "YES" : "NO",
                 g_batteryInfo.isCritical ? "YES" : "NO");
}

float Battery_ReadVoltage(void) {
    // 读取ADC值
    int adcValue = analogRead(BATTERY_ADC_PIN);
    
    // 计算实际电压 (考虑分压电阻)
    float voltage = (float)adcValue * ADC_VOLTAGE_REFERENCE / ADC_RESOLUTION;
    voltage *= VOLTAGE_DIVIDER_RATIO;
    
    // 限制电压范围
    voltage = ClampFloat(voltage, 0.0f, 5.0f);
    
    return voltage;
}

float Battery_GetPercentage(void) {
    float voltage = g_batteryInfo.voltage;
    
    // 简化的电量估算 (基于锂电池电压曲线)
    float percentage = 0.0f;
    
    if (voltage >= BATTERY_MAX_VOLTAGE) {
        percentage = 100.0f;
    } else if (voltage >= 4.0f) {
        percentage = 90.0f + (voltage - 4.0f) * 50.0f;  // 4.0-4.2V: 90-100%
    } else if (voltage >= 3.6f) {
        percentage = 30.0f + (voltage - 3.6f) * 150.0f;  // 3.6-4.0V: 30-90%
    } else if (voltage >= 3.4f) {
        percentage = 10.0f + (voltage - 3.4f) * 100.0f;  // 3.4-3.6V: 10-30%
    } else if (voltage >= BATTERY_CRITICAL_THRESHOLD) {
        percentage = (voltage - BATTERY_CRITICAL_THRESHOLD) * 20.0f;  // 3.0-3.4V: 0-10%
    } else {
        percentage = 0.0f;
    }
    
    return ClampFloat(percentage, 0.0f, 100.0f);
}

bool Battery_IsLow(void) {
    return g_batteryInfo.isLow;
}

bool Battery_IsCritical(void) {
    return g_batteryInfo.isCritical;
}

bool Battery_IsCharging(void) {
    return g_batteryInfo.isCharging;
}

const BatteryInfo_t* Battery_GetInfo(void) {
    return &g_batteryInfo;
}

// ==================== 太阳能管理 ====================

bool Solar_Init(void) {
    DEBUG_PRINTLN("Initializing solar management...");
    
    memset(&g_solarInfo, 0, sizeof(SolarInfo_t));
    g_solarInfo.isAvailable = false;
    g_solarInfo.isChargingEnabled = false;
    
    // 配置太阳能电压检测引脚
    pinMode(SOLAR_ADC_PIN, INPUT);
    
    // 配置充电控制引脚
    pinMode(CHARGE_ENABLE_PIN, OUTPUT);
    digitalWrite(CHARGE_ENABLE_PIN, LOW);
    
    DEBUG_PRINTLN("Solar management initialized");
    return true;
}

void Solar_Update(void) {
    unsigned long currentTime = millis();
    
    // 按间隔采样
    if (currentTime - g_solarInfo.lastSampleTime < BATTERY_SAMPLE_INTERVAL_MS) {
        return;
    }
    
    g_solarInfo.voltage = Solar_ReadVoltage();
    g_solarInfo.lastSampleTime = currentTime;
    
    // 检查太阳能是否可用
    g_solarInfo.isAvailable = (g_solarInfo.voltage >= SOLAR_CHARGING_VOLTAGE_MIN);
    
    DEBUG_PRINTF("Solar: %.2fV, Available:%s, Charging:%s\n",
                 g_solarInfo.voltage,
                 g_solarInfo.isAvailable ? "YES" : "NO",
                 g_solarInfo.isChargingEnabled ? "YES" : "NO");
}

float Solar_ReadVoltage(void) {
    // 读取ADC值
    int adcValue = analogRead(SOLAR_ADC_PIN);
    
    // 计算实际电压
    float voltage = (float)adcValue * ADC_VOLTAGE_REFERENCE / ADC_RESOLUTION;
    voltage *= VOLTAGE_DIVIDER_RATIO;
    
    return voltage;
}

bool Solar_IsAvailable(void) {
    return g_solarInfo.isAvailable;
}

void Solar_EnableCharging(bool enable) {
    if (enable == g_solarInfo.isChargingEnabled) {
        return;
    }
    
    if (enable) {
        // 检查是否可以开始充电
        if (Charging_CanStart()) {
            digitalWrite(CHARGE_ENABLE_PIN, HIGH);
            g_solarInfo.isChargingEnabled = true;
            g_batteryInfo.isCharging = true;
            DEBUG_PRINTLN("Charging enabled");
        }
    } else {
        digitalWrite(CHARGE_ENABLE_PIN, LOW);
        g_solarInfo.isChargingEnabled = false;
        g_batteryInfo.isCharging = false;
        DEBUG_PRINTLN("Charging disabled");
    }
}

bool Solar_IsChargingEnabled(void) {
    return g_solarInfo.isChargingEnabled;
}

const SolarInfo_t* Solar_GetInfo(void) {
    return &g_solarInfo;
}

// ==================== 充电控制 ====================

bool Charging_CanStart(void) {
    // 检查太阳能是否可用
    if (!Solar_IsAvailable()) {
        DEBUG_PRINTLN("Cannot charge: solar not available");
        return false;
    }
    
    // 检查电池是否充满
    if (g_batteryInfo.voltage >= BATTERY_MAX_VOLTAGE) {
        DEBUG_PRINTLN("Cannot charge: battery full");
        return false;
    }
    
    // 检查温度范围
    if (g_lastTemperature < CHARGE_TEMPERATURE_MIN || 
        g_lastTemperature > CHARGE_TEMPERATURE_MAX) {
        DEBUG_PRINTF("Cannot charge: temperature out of range (%.1fC)\n", 
                     g_lastTemperature);
        return false;
    }
    
    return true;
}

void Charging_Start(void) {
    Solar_EnableCharging(true);
    g_chargingActive = true;
}

void Charging_Stop(void) {
    Solar_EnableCharging(false);
    g_chargingActive = false;
}

bool Charging_IsActive(void) {
    return g_chargingActive && g_solarInfo.isChargingEnabled;
}

void Charging_UpdateTemperatureCheck(float temperature) {
    g_lastTemperature = temperature;
    
    // 如果正在充电但温度超出范围，停止充电
    if (Charging_IsActive()) {
        if (temperature < CHARGE_TEMPERATURE_MIN || 
            temperature > CHARGE_TEMPERATURE_MAX) {
            DEBUG_PRINTF("Temperature out of range (%.1fC), stopping charging\n", temperature);
            Charging_Stop();
        }
    } 
    // 如果未充电但温度在范围内且太阳能可用，尝试开始充电
    else if (Solar_IsAvailable()) {
        if (temperature >= CHARGE_TEMPERATURE_MIN && 
            temperature <= CHARGE_TEMPERATURE_MAX) {
            if (g_batteryInfo.voltage < BATTERY_MAX_VOLTAGE) {
                DEBUG_PRINTF("Temperature OK (%.1fC), can start charging\n", temperature);
            }
        }
    }
}

// ==================== 唤醒源检测 ====================

WakeupSource_t PowerManagement_DetectWakeupSource(void) {
    // 实际项目中使用ESP.getResetReason()
    // 这里使用简化的检测逻辑
    
    if (g_rtcUserData.bootCount == 0) {
        return WAKEUP_SOURCE_FIRST_BOOT;
    }
    
    // 检查RTC数据中的唤醒原因
    switch (g_rtcUserData.wakeupReason) {
        case WAKEUP_REASON_TIMER:
            return WAKEUP_SOURCE_TIMER;
        case WAKEUP_REASON_INTERRUPT:
            return WAKEUP_SOURCE_EXTERNAL;
        default:
            return WAKEUP_SOURCE_SOFTWARE;
    }
}

const char* PowerManagement_GetWakeupSourceString(WakeupSource_t source) {
    switch (source) {
        case WAKEUP_SOURCE_UNKNOWN: return "UNKNOWN";
        case WAKEUP_SOURCE_TIMER: return "TIMER";
        case WAKEUP_SOURCE_EXTERNAL: return "EXTERNAL";
        case WAKEUP_SOURCE_FIRST_BOOT: return "FIRST_BOOT";
        case WAKEUP_SOURCE_SOFTWARE: return "SOFTWARE";
        default: return "UNKNOWN";
    }
}

// ==================== 电源状态管理 ====================

PowerState_t PowerManagement_GetState(void) {
    return g_powerState;
}

const char* PowerManagement_GetStateString(void) {
    switch (g_powerState) {
        case POWER_STATE_NORMAL: return "NORMAL";
        case POWER_STATE_LOW_BATTERY: return "LOW_BATTERY";
        case POWER_STATE_CRITICAL: return "CRITICAL";
        case POWER_STATE_CHARGING: return "CHARGING";
        case POWER_STATE_SLEEP: return "SLEEP";
        default: return "UNKNOWN";
    }
}

void PowerManagement_SetState(PowerState_t newState) {
    if (g_powerState == newState) {
        return;
    }
    
    DEBUG_PRINTF("Power state changing: %s -> %s\n",
                 PowerManagement_GetStateString(),
                 PowerManagement_GetStateString());
    
    g_powerState = newState;
}

// ==================== 低功耗优化 ====================

void PowerOptimization_DisableUnusedPeripherals(void) {
    DEBUG_PRINTLN("Disabling unused peripherals for power saving...");
    
    // 关闭传感器电源
    SensorManager_PowerOff();
    
    // 进入Modem睡眠
    Network_EnableModemSleep();
    
    DEBUG_PRINTLN("Peripherals disabled");
}

void PowerOptimization_EnablePeripherals(void) {
    DEBUG_PRINTLN("Enabling peripherals...");
    
    // 退出Modem睡眠
    Network_DisableModemSleep();
    
    // 开启传感器电源
    SensorManager_PowerOn();
    
    DEBUG_PRINTLN("Peripherals enabled");
}

void PowerOptimization_SetClockSpeed(bool lowSpeed) {
    // ESP8266不支持动态时钟调整
    // 这里作为占位符
    DEBUG_PRINTF("Clock speed: %s\n", lowSpeed ? "LOW" : "NORMAL");
}

uint32_t PowerOptimization_CalculateOptimalSleepTime(void) {
    uint32_t sleepTime = WAKEUP_INTERVAL_MINUTES * 60;
    
    // 根据电池状态调整睡眠时间
    if (g_powerState == POWER_STATE_CRITICAL) {
        // 电池严重不足，延长睡眠时间
        sleepTime *= 4;  // 4倍时间
    } else if (g_powerState == POWER_STATE_LOW_BATTERY) {
        // 电池低，延长睡眠时间
        sleepTime *= 2;  // 2倍时间
    } else if (g_powerState == POWER_STATE_CHARGING) {
        // 充电中，可以缩短睡眠时间
        sleepTime /= 2;  // 一半时间
    }
    
    // 限制最大和最小睡眠时间
    if (sleepTime > DEEP_SLEEP_MAX_SECONDS) {
        sleepTime = DEEP_SLEEP_MAX_SECONDS;
    }
    if (sleepTime < 60) {  // 最少1分钟
        sleepTime = 60;
    }
    
    DEBUG_PRINTF("Optimal sleep time calculated: %lu seconds\n", sleepTime);
    return sleepTime;
}
