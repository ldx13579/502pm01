#ifndef POWER_MANAGEMENT_H
#define POWER_MANAGEMENT_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"

// ==================== 电源管理配置 ====================

#define BATTERY_SAMPLE_INTERVAL_MS    5000
#define BATTERY_LOW_THRESHOLD_VOLTAGE 3.3f
#define BATTERY_CRITICAL_THRESHOLD    3.0f
#define ADC_VOLTAGE_REFERENCE         3.3f
#define ADC_RESOLUTION                1024.0f
#define VOLTAGE_DIVIDER_RATIO         2.0f

// ==================== 睡眠模式定义 ====================

typedef enum {
    SLEEP_MODE_NONE = 0,
    SLEEP_MODE_LIGHT = 1,
    SLEEP_MODE_DEEP = 2,
    SLEEP_MODE_MODEM = 3
} SleepMode_t;

// ==================== 电源状态定义 ====================

typedef enum {
    POWER_STATE_NORMAL = 0,
    POWER_STATE_LOW_BATTERY = 1,
    POWER_STATE_CRITICAL = 2,
    POWER_STATE_CHARGING = 3,
    POWER_STATE_SLEEP = 4
} PowerState_t;

// ==================== 唤醒源定义 ====================

typedef enum {
    WAKEUP_SOURCE_UNKNOWN = 0,
    WAKEUP_SOURCE_TIMER = 1,
    WAKEUP_SOURCE_EXTERNAL = 2,
    WAKEUP_SOURCE_FIRST_BOOT = 3,
    WAKEUP_SOURCE_SOFTWARE = 4
} WakeupSource_t;

// ==================== 电池数据结构 ====================

typedef struct {
    float voltage;
    float percentage;
    float current;
    uint32_t lastSampleTime;
    bool isCharging;
    bool isLow;
    bool isCritical;
} BatteryInfo_t;

// ==================== 太阳能数据结构 ====================

typedef struct {
    float voltage;
    float current;
    uint32_t lastSampleTime;
    bool isAvailable;
    bool isChargingEnabled;
} SolarInfo_t;

// ==================== 全局状态 ====================

extern PowerState_t g_powerState;
extern SleepMode_t g_currentSleepMode;
extern WakeupSource_t g_lastWakeupSource;
extern BatteryInfo_t g_batteryInfo;
extern SolarInfo_t g_solarInfo;

// ==================== 电源管理初始化 ====================

bool PowerManagement_Init(void);
void PowerManagement_Deinit(void);
void PowerManagement_Update(void);

// ==================== 睡眠模式控制 ====================

void PowerManagement_EnterDeepSleep(uint32_t seconds);
void PowerManagement_EnterLightSleep(uint32_t milliseconds);
void PowerManagement_EnterModemSleep(void);
void PowerManagement_WakeFromSleep(void);
SleepMode_t PowerManagement_GetCurrentSleepMode(void);

// ==================== 定时器唤醒配置 ====================

void PowerManagement_SetWakeupTimer(uint32_t seconds);
void PowerManagement_DisableWakeupTimer(void);
bool PowerManagement_IsWakeupTimerEnabled(void);

// ==================== 外部中断唤醒配置 ====================

bool PowerManagement_EnableExternalWakeup(uint8_t pin, uint8_t mode);
void PowerManagement_DisableExternalWakeup(uint8_t pin);
bool PowerManagement_IsExternalWakeupEnabled(uint8_t pin);

// ==================== 电池管理 ====================

bool Battery_Init(void);
void Battery_Update(void);
float Battery_ReadVoltage(void);
float Battery_GetPercentage(void);
bool Battery_IsLow(void);
bool Battery_IsCritical(void);
bool Battery_IsCharging(void);
const BatteryInfo_t* Battery_GetInfo(void);

// ==================== 太阳能管理 ====================

bool Solar_Init(void);
void Solar_Update(void);
float Solar_ReadVoltage(void);
bool Solar_IsAvailable(void);
void Solar_EnableCharging(bool enable);
bool Solar_IsChargingEnabled(void);
const SolarInfo_t* Solar_GetInfo(void);

// ==================== 充电控制 ====================

bool Charging_CanStart(void);
void Charging_Start(void);
void Charging_Stop(void);
bool Charging_IsActive(void);
void Charging_UpdateTemperatureCheck(float temperature);

// ==================== 唤醒源检测 ====================

WakeupSource_t PowerManagement_DetectWakeupSource(void);
const char* PowerManagement_GetWakeupSourceString(WakeupSource_t source);

// ==================== 电源状态管理 ====================

PowerState_t PowerManagement_GetState(void);
const char* PowerManagement_GetStateString(void);
void PowerManagement_SetState(PowerState_t newState);

// ==================== 低功耗优化 ====================

void PowerOptimization_DisableUnusedPeripherals(void);
void PowerOptimization_EnablePeripherals(void);
void PowerOptimization_SetClockSpeed(bool lowSpeed);
uint32_t PowerOptimization_CalculateOptimalSleepTime(void);

#endif // POWER_MANAGEMENT_H
