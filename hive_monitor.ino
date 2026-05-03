/**
 * @file hive_monitor.ino
 * @brief 基于ESP8266的分布式蜂箱监测系统主程序
 * 
 * 功能特性:
 * - 多传感器数据采集 (温湿度、重量、振动)
 * - MQTT数据上传至云端
 * - 轻量级预测模型 (产蜜期预测、蜂群逃逸预警)
 * - 低功耗电源管理 (深度睡眠、外部中断唤醒)
 * - 太阳能补电支持
 * 
 * @version 1.0.0
 * @date 2026
 */

#include <Arduino.h>
#include "config.h"
#include "sensor_hal.h"
#include "data_acquisition.h"
#include "mqtt_comm.h"
#include "power_management.h"
#include "prediction_model.h"

// ==================== 系统状态枚举 ====================

typedef enum {
    SYS_STATE_INIT = 0,
    SYS_STATE_WAKEUP = 1,
    SYS_STATE_SENSOR_INIT = 2,
    SYS_STATE_SAMPLING = 3,
    SYS_STATE_PREDICTION = 4,
    SYS_STATE_NETWORK_CONNECT = 5,
    SYS_STATE_DATA_SEND = 6,
    SYS_STATE_PREPARE_SLEEP = 7,
    SYS_STATE_DEEP_SLEEP = 8,
    SYS_STATE_ERROR = 9
} SystemState_t;

// ==================== 全局变量 ====================

static SystemState_t g_systemState = SYS_STATE_INIT;
static unsigned long g_stateStartTime = 0;
static uint32_t g_wakeupCount = 0;
static bool g_alertPending = false;
static FullPrediction_t g_lastPrediction;
static SensorData_t g_lastSensorData;

// ==================== 前向声明 ====================

void System_HandleWakeup(void);
void System_RunSamplingCycle(void);
void System_RunPredictionCycle(void);
void System_ProcessNetwork(void);
void System_PrepareSleep(void);
void System_HandleError(const char* errorMsg);
void System_LogStatus(void);
bool System_CheckBatterySafe(void);
void System_ProcessSolarCharging(void);

// ==================== Arduino Setup ====================

void setup() {
    // 初始化串口调试
    #if DEBUG_ENABLED
    Serial.begin(DEBUG_SERIAL_BAUD);
    delay(1000);
    #endif
    
    DEBUG_PRINTLN("\n========================================");
    DEBUG_PRINTLN("  ESP8266 蜂箱监测系统");
    DEBUG_PRINTF("  固件版本: %s\n", FIRMWARE_VERSION);
    DEBUG_PRINTF("  设备ID: %s\n", DEVICE_ID);
    DEBUG_PRINTLN("========================================\n");
    
    // 初始化电源管理 (优先)
    PowerManagement_Init();
    
    // 检测唤醒源
    WakeupSource_t wakeupSource = PowerManagement_DetectWakeupSource();
    DEBUG_PRINTF("唤醒源: %s\n", PowerManagement_GetWakeupSourceString(wakeupSource));
    
    // 更新系统状态
    if (wakeupSource == WAKEUP_SOURCE_FIRST_BOOT) {
        g_systemState = SYS_STATE_INIT;
        g_wakeupCount = 0;
    } else {
        g_systemState = SYS_STATE_WAKEUP;
        g_wakeupCount++;
    }
    
    g_stateStartTime = millis();
    
    DEBUG_PRINTF("唤醒计数: %lu\n", g_wakeupCount);
}

// ==================== Arduino Loop ====================

void loop() {
    unsigned long currentTime = millis();
    
    // 状态机主循环
    switch (g_systemState) {
        case SYS_STATE_INIT:
            DEBUG_PRINTLN("\n=== 系统初始化 ===");
            
            // 初始化数据采集模块
            DataAcquisition_Init();
            
            // 初始化预测模型
            PredictionModel_Init();
            
            // 进入唤醒处理状态
            g_systemState = SYS_STATE_WAKEUP;
            g_stateStartTime = currentTime;
            break;
            
        case SYS_STATE_WAKEUP:
            DEBUG_PRINTLN("\n=== 唤醒处理 ===");
            
            // 处理唤醒逻辑
            System_HandleWakeup();
            
            // 检查电池状态
            if (!System_CheckBatterySafe()) {
                System_HandleError("电池电压过低");
                break;
            }
            
            // 进入传感器初始化状态
            g_systemState = SYS_STATE_SENSOR_INIT;
            g_stateStartTime = currentTime;
            break;
            
        case SYS_STATE_SENSOR_INIT:
            DEBUG_PRINTLN("\n=== 传感器初始化 ===");
            
            // 初始化传感器管理器
            if (!SensorManager_Init()) {
                DEBUG_PRINTLN("警告: 部分传感器初始化失败");
                // 继续执行，不要因部分传感器失败而停止
            }
            
            // 开始振动采样
            if (g_sensorManager.vibration != NULL && g_sensorManager.vibrationInitialized) {
                g_sensorManager.vibration->start_sample();
            }
            
            // 延时等待传感器稳定
            delay(500);
            
            // 进入采样状态
            g_systemState = SYS_STATE_SAMPLING;
            g_stateStartTime = currentTime;
            break;
            
        case SYS_STATE_SAMPLING:
            DEBUG_PRINTLN("\n=== 数据采样 ===");
            
            // 运行采样周期
            System_RunSamplingCycle();
            
            // 处理太阳能充电
            System_ProcessSolarCharging();
            
            // 记录状态
            System_LogStatus();
            
            // 进入预测状态
            g_systemState = SYS_STATE_PREDICTION;
            g_stateStartTime = currentTime;
            break;
            
        case SYS_STATE_PREDICTION:
            DEBUG_PRINTLN("\n=== 预测分析 ===");
            
            // 运行预测周期
            System_RunPredictionCycle();
            
            // 检查是否需要预警
            g_alertPending = PredictionModel_ShouldAlert(&g_lastPrediction);
            if (g_alertPending) {
                DEBUG_PRINTLN("警告: 检测到异常情况，需要发送预警!");
            }
            
            // 进入网络连接状态
            g_systemState = SYS_STATE_NETWORK_CONNECT;
            g_stateStartTime = currentTime;
            break;
            
        case SYS_STATE_NETWORK_CONNECT:
            DEBUG_PRINTLN("\n=== 网络连接 ===");
            
            // 检查是否需要网络连接
            // 如果电池低且无预警，跳过网络连接以节省电量
            PowerState_t powerState = PowerManagement_GetState();
            if (powerState == POWER_STATE_LOW_BATTERY && !g_alertPending) {
                DEBUG_PRINTLN("电池低且无预警，跳过网络连接");
                g_systemState = SYS_STATE_PREPARE_SLEEP;
                break;
            }
            
            // 初始化网络
            if (!Network_Initialize()) {
                DEBUG_PRINTLN("网络连接失败，将在下次唤醒时重试");
                // 即使网络失败，也要继续准备睡眠
            }
            
            // 进入数据发送状态
            g_systemState = SYS_STATE_DATA_SEND;
            g_stateStartTime = currentTime;
            break;
            
        case SYS_STATE_DATA_SEND:
            DEBUG_PRINTLN("\n=== 数据发送 ===");
            
            // 处理网络通信
            System_ProcessNetwork();
            
            // 进入睡眠准备状态
            g_systemState = SYS_STATE_PREPARE_SLEEP;
            g_stateStartTime = currentTime;
            break;
            
        case SYS_STATE_PREPARE_SLEEP:
            DEBUG_PRINTLN("\n=== 睡眠准备 ===");
            
            // 准备进入深度睡眠
            System_PrepareSleep();
            
            // 计算最优睡眠时间
            uint32_t sleepTime = PowerOptimization_CalculateOptimalSleepTime();
            
            // 进入深度睡眠状态
            g_systemState = SYS_STATE_DEEP_SLEEP;
            g_stateStartTime = currentTime;
            
            // 实际上进入深度睡眠
            DEBUG_PRINTF("即将进入深度睡眠，持续 %lu 秒...\n", sleepTime);
            delay(100);
            
            // 进入深度睡眠
            PowerManagement_EnterDeepSleep(sleepTime);
            
            // 注意: 深度睡眠后，CPU将复位，程序从setup()重新开始
            break;
            
        case SYS_STATE_DEEP_SLEEP:
            // 这个状态实际上不会在loop中执行
            // 只是作为状态机的一部分
            delay(1000);
            break;
            
        case SYS_STATE_ERROR:
            DEBUG_PRINTLN("\n=== 错误状态 ===");
            
            // 错误处理
            delay(5000);
            
            // 尝试恢复
            g_systemState = SYS_STATE_WAKEUP;
            break;
            
        default:
            DEBUG_PRINTLN("未知状态，重置为初始化");
            g_systemState = SYS_STATE_INIT;
            break;
    }
    
    // 状态超时保护
    unsigned long stateDuration = currentTime - g_stateStartTime;
    if (stateDuration > 60000) {  // 60秒超时
        DEBUG_PRINTF("状态超时 (持续 %lu ms)，重置\n", stateDuration);
        g_systemState = SYS_STATE_ERROR;
    }
    
    // 简短延时以避免CPU占用过高
    delay(10);
}

// ==================== 系统函数实现 ====================

void System_HandleWakeup(void) {
    // 加载RTC持久化数据
    RTCData_Load();
    
    // 更新启动计数
    g_rtcUserData.bootCount++;
    
    DEBUG_PRINTF("启动计数: %lu\n", g_rtcUserData.bootCount);
    DEBUG_PRINTF("上次重量: %.3f kg\n", g_rtcUserData.lastWeight);
}

void System_RunSamplingCycle(void) {
    // 启动振动采样
    if (g_sensorManager.vibration != NULL && g_sensorManager.vibrationInitialized) {
        DEBUG_PRINTLN("启动振动采样...");
        g_sensorManager.vibration->start_sample();
        
        // 采样持续时间
        delay(VIBRATION_ANALYSIS_DURATION_MS);
        
        // 停止采样
        g_sensorManager.vibration->stop_sample();
    }
    
    // 采集所有传感器数据
    SensorData_t sensorData;
    if (SensorManager_ReadAll(&sensorData)) {
        // 数据预处理
        SensorData_t processedData;
        DataAcquisition_FilterData(&sensorData, &processedData);
        
        // 保存最新数据
        memcpy(&g_lastSensorData, &processedData, sizeof(SensorData_t));
        
        // 添加到历史数据
        DataHistory_AddEntry(&processedData);
        
        // 保存到RTC数据
        g_rtcUserData.lastWeight = processedData.weight;
        g_rtcUserData.lastVibrationFreq = processedData.vibrationFrequency;
        g_rtcUserData.lastVibrationCount = processedData.vibrationCount;
        RTCData_Save();
        
        DEBUG_PRINTLN("数据采样完成");
    } else {
        DEBUG_PRINTLN("警告: 传感器读取失败");
    }
}

void System_RunPredictionCycle(void) {
    // 提取特征
    ModelFeatures_t features;
    if (PredictionModel_ExtractFeatures(&g_lastSensorData, &features)) {
        // 添加到特征窗口
        PredictionModel_AddToWindow(&features);
        
        // 运行完整预测
        if (PredictionModel_RunFullPrediction(&g_lastPrediction)) {
            DEBUG_PRINTLN("预测分析完成");
            DEBUG_PRINTF("预测结果: %s\n", 
                         PredictionModel_GetStatusString(&g_lastPrediction.result));
            DEBUG_PRINTF("置信度: %d%% (%s)\n", 
                         g_lastPrediction.confidence,
                         PredictionModel_GetConfidenceString(g_lastPrediction.confidence));
        } else {
            DEBUG_PRINTLN("预测数据不足，需要更多历史数据");
        }
    }
}

void System_ProcessNetwork(void) {
    // 检查网络连接
    if (!MQTT_IsConnected()) {
        DEBUG_PRINTLN("MQTT未连接，跳过数据发送");
        return;
    }
    
    // 1. 发送遥测数据
    DEBUG_PRINTLN("发送遥测数据...");
    if (MQTT_PublishTelemetry(&g_lastSensorData)) {
        DEBUG_PRINTLN("遥测数据发送成功");
    } else {
        DEBUG_PRINTLN("遥测数据发送失败");
    }
    
    // 2. 发送预测结果
    if (g_featureWindow.count >= 3) {
        DEBUG_PRINTLN("发送预测结果...");
        if (MQTT_PublishPrediction(&g_lastPrediction.result)) {
            DEBUG_PRINTLN("预测结果发送成功");
        }
    }
    
    // 3. 如果有预警，发送预警
    if (g_alertPending) {
        DEBUG_PRINTLN("发送预警消息...");
        const char* alertMsg = PredictionModel_GetAlertMessage(&g_lastPrediction);
        float severity = g_lastPrediction.result.escapeProbability;
        
        if (MQTT_PublishAlert("ESCAPE_RISK", alertMsg, severity)) {
            DEBUG_PRINTLN("预警消息发送成功");
            g_alertPending = false;  // 重置预警标志
        }
    }
    
    // 4. 发送状态更新
    DEBUG_PRINTLN("发送状态更新...");
    char statusDetails[128];
    snprintf(statusDetails, sizeof(statusDetails),
             "Wakeup: %lu, Power: %s, WiFi: %s",
             g_wakeupCount,
             PowerManagement_GetStateString(),
             WiFi_GetStatusString());
    
    MQTT_PublishStatus("ONLINE", statusDetails);
    
    // 延迟确保数据发送完成
    delay(500);
}

void System_PrepareSleep(void) {
    // 1. 关闭传感器
    DEBUG_PRINTLN("关闭传感器...");
    SensorManager_PowerOff();
    
    // 2. 关闭网络
    DEBUG_PRINTLN("关闭网络...");
    Network_Shutdown();
    
    // 3. 保存RTC数据
    DEBUG_PRINTLN("保存RTC数据...");
    g_rtcUserData.lastUpdateTime = millis();
    RTCData_Save();
    
    // 4. 禁用未使用的外设
    DEBUG_PRINTLN("禁用未使用外设...");
    PowerOptimization_DisableUnusedPeripherals();
    
    // 5. 配置外部中断唤醒
    DEBUG_PRINTLN("配置外部唤醒...");
    PowerManagement_EnableExternalWakeup(WAKEUP_INTERRUPT_PIN, RISING);
    
    DEBUG_PRINTLN("睡眠准备完成");
}

void System_HandleError(const char* errorMsg) {
    DEBUG_PRINTF("错误: %s\n", errorMsg);
    
    // 发送错误状态
    if (MQTT_IsConnected()) {
        MQTT_PublishStatus("ERROR", errorMsg);
    }
    
    // 根据错误类型决定下一步
    if (strcmp(errorMsg, "电池电压过低") == 0) {
        // 电池过低，立即进入睡眠
        DEBUG_PRINTLN("电池过低，立即进入睡眠...");
        g_systemState = SYS_STATE_PREPARE_SLEEP;
    } else {
        g_systemState = SYS_STATE_ERROR;
    }
}

void System_LogStatus(void) {
    DEBUG_PRINTLN("\n========== 系统状态 ==========");
    DEBUG_PRINTF("时间戳: %lu ms\n", millis());
    DEBUG_PRINTF("唤醒次数: %lu\n", g_wakeupCount);
    
    // 传感器数据
    DEBUG_PRINTLN("--- 传感器数据 ---");
    DEBUG_PRINTF("温度: %.2f C\n", g_lastSensorData.temperature);
    DEBUG_PRINTF("湿度: %.2f %%\n", g_lastSensorData.humidity);
    DEBUG_PRINTF("重量: %.3f kg\n", g_lastSensorData.weight);
    DEBUG_PRINTF("振动频率: %.2f Hz\n", g_lastSensorData.vibrationFrequency);
    DEBUG_PRINTF("振动计数: %u\n", g_lastSensorData.vibrationCount);
    
    // 电源状态
    DEBUG_PRINTLN("--- 电源状态 ---");
    DEBUG_PRINTF("电源状态: %s\n", PowerManagement_GetStateString());
    DEBUG_PRINTF("电池电压: %.2f V\n", g_batteryInfo.voltage);
    DEBUG_PRINTF("电池电量: %.1f %%\n", g_batteryInfo.percentage);
    DEBUG_PRINTF("太阳能电压: %.2f V\n", g_solarInfo.voltage);
    DEBUG_PRINTF("充电状态: %s\n", g_solarInfo.isChargingEnabled ? "开启" : "关闭");
    
    // 预测状态
    DEBUG_PRINTLN("--- 预测状态 ---");
    DEBUG_PRINTF("特征窗口大小: %d\n", g_featureWindow.count);
    DEBUG_PRINTF("逃逸风险: %s\n", g_lastPrediction.result.escapeRisk ? "是" : "否");
    DEBUG_PRINTF("逃逸概率: %.1f %%\n", g_lastPrediction.result.escapeProbability * 100);
    DEBUG_PRINTF("预计时间: %d 小时\n", g_lastPrediction.result.hoursToEscape);
    DEBUG_PRINTF("产蜜状态: %s\n", g_lastPrediction.result.honeyProduction ? "活跃" : "不活跃");
    DEBUG_PRINTF("产蜜速率: %.3f kg/天\n", g_lastPrediction.result.honeyProductionRate * 24.0f);
    
    DEBUG_PRINTLN("================================\n");
}

bool System_CheckBatterySafe(void) {
    // 更新电池状态
    PowerManagement_Update();
    
    // 检查电池状态
    if (Battery_IsCritical()) {
        DEBUG_PRINTLN("电池严重不足!");
        return false;
    }
    
    if (Battery_IsLow()) {
        DEBUG_PRINTLN("警告: 电池电量低");
        // 仍然可以继续，但需要减少活动
    }
    
    return true;
}

void System_ProcessSolarCharging(void) {
    // 更新太阳能状态
    Solar_Update();
    
    // 检查是否可以充电
    if (Solar_IsAvailable()) {
        // 检查温度
        Charging_UpdateTemperatureCheck(g_lastSensorData.temperature);
        
        // 如果电池未满，尝试充电
        if (g_batteryInfo.voltage < BATTERY_MAX_VOLTAGE) {
            if (!Charging_IsActive()) {
                DEBUG_PRINTLN("太阳能可用，开始充电...");
                Charging_Start();
            }
        } else {
            if (Charging_IsActive()) {
                DEBUG_PRINTLN("电池已满，停止充电");
                Charging_Stop();
            }
        }
    } else {
        if (Charging_IsActive()) {
            DEBUG_PRINTLN("太阳能不可用，停止充电");
            Charging_Stop();
        }
    }
}
