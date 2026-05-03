#ifndef MQTT_COMM_H
#define MQTT_COMM_H

#include <stdint.h>
#include <stdbool.h>
#include "config.h"
#include "data_acquisition.h"

// ==================== MQTT配置 ====================

#define MQTT_MAX_RECONNECT_ATTEMPTS   3
#define MQTT_RECONNECT_DELAY_MS        2000
#define MQTT_PUBLISH_TIMEOUT_MS        5000
#define MQTT_QOS_LEVEL                 1
#define MQTT_RETAIN_FLAG               false

// ==================== 连接状态定义 ====================

typedef enum {
    MQTT_STATE_DISCONNECTED = 0,
    MQTT_STATE_CONNECTING = 1,
    MQTT_STATE_CONNECTED = 2,
    MQTT_STATE_ERROR = 3
} MQTT_ConnectionState_t;

// ==================== WiFi状态定义 ====================

typedef enum {
    WIFI_STATE_DISCONNECTED = 0,
    WIFI_STATE_CONNECTING = 1,
    WIFI_STATE_CONNECTED = 2,
    WIFI_STATE_FAILED = 3
} WiFi_ConnectionState_t;

// ==================== 回调函数定义 ====================

typedef void (*MQTT_MessageCallback_t)(const char* topic, const char* payload, uint16_t length);
typedef void (*MQTT_ConnectionCallback_t)(bool connected);

// ==================== 全局状态 ====================

extern MQTT_ConnectionState_t g_mqttState;
extern WiFi_ConnectionState_t g_wifiState;
extern uint32_t g_messagesPublished;
extern uint32_t g_messagesFailed;

// ==================== WiFi管理函数 ====================

bool WiFi_Connect(void);
bool WiFi_Reconnect(void);
void WiFi_Disconnect(void);
bool WiFi_IsConnected(void);
int8_t WiFi_GetSignalStrength(void);
const char* WiFi_GetStatusString(void);

// ==================== MQTT管理函数 ====================

bool MQTT_Init(void);
void MQTT_Deinit(void);
bool MQTT_Connect(void);
bool MQTT_Reconnect(void);
void MQTT_Disconnect(void);
bool MQTT_IsConnected(void);
MQTT_ConnectionState_t MQTT_GetState(void);
const char* MQTT_GetStateString(void);

// ==================== MQTT发布函数 ====================

bool MQTT_PublishTelemetry(const SensorData_t *data);
bool MQTT_PublishAlert(const char* alertType, const char* message, float severity);
bool MQTT_PublishStatus(const char* status, const char* details);
bool MQTT_PublishPrediction(const PredictionResult_t *prediction);
bool MQTT_PublishRaw(const char* topic, const char* payload, bool retain);

// ==================== MQTT订阅函数 ====================

bool MQTT_SubscribeToCommands(void);
void MQTT_SetMessageCallback(MQTT_MessageCallback_t callback);
void MQTT_SetConnectionCallback(MQTT_ConnectionCallback_t callback);

// ==================== 命令处理函数 ====================

void MQTT_ProcessCommand(const char* command, const char* parameters);
void MQTT_HandleCommand_Config(const char* params);
void MQTT_HandleCommand_Reset(const char* params);
void MQTT_HandleCommand_Calibrate(const char* params);
void MQTT_HandleCommand_Sleep(const char* params);

// ==================== 网络管理函数 ====================

bool Network_Initialize(void);
void Network_Shutdown(void);
bool Network_CheckConnection(void);
bool Network_WaitForConnection(uint32_t timeoutMs);

// ==================== 低功耗网络模式 ====================

void Network_EnableModemSleep(void);
void Network_DisableModemSleep(void);
bool Network_IsModemSleepEnabled(void);

#endif // MQTT_COMM_H
