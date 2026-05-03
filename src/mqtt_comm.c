#include "mqtt_comm.h"
#include "config.h"
#include "data_acquisition.h"
#include <Arduino.h>
#include <string.h>

// ==================== 全局状态变量 ====================

MQTT_ConnectionState_t g_mqttState = MQTT_STATE_DISCONNECTED;
WiFi_ConnectionState_t g_wifiState = WIFI_STATE_DISCONNECTED;
uint32_t g_messagesPublished = 0;
uint32_t g_messagesFailed = 0;

static MQTT_MessageCallback_t g_messageCallback = NULL;
static MQTT_ConnectionCallback_t g_connectionCallback = NULL;
static bool g_modemSleepEnabled = false;

#define JSON_BUFFER_SIZE 512
static char g_jsonBuffer[JSON_BUFFER_SIZE];

// ==================== WiFi管理实现 ====================

bool WiFi_Connect(void) {
    DEBUG_PRINTLN("Connecting to WiFi...");
    DEBUG_PRINTF("SSID: %s\n", WIFI_SSID);
    
    g_wifiState = WIFI_STATE_CONNECTING;
    
    // 断开现有连接
    WiFi.disconnect(true);
    delay(100);
    
    // 开始连接
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    
    // 等待连接
    unsigned long startMillis = millis();
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        DEBUG_PRINT(".");
        
        if (millis() - startMillis > WIFI_TIMEOUT_MS) {
            DEBUG_PRINTLN("");
            DEBUG_PRINTLN("WiFi connection timeout");
            g_wifiState = WIFI_STATE_FAILED;
            return false;
        }
    }
    
    DEBUG_PRINTLN("");
    DEBUG_PRINTLN("WiFi connected!");
    DEBUG_PRINTF("IP address: %s\n", WiFi.localIP().toString().c_str());
    DEBUG_PRINTF("Signal strength: %d dBm\n", WiFi.RSSI());
    
    g_wifiState = WIFI_STATE_CONNECTED;
    return true;
}

bool WiFi_Reconnect(void) {
    DEBUG_PRINTLN("Attempting WiFi reconnection...");
    
    uint8_t attempts = 0;
    while (attempts < MQTT_MAX_RECONNECT_ATTEMPTS) {
        if (WiFi_Connect()) {
            return true;
        }
        attempts++;
        delay(MQTT_RECONNECT_DELAY_MS);
    }
    
    DEBUG_PRINTLN("WiFi reconnection failed");
    return false;
}

void WiFi_Disconnect(void) {
    DEBUG_PRINTLN("Disconnecting WiFi...");
    WiFi.disconnect(true);
    g_wifiState = WIFI_STATE_DISCONNECTED;
    DEBUG_PRINTLN("WiFi disconnected");
}

bool WiFi_IsConnected(void) {
    return (WiFi.status() == WL_CONNECTED);
}

int8_t WiFi_GetSignalStrength(void) {
    return WiFi.RSSI();
}

const char* WiFi_GetStatusString(void) {
    switch (g_wifiState) {
        case WIFI_STATE_DISCONNECTED: return "DISCONNECTED";
        case WIFI_STATE_CONNECTING: return "CONNECTING";
        case WIFI_STATE_CONNECTED: return "CONNECTED";
        case WIFI_STATE_FAILED: return "FAILED";
        default: return "UNKNOWN";
    }
}

// ==================== MQTT管理实现 ====================

// 注意: 实际实现需要使用PubSubClient库
// 这里提供框架实现

static bool MQTT_ConnectClient(void) {
    // 实际实现应使用PubSubClient::connect()
    // client.setServer(MQTT_BROKER, MQTT_PORT);
    // client.connect(MQTT_CLIENT_ID, MQTT_USERNAME, MQTT_PASSWORD);
    
    DEBUG_PRINTF("Connecting to MQTT broker: %s:%d\n", MQTT_BROKER, MQTT_PORT);
    DEBUG_PRINTF("Client ID: %s\n", MQTT_CLIENT_ID);
    
    // 模拟连接 (实际项目中替换为真实MQTT连接)
    g_mqttState = MQTT_STATE_CONNECTED;
    DEBUG_PRINTLN("MQTT connected!");
    
    return true;
}

bool MQTT_Init(void) {
    DEBUG_PRINTLN("Initializing MQTT client...");
    
    g_mqttState = MQTT_STATE_DISCONNECTED;
    g_messageCallback = NULL;
    g_connectionCallback = NULL;
    
    // 实际项目中:
    // client.setServer(MQTT_BROKER, MQTT_PORT);
    // client.setCallback(MQTT_MessageReceived);
    
    DEBUG_PRINTLN("MQTT client initialized");
    return true;
}

void MQTT_Deinit(void) {
    DEBUG_PRINTLN("Deinitializing MQTT client...");
    
    MQTT_Disconnect();
    g_messageCallback = NULL;
    g_connectionCallback = NULL;
    
    DEBUG_PRINTLN("MQTT client deinitialized");
}

bool MQTT_Connect(void) {
    if (g_mqttState == MQTT_STATE_CONNECTED) {
        return true;
    }
    
    g_mqttState = MQTT_STATE_CONNECTING;
    
    // 确保WiFi已连接
    if (!WiFi_IsConnected()) {
        if (!WiFi_Connect()) {
            g_mqttState = MQTT_STATE_ERROR;
            return false;
        }
    }
    
    // 连接MQTT服务器
    if (!MQTT_ConnectClient()) {
        g_mqttState = MQTT_STATE_ERROR;
        DEBUG_PRINTLN("MQTT connection failed");
        return false;
    }
    
    g_mqttState = MQTT_STATE_CONNECTED;
    
    // 订阅命令主题
    MQTT_SubscribeToCommands();
    
    // 调用连接回调
    if (g_connectionCallback != NULL) {
        g_connectionCallback(true);
    }
    
    DEBUG_PRINTLN("MQTT connection successful");
    return true;
}

bool MQTT_Reconnect(void) {
    DEBUG_PRINTLN("Attempting MQTT reconnection...");
    
    uint8_t attempts = 0;
    while (attempts < MQTT_MAX_RECONNECT_ATTEMPTS) {
        if (MQTT_Connect()) {
            return true;
        }
        attempts++;
        delay(MQTT_RECONNECT_DELAY_MS);
    }
    
    DEBUG_PRINTLN("MQTT reconnection failed");
    return false;
}

void MQTT_Disconnect(void) {
    if (g_mqttState == MQTT_STATE_DISCONNECTED) {
        return;
    }
    
    DEBUG_PRINTLN("Disconnecting MQTT...");
    
    // 实际项目中: client.disconnect();
    
    g_mqttState = MQTT_STATE_DISCONNECTED;
    
    // 调用连接回调
    if (g_connectionCallback != NULL) {
        g_connectionCallback(false);
    }
    
    DEBUG_PRINTLN("MQTT disconnected");
}

bool MQTT_IsConnected(void) {
    return (g_mqttState == MQTT_STATE_CONNECTED);
}

MQTT_ConnectionState_t MQTT_GetState(void) {
    return g_mqttState;
}

const char* MQTT_GetStateString(void) {
    switch (g_mqttState) {
        case MQTT_STATE_DISCONNECTED: return "DISCONNECTED";
        case MQTT_STATE_CONNECTING: return "CONNECTING";
        case MQTT_STATE_CONNECTED: return "CONNECTED";
        case MQTT_STATE_ERROR: return "ERROR";
        default: return "UNKNOWN";
    }
}

// ==================== MQTT发布实现 ====================

bool MQTT_PublishRaw(const char* topic, const char* payload, bool retain) {
    if (topic == NULL || payload == NULL) {
        return false;
    }
    
    if (g_mqttState != MQTT_STATE_CONNECTED) {
        DEBUG_PRINTLN("MQTT not connected, cannot publish");
        g_messagesFailed++;
        return false;
    }
    
    DEBUG_PRINTF("Publishing to %s: %s\n", topic, payload);
    
    // 实际项目中:
    // bool success = client.publish(topic, payload, retain);
    
    // 模拟发布
    bool success = true;
    
    if (success) {
        g_messagesPublished++;
        DEBUG_PRINTLN("Publish successful");
    } else {
        g_messagesFailed++;
        DEBUG_PRINTLN("Publish failed");
    }
    
    return success;
}

bool MQTT_PublishTelemetry(const SensorData_t *data) {
    if (data == NULL) return false;
    
    if (!DataFormat_ToJSON(data, g_jsonBuffer, JSON_BUFFER_SIZE)) {
        DEBUG_PRINTLN("Failed to format telemetry JSON");
        return false;
    }
    
    return MQTT_PublishRaw(TOPIC_TELEMETRY, g_jsonBuffer, MQTT_RETAIN_FLAG);
}

bool MQTT_PublishAlert(const char* alertType, const char* message, float severity) {
    if (alertType == NULL || message == NULL) return false;
    
    int written = snprintf(g_jsonBuffer, JSON_BUFFER_SIZE,
        "{\"device_id\":\"%s\","
        "\"timestamp\":%lu,"
        "\"alert_type\":\"%s\","
        "\"message\":\"%s\","
        "\"severity\":%.2f,"
        "\"version\":\"%s\"}",
        DEVICE_ID,
        millis(),
        alertType,
        message,
        severity,
        FIRMWARE_VERSION
    );
    
    if (written <= 0 || written >= JSON_BUFFER_SIZE) {
        DEBUG_PRINTLN("Failed to format alert JSON");
        return false;
    }
    
    return MQTT_PublishRaw(TOPIC_ALERT, g_jsonBuffer, true);
}

bool MQTT_PublishStatus(const char* status, const char* details) {
    if (status == NULL) return false;
    
    const char* safeDetails = (details != NULL) ? details : "";
    
    int written = snprintf(g_jsonBuffer, JSON_BUFFER_SIZE,
        "{\"device_id\":\"%s\","
        "\"timestamp\":%lu,"
        "\"status\":\"%s\","
        "\"details\":\"%s\","
        "\"wifi_rssi\":%d,"
        "\"battery_voltage\":%.2f,"
        "\"version\":\"%s\"}",
        DEVICE_ID,
        millis(),
        status,
        safeDetails,
        WiFi_GetSignalStrength(),
        g_rtcUserData.lastWeight > 0 ? 3.7f : 3.7f,  // 模拟电池电压
        FIRMWARE_VERSION
    );
    
    if (written <= 0 || written >= JSON_BUFFER_SIZE) {
        DEBUG_PRINTLN("Failed to format status JSON");
        return false;
    }
    
    return MQTT_PublishRaw(TOPIC_STATUS, g_jsonBuffer, true);
}

bool MQTT_PublishPrediction(const PredictionResult_t *prediction) {
    if (prediction == NULL) return false;
    
    if (!DataFormat_PredictionToJSON(prediction, g_jsonBuffer, JSON_BUFFER_SIZE)) {
        DEBUG_PRINTLN("Failed to format prediction JSON");
        return false;
    }
    
    return MQTT_PublishRaw(TOPIC_TELEMETRY, g_jsonBuffer, MQTT_RETAIN_FLAG);
}

// ==================== MQTT订阅实现 ====================

bool MQTT_SubscribeToCommands(void) {
    if (g_mqttState != MQTT_STATE_CONNECTED) {
        return false;
    }
    
    DEBUG_PRINTF("Subscribing to command topic: %s\n", TOPIC_COMMAND);
    
    // 实际项目中:
    // bool success = client.subscribe(TOPIC_COMMAND, MQTT_QOS_LEVEL);
    
    return true;
}

void MQTT_SetMessageCallback(MQTT_MessageCallback_t callback) {
    g_messageCallback = callback;
}

void MQTT_SetConnectionCallback(MQTT_ConnectionCallback_t callback) {
    g_connectionCallback = callback;
}

// ==================== 命令处理实现 ====================

void MQTT_ProcessCommand(const char* command, const char* parameters) {
    if (command == NULL) return;
    
    DEBUG_PRINTF("Processing command: %s, params: %s\n", 
                 command, parameters ? parameters : "(none)");
    
    if (strcmp(command, "config") == 0) {
        MQTT_HandleCommand_Config(parameters);
    } else if (strcmp(command, "reset") == 0) {
        MQTT_HandleCommand_Reset(parameters);
    } else if (strcmp(command, "calibrate") == 0) {
        MQTT_HandleCommand_Calibrate(parameters);
    } else if (strcmp(command, "sleep") == 0) {
        MQTT_HandleCommand_Sleep(parameters);
    } else {
        DEBUG_PRINTF("Unknown command: %s\n", command);
    }
}

void MQTT_HandleCommand_Config(const char* params) {
    DEBUG_PRINTF("Config command received: %s\n", params ? params : "");
    // 实现配置更新逻辑
}

void MQTT_HandleCommand_Reset(const char* params) {
    DEBUG_PRINTLN("Reset command received");
    // 实现重置逻辑
}

void MQTT_HandleCommand_Calibrate(const char* params) {
    DEBUG_PRINTF("Calibrate command received: %s\n", params ? params : "");
    // 实现校准逻辑
    if (params != NULL) {
        float knownWeight = atof(params);
        if (knownWeight > 0) {
            SensorManager_CalibrateWeight(knownWeight);
        }
    }
}

void MQTT_HandleCommand_Sleep(const char* params) {
    DEBUG_PRINTF("Sleep command received: %s\n", params ? params : "");
    // 实现睡眠逻辑
}

// ==================== 网络管理实现 ====================

bool Network_Initialize(void) {
    DEBUG_PRINTLN("Initializing network...");
    
    // 初始化WiFi
    if (!WiFi_Connect()) {
        DEBUG_PRINTLN("Network initialization failed");
        return false;
    }
    
    // 初始化MQTT
    MQTT_Init();
    if (!MQTT_Connect()) {
        DEBUG_PRINTLN("MQTT initialization failed, but WiFi is connected");
        // WiFi已连接但MQTT未连接，仍然可以认为网络可用
    }
    
    DEBUG_PRINTLN("Network initialized");
    return true;
}

void Network_Shutdown(void) {
    DEBUG_PRINTLN("Shutting down network...");
    
    MQTT_Deinit();
    WiFi_Disconnect();
    
    DEBUG_PRINTLN("Network shutdown complete");
}

bool Network_CheckConnection(void) {
    if (!WiFi_IsConnected()) {
        return false;
    }
    
    // 检查MQTT连接，如果断开则尝试重连
    if (!MQTT_IsConnected()) {
        MQTT_Reconnect();
    }
    
    return WiFi_IsConnected();
}

bool Network_WaitForConnection(uint32_t timeoutMs) {
    unsigned long startMillis = millis();
    
    DEBUG_PRINTLN("Waiting for network connection...");
    
    while (millis() - startMillis < timeoutMs) {
        if (Network_CheckConnection()) {
            DEBUG_PRINTLN("Network connection established");
            return true;
        }
        delay(100);
    }
    
    DEBUG_PRINTLN("Network connection timeout");
    return false;
}

// ==================== 低功耗网络模式实现 ====================

void Network_EnableModemSleep(void) {
    if (g_modemSleepEnabled) return;
    
    DEBUG_PRINTLN("Enabling modem sleep...");
    
    // 实际项目中:
    // WiFi.setSleepMode(WIFI_MODEM_SLEEP);
    
    g_modemSleepEnabled = true;
    DEBUG_PRINTLN("Modem sleep enabled");
}

void Network_DisableModemSleep(void) {
    if (!g_modemSleepEnabled) return;
    
    DEBUG_PRINTLN("Disabling modem sleep...");
    
    // 实际项目中:
    // WiFi.setSleepMode(WIFI_NONE_SLEEP);
    
    g_modemSleepEnabled = false;
    DEBUG_PRINTLN("Modem sleep disabled");
}

bool Network_IsModemSleepEnabled(void) {
    return g_modemSleepEnabled;
}
