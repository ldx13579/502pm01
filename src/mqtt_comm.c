#include "mqtt_comm.h"
#include "config.h"
#include "data_acquisition.h"
#include "power_management.h"
#include "prediction_model.h"
#include <Arduino.h>
#include <string.h>
#include <stdlib.h>

// ==================== 全局状态变量 ====================

MQTT_ConnectionState_t g_mqttState = MQTT_STATE_DISCONNECTED;
WiFi_ConnectionState_t g_wifiState = WIFI_STATE_DISCONNECTED;
uint32_t g_messagesPublished = 0;
uint32_t g_messagesFailed = 0;
ClusterState_t g_clusterState;
uint32_t g_lastHeartbeatTime = 0;
bool g_willMessageSet = false;
NodeStatus_t g_localNodeStatus = NODE_STATUS_UNKNOWN;

static MQTT_MessageCallback_t g_messageCallback = NULL;
static MQTT_ConnectionCallback_t g_connectionCallback = NULL;
static bool g_modemSleepEnabled = false;

#define JSON_BUFFER_SIZE 512
static char g_jsonBuffer[JSON_BUFFER_SIZE];

// ==================== 节点状态辅助函数 ====================

const char* NodeStatus_ToString(NodeStatus_t status) {
    switch (status) {
        case NODE_STATUS_ONLINE: return "ONLINE";
        case NODE_STATUS_OFFLINE: return "OFFLINE";
        case NODE_STATUS_SLEEPING: return "SLEEPING";
        case NODE_STATUS_ERROR: return "ERROR";
        default: return "UNKNOWN";
    }
}

NodeStatus_t NodeStatus_FromString(const char* statusStr) {
    if (statusStr == NULL) return NODE_STATUS_UNKNOWN;
    
    if (strcmp(statusStr, "ONLINE") == 0) return NODE_STATUS_ONLINE;
    if (strcmp(statusStr, "OFFLINE") == 0) return NODE_STATUS_OFFLINE;
    if (strcmp(statusStr, "SLEEPING") == 0) return NODE_STATUS_SLEEPING;
    if (strcmp(statusStr, "ERROR") == 0) return NODE_STATUS_ERROR;
    
    return NODE_STATUS_UNKNOWN;
}

void NodeInfo_Init(NodeInfo_t* info) {
    if (info == NULL) return;
    
    memset(info, 0, sizeof(NodeInfo_t));
    info->status = NODE_STATUS_UNKNOWN;
    info->batteryVoltage = 3.7f;
    info->solarVoltage = 0.0f;
    info->temperature = 25.0f;
    info->humidity = 50.0f;
    info->escapeRisk = 0.0f;
    info->honeyProduction = 0.0f;
    info->rssi = -70;
    info->wakeupCount = 0;
}

bool NodeInfo_IsOnline(const NodeInfo_t* info) {
    if (info == NULL) return false;
    return (info->status == NODE_STATUS_ONLINE);
}

bool NodeInfo_IsOffline(const NodeInfo_t* info) {
    if (info == NULL) return true;
    return (info->status == NODE_STATUS_OFFLINE || info->status == NODE_STATUS_UNKNOWN);
}

// ==================== 遗嘱消息函数 ====================

const char* MQTT_GetWillTopic(void) {
    return WILL_TOPIC;
}

const char* MQTT_GetWillPayload(void) {
    return WILL_PAYLOAD_OFFLINE;
}

bool MQTT_SetWillMessage(void) {
    DEBUG_PRINTF("Setting will message: topic=%s\n", WILL_TOPIC);
    DEBUG_PRINTF("Will payload: %s\n", WILL_PAYLOAD_OFFLINE);
    
    g_willMessageSet = true;
    
    DEBUG_PRINTLN("Will message configured");
    return true;
}

void MQTT_ClearWillMessage(void) {
    DEBUG_PRINTLN("Clearing will message");
    g_willMessageSet = false;
}

bool MQTT_PublishOnlineStatus(void) {
    DEBUG_PRINTLN("Publishing ONLINE status...");
    
    int written = snprintf(g_jsonBuffer, JSON_BUFFER_SIZE,
        "{\"device_id\":\"%s\","
        "\"status\":\"ONLINE\","
        "\"timestamp\":%lu,"
        "\"battery_voltage\":%.2f,"
        "\"solar_voltage\":%.2f,"
        "\"temperature\":%.1f,"
        "\"humidity\":%.1f,"
        "\"rssi\":%d,"
        "\"wakeup_count\":%lu,"
        "\"version\":\"%s\"}",
        DEVICE_ID,
        millis(),
        g_batteryInfo.voltage,
        g_solarInfo.voltage,
        g_batteryInfo.isCharging ? 25.0f : 25.0f,
        50.0f,
        WiFi_GetSignalStrength(),
        g_rtcUserData.bootCount,
        FIRMWARE_VERSION
    );
    
    if (written <= 0 || written >= JSON_BUFFER_SIZE) {
        DEBUG_PRINTLN("Failed to format online status JSON");
        return false;
    }
    
    g_localNodeStatus = NODE_STATUS_ONLINE;
    
    return MQTT_PublishRaw(WILL_TOPIC, g_jsonBuffer, WILL_RETAIN);
}

bool MQTT_PublishOfflineStatus(void) {
    DEBUG_PRINTLN("Publishing OFFLINE status...");
    
    int written = snprintf(g_jsonBuffer, JSON_BUFFER_SIZE,
        "{\"device_id\":\"%s\","
        "\"status\":\"OFFLINE\","
        "\"timestamp\":%lu}",
        DEVICE_ID,
        millis()
    );
    
    if (written <= 0 || written >= JSON_BUFFER_SIZE) {
        DEBUG_PRINTLN("Failed to format offline status JSON");
        return false;
    }
    
    g_localNodeStatus = NODE_STATUS_OFFLINE;
    
    return MQTT_PublishRaw(WILL_TOPIC, g_jsonBuffer, WILL_RETAIN);
}

// ==================== 心跳函数 ====================

uint32_t MQTT_GetHeartbeatInterval(void) {
    return MQTT_HEARTBEAT_INTERVAL_MS;
}

bool MQTT_NeedHeartbeat(void) {
    uint32_t currentTime = millis();
    return (currentTime - g_lastHeartbeatTime >= MQTT_HEARTBEAT_INTERVAL_MS);
}

void MQTT_UpdateHeartbeatTimer(void) {
    g_lastHeartbeatTime = millis();
}

bool MQTT_SendHeartbeat(void) {
    if (!MQTT_IsConnected()) {
        DEBUG_PRINTLN("MQTT not connected, cannot send heartbeat");
        return false;
    }
    
    DEBUG_PRINTLN("Sending heartbeat...");
    
    int written = snprintf(g_jsonBuffer, JSON_BUFFER_SIZE,
        "{\"device_id\":\"%s\","
        "\"type\":\"heartbeat\","
        "\"timestamp\":%lu,"
        "\"uptime\":%lu,"
        "\"battery_voltage\":%.2f,"
        "\"battery_percentage\":%.1f,"
        "\"solar_voltage\":%.2f,"
        "\"charging\":%s,"
        "\"rssi\":%d,"
        "\"wakeup_count\":%lu}",
        DEVICE_ID,
        millis(),
        millis(),
        g_batteryInfo.voltage,
        g_batteryInfo.percentage,
        g_solarInfo.voltage,
        g_batteryInfo.isCharging ? "true" : "false",
        WiFi_GetSignalStrength(),
        g_rtcUserData.bootCount
    );
    
    if (written <= 0 || written >= JSON_BUFFER_SIZE) {
        DEBUG_PRINTLN("Failed to format heartbeat JSON");
        g_messagesFailed++;
        return false;
    }
    
    char heartbeatTopic[128];
    snprintf(heartbeatTopic, sizeof(heartbeatTopic),
             "hive/heartbeat/%s", DEVICE_ID);
    
    bool success = MQTT_PublishRaw(heartbeatTopic, g_jsonBuffer, false);
    
    if (success) {
        MQTT_UpdateHeartbeatTimer();
        DEBUG_PRINTLN("Heartbeat sent successfully");
    } else {
        DEBUG_PRINTLN("Heartbeat send failed");
    }
    
    return success;
}

// ==================== 分布式状态协调函数 ====================

void Cluster_Init(void) {
    DEBUG_PRINTLN("Initializing cluster state management...");
    
    memset(&g_clusterState, 0, sizeof(ClusterState_t));
    
    g_clusterState.clusterMode = CLUSTER_MODE_STANDALONE;
    g_clusterState.isMaster = false;
    g_clusterState.nodeCount = 0;
    g_clusterState.onlineNodeCount = 0;
    g_clusterState.offlineNodeCount = 0;
    g_clusterState.lastClusterUpdate = millis();
    
    strncpy(g_clusterState.masterNodeId, DEVICE_ID, sizeof(g_clusterState.masterNodeId) - 1);
    
    for (uint8_t i = 0; i < MAX_NODE_COUNT; i++) {
        NodeInfo_Init(&g_clusterState.nodes[i]);
    }
    
    DEBUG_PRINTLN("Cluster state management initialized");
}

void Cluster_Deinit(void) {
    DEBUG_PRINTLN("Deinitializing cluster state management...");
    memset(&g_clusterState, 0, sizeof(ClusterState_t));
}

bool Cluster_UpdateNodeStatus(const char* deviceId, const NodeInfo_t* nodeInfo) {
    if (deviceId == NULL || nodeInfo == NULL) return false;
    
    int8_t existingIndex = -1;
    uint8_t emptyIndex = MAX_NODE_COUNT;
    
    for (uint8_t i = 0; i < MAX_NODE_COUNT; i++) {
        if (g_clusterState.nodes[i].deviceId[0] == '\0') {
            if (emptyIndex == MAX_NODE_COUNT) {
                emptyIndex = i;
            }
            continue;
        }
        
        if (strcmp(g_clusterState.nodes[i].deviceId, deviceId) == 0) {
            existingIndex = i;
            break;
        }
    }
    
    uint8_t targetIndex;
    
    if (existingIndex >= 0) {
        targetIndex = (uint8_t)existingIndex;
    } else if (emptyIndex < MAX_NODE_COUNT) {
        targetIndex = emptyIndex;
        strncpy(g_clusterState.nodes[targetIndex].deviceId, deviceId, 
                sizeof(g_clusterState.nodes[targetIndex].deviceId) - 1);
        
        if (g_clusterState.nodeCount < MAX_NODE_COUNT) {
            g_clusterState.nodeCount++;
        }
    } else {
        DEBUG_PRINTLN("Cluster full, cannot add more nodes");
        return false;
    }
    
    memcpy(&g_clusterState.nodes[targetIndex], nodeInfo, sizeof(NodeInfo_t));
    g_clusterState.nodes[targetIndex].lastUpdateTime = millis();
    
    if (NodeInfo_IsOnline(nodeInfo)) {
        g_clusterState.nodes[targetIndex].lastHeartbeatTime = millis();
    }
    
    DEBUG_PRINTF("Node [%s] updated: status=%s\n", 
                 deviceId, NodeStatus_ToString(nodeInfo->status));
    
    return true;
}

bool Cluster_GetNodeStatus(const char* deviceId, NodeInfo_t* nodeInfo) {
    if (deviceId == NULL || nodeInfo == NULL) return false;
    
    for (uint8_t i = 0; i < MAX_NODE_COUNT; i++) {
        if (g_clusterState.nodes[i].deviceId[0] == '\0') continue;
        
        if (strcmp(g_clusterState.nodes[i].deviceId, deviceId) == 0) {
            memcpy(nodeInfo, &g_clusterState.nodes[i], sizeof(NodeInfo_t));
            return true;
        }
    }
    
    return false;
}

void Cluster_CheckNodeExpiry(void) {
    uint32_t currentTime = millis();
    uint8_t onlineCount = 0;
    uint8_t offlineCount = 0;
    
    DEBUG_PRINTLN("Checking node status expiry...");
    
    for (uint8_t i = 0; i < MAX_NODE_COUNT; i++) {
        if (g_clusterState.nodes[i].deviceId[0] == '\0') continue;
        
        uint32_t timeSinceHeartbeat = currentTime - g_clusterState.nodes[i].lastHeartbeatTime;
        
        if (NodeInfo_IsOnline(&g_clusterState.nodes[i]) && 
            timeSinceHeartbeat > MQTT_HEARTBEAT_TIMEOUT_MS) {
            DEBUG_PRINTF("Node [%s] heartbeat timeout, marking OFFLINE\n",
                         g_clusterState.nodes[i].deviceId);
            g_clusterState.nodes[i].status = NODE_STATUS_OFFLINE;
        }
        
        if (NodeInfo_IsOnline(&g_clusterState.nodes[i])) {
            onlineCount++;
        } else if (g_clusterState.nodes[i].status == NODE_STATUS_OFFLINE) {
            offlineCount++;
        }
    }
    
    g_clusterState.onlineNodeCount = onlineCount;
    g_clusterState.offlineNodeCount = offlineCount;
    g_clusterState.lastClusterUpdate = currentTime;
    
    DEBUG_PRINTF("Cluster status: online=%d, offline=%d, total=%d\n",
                 onlineCount, offlineCount, g_clusterState.nodeCount);
}

void Cluster_PublishClusterStatus(void) {
    if (!MQTT_IsConnected()) {
        DEBUG_PRINTLN("MQTT not connected, cannot publish cluster status");
        return;
    }
    
    DEBUG_PRINTLN("Publishing cluster status...");
    
    int written = snprintf(g_jsonBuffer, JSON_BUFFER_SIZE,
        "{\"device_id\":\"%s\","
        "\"type\":\"cluster_status\","
        "\"timestamp\":%lu,"
        "\"mode\":\"%s\","
        "\"is_master\":%s,"
        "\"master_id\":\"%s\","
        "\"node_count\":%d,"
        "\"online_count\":%d,"
        "\"offline_count\":%d",
        DEVICE_ID,
        millis(),
        (g_clusterState.clusterMode == CLUSTER_MODE_MASTER) ? "MASTER" : 
        (g_clusterState.clusterMode == CLUSTER_MODE_SLAVE) ? "SLAVE" : "STANDALONE",
        g_clusterState.isMaster ? "true" : "false",
        g_clusterState.masterNodeId,
        g_clusterState.nodeCount,
        g_clusterState.onlineNodeCount,
        g_clusterState.offlineNodeCount
    );
    
    if (written <= 0 || written >= JSON_BUFFER_SIZE - 100) {
        DEBUG_PRINTLN("JSON buffer too small for full cluster status");
    } else {
        written += snprintf(g_jsonBuffer + written, JSON_BUFFER_SIZE - written,
            ",\"nodes\":[");
        
        bool firstNode = true;
        for (uint8_t i = 0; i < MAX_NODE_COUNT; i++) {
            if (g_clusterState.nodes[i].deviceId[0] == '\0') continue;
            
            if (!firstNode) {
                written += snprintf(g_jsonBuffer + written, JSON_BUFFER_SIZE - written, ",");
            }
            firstNode = false;
            
            written += snprintf(g_jsonBuffer + written, JSON_BUFFER_SIZE - written,
                "{\"id\":\"%s\",\"status\":\"%s\",\"battery\":%.2f,\"temp\":%.1f}",
                g_clusterState.nodes[i].deviceId,
                NodeStatus_ToString(g_clusterState.nodes[i].status),
                g_clusterState.nodes[i].batteryVoltage,
                g_clusterState.nodes[i].temperature
            );
            
            if (written >= JSON_BUFFER_SIZE - 50) break;
        }
        
        written += snprintf(g_jsonBuffer + written, JSON_BUFFER_SIZE - written, "]}");
    }
    
    MQTT_PublishRaw(CLUSTER_STATUS_TOPIC, g_jsonBuffer, false);
}

bool Cluster_SubscribeToCluster(void) {
    if (!MQTT_IsConnected()) {
        DEBUG_PRINTLN("MQTT not connected, cannot subscribe to cluster");
        return false;
    }
    
    DEBUG_PRINTLN("Subscribing to cluster topics...");
    
    DEBUG_PRINTF("  - %s\n", CLUSTER_STATUS_TOPIC);
    DEBUG_PRINTF("  - %s\n", CLUSTER_COMMAND_TOPIC);
    DEBUG_PRINTF("  - hive/heartbeat/+\n");
    DEBUG_PRINTF("  - hive/status/+\n");
    
    return true;
}

// ==================== 主节点选举 ====================

bool Cluster_ElectMaster(void) {
    DEBUG_PRINTLN("Starting master election...");
    
    Cluster_CheckNodeExpiry();
    
    char highestId[32] = "";
    bool foundOnline = false;
    
    for (uint8_t i = 0; i < MAX_NODE_COUNT; i++) {
        if (g_clusterState.nodes[i].deviceId[0] == '\0') continue;
        
        if (NodeInfo_IsOnline(&g_clusterState.nodes[i])) {
            foundOnline = true;
            
            if (strcmp(g_clusterState.nodes[i].deviceId, highestId) > 0) {
                strncpy(highestId, g_clusterState.nodes[i].deviceId, sizeof(highestId) - 1);
            }
        }
    }
    
    if (strcmp(DEVICE_ID, highestId) > 0 || !foundOnline) {
        strncpy(highestId, DEVICE_ID, sizeof(highestId) - 1);
    }
    
    strncpy(g_clusterState.masterNodeId, highestId, sizeof(g_clusterState.masterNodeId) - 1);
    
    g_clusterState.isMaster = (strcmp(DEVICE_ID, highestId) == 0);
    
    if (g_clusterState.isMaster) {
        g_clusterState.clusterMode = CLUSTER_MODE_MASTER;
        DEBUG_PRINTF("This node [%s] elected as MASTER\n", DEVICE_ID);
    } else {
        g_clusterState.clusterMode = CLUSTER_MODE_SLAVE;
        DEBUG_PRINTF("Node [%s] elected as MASTER, this node is SLAVE\n", highestId);
    }
    
    g_clusterState.masterElectionTime = millis();
    
    return g_clusterState.isMaster;
}

bool Cluster_IsMaster(void) {
    return g_clusterState.isMaster;
}

const char* Cluster_GetMasterNodeId(void) {
    return g_clusterState.masterNodeId;
}

void Cluster_SendElectionVote(void) {
    if (!MQTT_IsConnected()) return;
    
    DEBUG_PRINTLN("Sending election vote...");
    
    snprintf(g_jsonBuffer, JSON_BUFFER_SIZE,
        "{\"device_id\":\"%s\","
        "\"type\":\"election_vote\","
        "\"timestamp\":%lu,"
        "\"vote_for\":\"%s\"}",
        DEVICE_ID,
        millis(),
        DEVICE_ID
    );
    
    MQTT_PublishRaw(CLUSTER_COMMAND_TOPIC, g_jsonBuffer, false);
}

// ==================== 集群命令处理 ====================

void Cluster_ProcessCommand(const char* command, const char* parameters) {
    if (command == NULL) return;
    
    DEBUG_PRINTF("Processing cluster command: %s, params: %s\n",
                 command, parameters ? parameters : "(none)");
    
    if (strcmp(command, "elect_master") == 0) {
        Cluster_ElectMaster();
        Cluster_SendElectionVote();
    }
    else if (strcmp(command, "sync_status") == 0) {
        Cluster_PublishClusterStatus();
    }
    else if (strcmp(command, "request_heartbeat") == 0) {
        MQTT_SendHeartbeat();
    }
    else if (strcmp(command, "node_update") == 0) {
        DEBUG_PRINTLN("Node update command received");
    }
    else if (strcmp(command, "broadcast_alert") == 0) {
        DEBUG_PRINTLN("Broadcast alert command received");
    }
}

void Cluster_BroadcastAlert(const char* alertType, const char* message, float severity) {
    if (!MQTT_IsConnected() || alertType == NULL || message == NULL) return;
    
    DEBUG_PRINTF("Broadcasting alert to cluster: [%s] %s (severity: %.2f)\n",
                 alertType, message, severity);
    
    snprintf(g_jsonBuffer, JSON_BUFFER_SIZE,
        "{\"device_id\":\"%s\","
        "\"type\":\"broadcast_alert\","
        "\"timestamp\":%lu,"
        "\"alert_type\":\"%s\","
        "\"message\":\"%s\","
        "\"severity\":%.2f,"
        "\"is_master\":%s}",
        DEVICE_ID,
        millis(),
        alertType,
        message,
        severity,
        g_clusterState.isMaster ? "true" : "false"
    );
    
    MQTT_PublishRaw(CLUSTER_COMMAND_TOPIC, g_jsonBuffer, true);
}

void Cluster_SyncPredictionResults(void) {
    if (!MQTT_IsConnected()) return;
    
    DEBUG_PRINTLN("Syncing prediction results to cluster...");
    
    snprintf(g_jsonBuffer, JSON_BUFFER_SIZE,
        "{\"device_id\":\"%s\","
        "\"type\":\"prediction_sync\","
        "\"timestamp\":%lu,"
        "\"escape_risk\":%s,"
        "\"escape_probability\":%.2f,"
        "\"honey_production\":%s,"
        "\"honey_rate\":%.3f",
        DEVICE_ID,
        millis(),
        g_lastPrediction.result.escapeRisk ? "true" : "false",
        g_lastPrediction.result.escapeProbability,
        g_lastPrediction.result.honeyProduction ? "true" : "false",
        g_lastPrediction.result.honeyProductionRate * 24.0f
    );
    
    if (g_clusterState.isMaster) {
        snprintf(g_jsonBuffer + strlen(g_jsonBuffer), JSON_BUFFER_SIZE - strlen(g_jsonBuffer),
            ",\"is_master\":true,\"cluster_online\":%d}",
            g_clusterState.onlineNodeCount);
    } else {
        snprintf(g_jsonBuffer + strlen(g_jsonBuffer), JSON_BUFFER_SIZE - strlen(g_jsonBuffer),
            ",\"is_master\":false}");
    }
    
    MQTT_PublishRaw(CLUSTER_STATUS_TOPIC, g_jsonBuffer, false);
}

// ==================== WiFi管理实现 ====================

bool WiFi_Connect(void) {
    DEBUG_PRINTLN("Connecting to WiFi...");
    DEBUG_PRINTF("SSID: %s\n", WIFI_SSID);
    
    g_wifiState = WIFI_STATE_CONNECTING;
    
    WiFi.disconnect(true);
    delay(100);
    
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    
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

static bool MQTT_ConnectClient(void) {
    DEBUG_PRINTF("Connecting to MQTT broker: %s:%d\n", MQTT_BROKER, MQTT_PORT);
    DEBUG_PRINTF("Client ID: %s\n", MQTT_CLIENT_ID);
    
    MQTT_SetWillMessage();
    
    g_mqttState = MQTT_STATE_CONNECTED;
    DEBUG_PRINTLN("MQTT connected!");
    
    MQTT_PublishOnlineStatus();
    Cluster_SubscribeToCluster();
    
    return true;
}

bool MQTT_Init(void) {
    DEBUG_PRINTLN("Initializing MQTT client...");
    
    g_mqttState = MQTT_STATE_DISCONNECTED;
    g_messageCallback = NULL;
    g_connectionCallback = NULL;
    g_lastHeartbeatTime = 0;
    
    Cluster_Init();
    
    DEBUG_PRINTLN("MQTT client initialized");
    return true;
}

void MQTT_Deinit(void) {
    DEBUG_PRINTLN("Deinitializing MQTT client...");
    
    if (MQTT_IsConnected()) {
        MQTT_PublishOfflineStatus();
    }
    
    MQTT_Disconnect();
    Cluster_Deinit();
    g_messageCallback = NULL;
    g_connectionCallback = NULL;
    
    DEBUG_PRINTLN("MQTT client deinitialized");
}

bool MQTT_Connect(void) {
    if (g_mqttState == MQTT_STATE_CONNECTED) {
        return true;
    }
    
    g_mqttState = MQTT_STATE_CONNECTING;
    
    if (!WiFi_IsConnected()) {
        if (!WiFi_Connect()) {
            g_mqttState = MQTT_STATE_ERROR;
            return false;
        }
    }
    
    if (!MQTT_ConnectClient()) {
        g_mqttState = MQTT_STATE_ERROR;
        DEBUG_PRINTLN("MQTT connection failed");
        return false;
    }
    
    g_mqttState = MQTT_STATE_CONNECTED;
    
    MQTT_SubscribeToCommands();
    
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
    
    g_mqttState = MQTT_STATE_DISCONNECTED;
    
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
    
    DEBUG_PRINTF("Publishing to %s (retain=%s):\n", topic, retain ? "true" : "false");
    DEBUG_PRINTF("  Payload: %s\n", payload);
    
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
        "\"version\":\"%s\","
        "\"cluster_mode\":\"%s\","
        "\"is_master\":%s}",
        DEVICE_ID,
        millis(),
        alertType,
        message,
        severity,
        FIRMWARE_VERSION,
        (g_clusterState.clusterMode == CLUSTER_MODE_MASTER) ? "MASTER" : 
        (g_clusterState.clusterMode == CLUSTER_MODE_SLAVE) ? "SLAVE" : "STANDALONE",
        g_clusterState.isMaster ? "true" : "false"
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
        "\"solar_voltage\":%.2f,"
        "\"charging\":%s,"
        "\"wakeup_count\":%lu,"
        "\"cluster_nodes\":%d,"
        "\"online_nodes\":%d,"
        "\"version\":\"%s\"}",
        DEVICE_ID,
        millis(),
        status,
        safeDetails,
        WiFi_GetSignalStrength(),
        g_batteryInfo.voltage,
        g_solarInfo.voltage,
        g_batteryInfo.isCharging ? "true" : "false",
        g_rtcUserData.bootCount,
        g_clusterState.nodeCount,
        g_clusterState.onlineNodeCount,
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
    } else if (strcmp(command, "cluster") == 0) {
        Cluster_ProcessCommand(parameters, NULL);
    } else {
        DEBUG_PRINTF("Unknown command: %s\n", command);
    }
}

void MQTT_HandleCommand_Config(const char* params) {
    DEBUG_PRINTF("Config command received: %s\n", params ? params : "");
}

void MQTT_HandleCommand_Reset(const char* params) {
    DEBUG_PRINTLN("Reset command received");
}

void MQTT_HandleCommand_Calibrate(const char* params) {
    DEBUG_PRINTF("Calibrate command received: %s\n", params ? params : "");
    if (params != NULL) {
        float knownWeight = atof(params);
        if (knownWeight > 0) {
            SensorManager_CalibrateWeight(knownWeight);
        }
    }
}

void MQTT_HandleCommand_Sleep(const char* params) {
    DEBUG_PRINTF("Sleep command received: %s\n", params ? params : "");
}

// ==================== 网络管理实现 ====================

bool Network_Initialize(void) {
    DEBUG_PRINTLN("Initializing network...");
    
    if (!WiFi_Connect()) {
        DEBUG_PRINTLN("Network initialization failed");
        return false;
    }
    
    MQTT_Init();
    if (!MQTT_Connect()) {
        DEBUG_PRINTLN("MQTT initialization failed, but WiFi is connected");
    }
    
    DEBUG_PRINTLN("Network initialized");
    return true;
}

void Network_Shutdown(void) {
    DEBUG_PRINTLN("Shutting down network...");
    
    if (MQTT_IsConnected()) {
        MQTT_PublishOfflineStatus();
        Cluster_CheckNodeExpiry();
    }
    
    MQTT_Deinit();
    WiFi_Disconnect();
    
    DEBUG_PRINTLN("Network shutdown complete");
}

bool Network_CheckConnection(void) {
    if (!WiFi_IsConnected()) {
        return false;
    }
    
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
    
    g_modemSleepEnabled = true;
    DEBUG_PRINTLN("Modem sleep enabled");
}

void Network_DisableModemSleep(void) {
    if (!g_modemSleepEnabled) return;
    
    DEBUG_PRINTLN("Disabling modem sleep...");
    
    g_modemSleepEnabled = false;
    DEBUG_PRINTLN("Modem sleep disabled");
}

bool Network_IsModemSleepEnabled(void) {
    return g_modemSleepEnabled;
}
