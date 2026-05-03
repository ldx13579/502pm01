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
#define MQTT_QOS_LEVEL_HEARTBEAT       1
#define MQTT_HEARTBEAT_INTERVAL_MS     30000
#define MQTT_HEARTBEAT_TIMEOUT_MS      60000

// ==================== 遗嘱消息配置 ====================

#define WILL_TOPIC                      "hive/status/" DEVICE_ID
#define WILL_PAYLOAD_OFFLINE            "{\"device_id\":\"" DEVICE_ID "\",\"status\":\"OFFLINE\",\"timestamp\":0}"
#define WILL_QOS                        1
#define WILL_RETAIN                     true

// ==================== 分布式状态协调配置 ====================

#define MAX_NODE_COUNT                  16
#define NODE_STATUS_EXPIRY_MS           120000
#define CLUSTER_STATUS_TOPIC            "hive/cluster/status"
#define CLUSTER_COMMAND_TOPIC           "hive/cluster/command"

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

// ==================== 节点状态定义 ====================

typedef enum {
    NODE_STATUS_UNKNOWN = 0,
    NODE_STATUS_ONLINE = 1,
    NODE_STATUS_OFFLINE = 2,
    NODE_STATUS_SLEEPING = 3,
    NODE_STATUS_ERROR = 4
} NodeStatus_t;

typedef enum {
    CLUSTER_MODE_STANDALONE = 0,
    CLUSTER_MODE_MASTER = 1,
    CLUSTER_MODE_SLAVE = 2
} ClusterMode_t;

// ==================== 节点信息结构 ====================

typedef struct {
    char deviceId[32];
    NodeStatus_t status;
    uint32_t lastHeartbeatTime;
    uint32_t lastUpdateTime;
    
    float batteryVoltage;
    float solarVoltage;
    float temperature;
    float humidity;
    
    float escapeRisk;
    float honeyProduction;
    
    int8_t rssi;
    uint32_t wakeupCount;
} NodeInfo_t;

// ==================== 集群状态结构 ====================

typedef struct {
    NodeInfo_t nodes[MAX_NODE_COUNT];
    uint8_t nodeCount;
    ClusterMode_t clusterMode;
    uint32_t masterElectionTime;
    
    uint32_t lastClusterUpdate;
    uint8_t onlineNodeCount;
    uint8_t offlineNodeCount;
    
    bool isMaster;
    char masterNodeId[32];
} ClusterState_t;

// ==================== 回调函数定义 ====================

typedef void (*MQTT_MessageCallback_t)(const char* topic, const char* payload, uint16_t length);
typedef void (*MQTT_ConnectionCallback_t)(bool connected);

// ==================== 全局状态 ====================

extern MQTT_ConnectionState_t g_mqttState;
extern WiFi_ConnectionState_t g_wifiState;
extern uint32_t g_messagesPublished;
extern uint32_t g_messagesFailed;
extern ClusterState_t g_clusterState;
extern uint32_t g_lastHeartbeatTime;
extern bool g_willMessageSet;
extern NodeStatus_t g_localNodeStatus;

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

// ==================== 遗嘱消息函数 ====================

bool MQTT_SetWillMessage(void);
void MQTT_ClearWillMessage(void);
bool MQTT_PublishOnlineStatus(void);
bool MQTT_PublishOfflineStatus(void);
const char* MQTT_GetWillTopic(void);
const char* MQTT_GetWillPayload(void);

// ==================== 心跳函数 ====================

bool MQTT_SendHeartbeat(void);
void MQTT_UpdateHeartbeatTimer(void);
bool MQTT_NeedHeartbeat(void);
uint32_t MQTT_GetHeartbeatInterval(void);

// ==================== 分布式状态协调函数 ====================

void Cluster_Init(void);
void Cluster_Deinit(void);
bool Cluster_UpdateNodeStatus(const char* deviceId, const NodeInfo_t* nodeInfo);
bool Cluster_GetNodeStatus(const char* deviceId, NodeInfo_t* nodeInfo);
void Cluster_CheckNodeExpiry(void);
void Cluster_PublishClusterStatus(void);
bool Cluster_SubscribeToCluster(void);

// ==================== 主节点选举 ====================

bool Cluster_ElectMaster(void);
bool Cluster_IsMaster(void);
const char* Cluster_GetMasterNodeId(void);
void Cluster_SendElectionVote(void);

// ==================== 集群命令处理 ====================

void Cluster_ProcessCommand(const char* command, const char* parameters);
void Cluster_BroadcastAlert(const char* alertType, const char* message, float severity);
void Cluster_SyncPredictionResults(void);

// ==================== 节点状态辅助函数 ====================

const char* NodeStatus_ToString(NodeStatus_t status);
NodeStatus_t NodeStatus_FromString(const char* statusStr);
void NodeInfo_Init(NodeInfo_t* info);
bool NodeInfo_IsOnline(const NodeInfo_t* info);
bool NodeInfo_IsOffline(const NodeInfo_t* info);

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
