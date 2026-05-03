#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>
#include <stdbool.h>

// ==================== 系统配置 ====================
#define FIRMWARE_VERSION        "1.0.0"
#define DEVICE_ID               "HIVE_NODE_001"
#define WAKEUP_INTERVAL_MINUTES 30
#define DEEP_SLEEP_MAX_SECONDS  (30 * 60)

// ==================== WiFi配置 ====================
#define WIFI_SSID               "YOUR_WIFI_SSID"
#define WIFI_PASSWORD           "YOUR_WIFI_PASSWORD"
#define WIFI_TIMEOUT_MS         10000

// ==================== MQTT配置 ====================
#define MQTT_BROKER             "mqtt.example.com"
#define MQTT_PORT               1883
#define MQTT_CLIENT_ID          DEVICE_ID
#define MQTT_USERNAME           "mqtt_user"
#define MQTT_PASSWORD           "mqtt_password"
#define MQTT_KEEPALIVE          60

// MQTT主题定义
#define TOPIC_TELEMETRY         "hive/" DEVICE_ID "/telemetry"
#define TOPIC_COMMAND           "hive/" DEVICE_ID "/command"
#define TOPIC_ALERT             "hive/" DEVICE_ID "/alert"
#define TOPIC_STATUS            "hive/" DEVICE_ID "/status"

// ==================== 引脚配置 ====================
// DHT22温湿度传感器
#define DHT_PIN                 2       // D4

// HX711重量传感器
#define HX711_DOUT_PIN          12      // D6
#define HX711_SCK_PIN           13      // D7

// 压电振动传感器
#define VIBRATION_SENSOR_PIN    14      // D5
#define VIBRATION_LED_PIN       4       // D2

// 驻极体麦克风 (工蜂振翅音频采集)
#define MIC_SENSOR_PIN          A0      // ADC0 (可与电池/太阳能复用，通过开关切换)
#define MIC_SAMPLE_RATE_HZ      1000    // 音频采样频率1000Hz (覆盖200-300Hz)
#define MIC_FFT_SIZE            256     // FFT采样点数
#define MIC_ANALYSIS_DURATION_MS 2000   // 每次音频分析持续时间

// 分蜂热预警参数 (基于音频特征)
#define SWARM_BAND_MIN_FREQ     200.0f  // 工蜂振翅特征频段下限
#define SWARM_BAND_MAX_FREQ     300.0f  // 工蜂振翅特征频段上限
#define SWARM_ENERGY_DROP_THRESHOLD 0.20f  // 能量突降阈值 (20%)
#define SWARM_DROP_DURATION_MIN  600000  // 持续时间阈值 (10分钟 = 600000ms)

// 动态剩余时间计算参数
#define SWARM_BASE_MINUTES_TO_SWARM  120  // 基础剩余时间 (分钟)
#define SWARM_MIN_MINUTES_TO_SWARM   5    // 最小剩余时间 (分钟)
#define SWARM_DROP_WEIGHT_PER_PERCENT  1.5f  // 每下降1%减少的时间系数
#define SWARM_DURATION_WEIGHT_PER_MINUTE  0.8f  // 每持续1分钟减少的时间系数
#define SWARM_VIBRATION_PENALTY_MINUTES  20  // 振动异常减少的时间

// 音频能量历史缓冲区配置
#define AUDIO_SEGMENT_DURATION_MS  5000    // 每个音频片段5秒
#define AUDIO_HISTORY_SEGMENTS    30      // 队尾存储最后30个5秒片段
#define AUDIO_MIN_DROP_CONSECUTIVE 120   // 连续下降片段数 (120 × 5秒 = 10分钟)

// 重量校准参数
#define WEIGHT_CURVATURE_WINDOW  10      // 曲率计算窗口大小
#define WEIGHT_CURVATURE_THRESHOLD 0.001f // 曲率拐点检测阈值
#define WEIGHT_SECOND_DIFF_THRESHOLD 0.05f // 二阶差分触发校准阈值 (kg)
#define WEIGHT_CALIBRATION_INTERVAL 3600000  // 自动校准检查间隔 (1小时)
#define WEIGHT_AUTO_TARE_TRIGGER_THRESHOLD 0.003f // 曲率触发自动去皮阈值

// 太阳能/电源管理
#define SOLAR_ADC_PIN           A0      // ADC0
#define BATTERY_ADC_PIN         A0      // 复用ADC，通过开关切换
#define CHARGE_ENABLE_PIN       5       // D1
#define WAKEUP_INTERRUPT_PIN    0       // D3 (GPIO0 - 用于外部中断唤醒)

// ==================== 传感器校准参数 ====================
// HX711校准系数 (实际使用时需要校准)
#define HX711_CALIBRATION_FACTOR  450.0f
#define HX711_OFFSET              0

// 重量测量参数
#define WEIGHT_SAMPLE_COUNT     5
#define MAX_WEIGHT_KG           100.0f

// ==================== 振动检测参数 ====================
#define VIBRATION_SAMPLE_RATE_HZ    100     // 采样频率100Hz
#define VIBRATION_DETECT_THRESHOLD   300     // 振动检测阈值
#define VIBRATION_BUFFER_SIZE        128     // FFT采样点数
#define VIBRATION_ANALYSIS_DURATION_MS 2000  // 每次振动分析持续时间

// 蜂群活跃性参数
#define ACTIVITY_LOW_THRESHOLD      10      // 低活跃性
#define ACTIVITY_MEDIUM_THRESHOLD   50      // 中等活跃性
#define ACTIVITY_HIGH_THRESHOLD     100     // 高活跃性

// ==================== 预警参数 ====================
// 逃逸预警参数
#define ESCAPE_VIBRATION_INCREASE_RATE  2.5f    // 振动频率增加2.5倍
#define ESCAPE_WEIGHT_DECREASE_RATE     0.1f    // 重量减少10%
#define ESCAPE_PREDICTION_HOURS         24      // 提前24小时预警

// 产蜜期预测参数
#define HONEY_PRODUCTION_WEIGHT_GAIN    0.5f    // 每日增重0.5kg
#define HONEY_PRODUCTION_VIBRATION_STABLE 0.8f  // 振动稳定度80%

// ==================== 电源管理参数 ====================
// 电池参数
#define BATTERY_MIN_VOLTAGE         3.2f    // 最低工作电压
#define BATTERY_MAX_VOLTAGE         4.2f    // 满电电压
#define BATTERY_CRITICAL_VOLTAGE    3.0f    // 临界电压，强制关机
#define BATTERY_NORMAL_VOLTAGE      3.7f    // 正常工作电压

// 太阳能充电参数
#define SOLAR_CHARGING_VOLTAGE_MIN  5.0f    // 最小充电电压
#define SOLAR_CHARGING_CURRENT_MAX  500     // 最大充电电流(mA)
#define CHARGE_TEMPERATURE_MIN      -10.0f  // 最低充电温度
#define CHARGE_TEMPERATURE_MAX      45.0f   // 最高充电温度

// 睡眠模式参数
#define LIGHT_SLEEP_DURATION_MS     1000    // 轻度睡眠时间
#define MODEM_SLEEP_ENABLED         true    // 启用Modem睡眠

// ==================== 数据存储参数 ====================
// RTC内存存储 (用于深度睡眠期间保持数据)
#define RTC_DATA_MAGIC              0x5EEC0BEE

// 历史数据存储
#define HISTORY_MAX_ENTRIES         24      // 保存24小时数据

// ==================== 调试配置 ====================
#define DEBUG_ENABLED               1
#define DEBUG_SERIAL_BAUD           115200

#if DEBUG_ENABLED
#define DEBUG_PRINT(x)              Serial.print(x)
#define DEBUG_PRINTLN(x)            Serial.println(x)
#define DEBUG_PRINTF(fmt, ...)      Serial.printf(fmt, ##__VA_ARGS__)
#else
#define DEBUG_PRINT(x)
#define DEBUG_PRINTLN(x)
#define DEBUG_PRINTF(fmt, ...)
#endif

// ==================== 数据结构定义 ====================
typedef struct {
    float temperature;
    float humidity;
    float weight;
    float vibrationFrequency;
    uint32_t vibrationCount;
    float batteryVoltage;
    float solarVoltage;
    uint32_t timestamp;
    uint8_t wakeupReason;
} SensorData_t;

typedef struct {
    float avgTemperature;
    float avgHumidity;
    float weightChange;
    float vibrationTrend;
    uint32_t sampleCount;
} HourlyStats_t;

typedef struct {
    bool escapeRisk;
    float escapeProbability;
    uint8_t hoursToEscape;
    bool honeyProduction;
    float honeyProductionRate;
} PredictionResult_t;

typedef enum {
    WAKEUP_REASON_TIMER = 0,
    WAKEUP_REASON_INTERRUPT = 1,
    WAKEUP_REASON_FIRST_BOOT = 2,
    WAKEUP_REASON_LOW_BATTERY = 3
} WakeupReason_t;

typedef enum {
    SYSTEM_STATE_ACTIVE = 0,
    SYSTEM_STATE_SAMPLING = 1,
    SYSTEM_STATE_SLEEP = 2,
    SYSTEM_STATE_CHARGING = 3,
    SYSTEM_STATE_ERROR = 4
} SystemState_t;

#endif // CONFIG_H
