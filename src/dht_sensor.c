#include "sensor_hal.h"
#include "config.h"
#include <Arduino.h>

// ==================== DHT22传感器实现 ====================

#define DHT_TIMEOUT_US      1000
#define DHT_DATA_BITS       40
#define DHT_MAX_RETRIES     3

static bool g_dhtInitialized = false;
static unsigned long g_lastReadTime = 0;
static float g_lastTemperature = 0.0f;
static float g_lastHumidity = 0.0f;

static bool DHT_ReadRaw(uint8_t *data);
static float DHT_ConvertTemperature(uint8_t *data);
static float DHT_ConvertHumidity(uint8_t *data);

static bool DHT_Init(void) {
    pinMode(DHT_PIN, INPUT_PULLUP);
    g_dhtInitialized = true;
    g_lastReadTime = 0;
    DEBUG_PRINTLN("DHT22 initialized");
    return true;
}

static bool DHT_ReadRaw(uint8_t *data) {
    uint8_t buffer[5] = {0};
    uint8_t bitIndex = 7;
    uint8_t byteIndex = 0;
    
    // 发送起始信号
    pinMode(DHT_PIN, OUTPUT);
    digitalWrite(DHT_PIN, LOW);
    delayMicroseconds(1100);
    digitalWrite(DHT_PIN, HIGH);
    delayMicroseconds(30);
    pinMode(DHT_PIN, INPUT_PULLUP);
    
    // 等待响应
    unsigned long timeout = micros();
    while (digitalRead(DHT_PIN) == HIGH) {
        if (micros() - timeout > DHT_TIMEOUT_US) {
            DEBUG_PRINTLN("DHT timeout waiting for start");
            return false;
        }
    }
    
    timeout = micros();
    while (digitalRead(DHT_PIN) == LOW) {
        if (micros() - timeout > DHT_TIMEOUT_US) {
            DEBUG_PRINTLN("DHT timeout waiting for response low");
            return false;
        }
    }
    
    timeout = micros();
    while (digitalRead(DHT_PIN) == HIGH) {
        if (micros() - timeout > DHT_TIMEOUT_US) {
            DEBUG_PRINTLN("DHT timeout waiting for response high");
            return false;
        }
    }
    
    // 读取40位数据
    for (int i = 0; i < DHT_DATA_BITS; i++) {
        // 等待低电平
        timeout = micros();
        while (digitalRead(DHT_PIN) == LOW) {
            if (micros() - timeout > DHT_TIMEOUT_US) {
                DEBUG_PRINTLN("DHT timeout waiting for bit start");
                return false;
            }
        }
        
        unsigned long bitStart = micros();
        
        // 等待高电平结束
        timeout = micros();
        while (digitalRead(DHT_PIN) == HIGH) {
            if (micros() - timeout > DHT_TIMEOUT_US) {
                DEBUG_PRINTLN("DHT timeout waiting for bit end");
                return false;
            }
        }
        
        unsigned long bitDuration = micros() - bitStart;
        
        // 判断是0还是1 (0: 26-28us, 1: 70us)
        if (bitDuration > 40) {
            buffer[byteIndex] |= (1 << bitIndex);
        }
        
        if (bitIndex == 0) {
            bitIndex = 7;
            byteIndex++;
        } else {
            bitIndex--;
        }
    }
    
    // 校验和检查
    uint8_t checksum = buffer[0] + buffer[1] + buffer[2] + buffer[3];
    if (checksum != buffer[4]) {
        DEBUG_PRINTF("DHT checksum error: %02X != %02X\n", checksum, buffer[4]);
        return false;
    }
    
    // 复制数据
    for (int i = 0; i < 5; i++) {
        data[i] = buffer[i];
    }
    
    return true;
}

static float DHT_ConvertTemperature(uint8_t *data) {
    int16_t temp = (data[2] & 0x7F) << 8 | data[3];
    float temperature = temp * 0.1f;
    
    // 检查负温度
    if (data[2] & 0x80) {
        temperature = -temperature;
    }
    
    return temperature;
}

static float DHT_ConvertHumidity(uint8_t *data) {
    uint16_t hum = data[0] << 8 | data[1];
    float humidity = hum * 0.1f;
    return humidity;
}

static bool DHT_Read(float *temperature, float *humidity) {
    if (!g_dhtInitialized) {
        DEBUG_PRINTLN("DHT not initialized");
        return false;
    }
    
    // DHT22最小读取间隔为2秒
    unsigned long currentTime = millis();
    if (currentTime - g_lastReadTime < 2000) {
        if (temperature != NULL) *temperature = g_lastTemperature;
        if (humidity != NULL) *humidity = g_lastHumidity;
        return true;
    }
    
    uint8_t data[5];
    bool success = false;
    int retries = 0;
    
    while (!success && retries < DHT_MAX_RETRIES) {
        if (DHT_ReadRaw(data)) {
            float temp = DHT_ConvertTemperature(data);
            float hum = DHT_ConvertHumidity(data);
            
            // 数据有效性检查
            if (IsValidTemperature(temp) && IsValidHumidity(hum)) {
                if (temperature != NULL) *temperature = temp;
                if (humidity != NULL) *humidity = hum;
                
                g_lastTemperature = temp;
                g_lastHumidity = hum;
                g_lastReadTime = currentTime;
                success = true;
                DEBUG_PRINTF("DHT read: T=%.1fC, H=%.1f%%\n", temp, hum);
            } else {
                DEBUG_PRINTF("DHT invalid data: T=%.1f, H=%.1f\n", temp, hum);
            }
        }
        retries++;
        if (!success) delay(100);
    }
    
    return success;
}

static void DHT_Deinit(void) {
    g_dhtInitialized = false;
    DEBUG_PRINTLN("DHT22 deinitialized");
}

static const char* DHT_GetName(void) {
    return "DHT22 Temperature & Humidity Sensor";
}

// ==================== 全局实例 ====================

TempHumiditySensor_t g_dhtSensor = {
    .init = DHT_Init,
    .read = DHT_Read,
    .deinit = DHT_Deinit,
    .get_name = DHT_GetName
};
