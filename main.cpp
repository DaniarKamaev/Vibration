#include <Wire.h>
#include <TroykaIMU.h>
#include <WiFi.h>
#include <PubSubClient.h>

#define I2C_SDA 21
#define I2C_SCL 22

#define DEVICE_ID "1"
#define SSID ""
#define PASSWORD ""
#define MQTT_SERVER ""
#define MQTT_PORT 1883
#define MQTT_USER "admin"
#define MQTT_PASS "admin"
#define MQTT_TOPIC "topic"
#define LED_PIN 2

#define BATTERY_PIN 34
#define BATTERY_CHECK_INTERVAL 60000
#define BATTERY_MAX_VOLTAGE 4.2
#define BATTERY_MIN_VOLTAGE 3.3
#define ADC_REF_VOLTAGE 3.3
#define ADC_RESOLUTION 4095.0

#define SEND_INTERVAL 5000

#define STABLE_Y_MIN -1.0
#define STABLE_Y_MAX 0.0
#define STABLE_X_MIN -1.0
#define STABLE_X_MAX 1.0
#define STABLE_Z_MIN -10.0
#define STABLE_Z_MAX -9.0

#define MSG_OK "ok"
#define MSG_TRAIN_CLOSE "isclose"

Accelerometer accel;
WiFiClient espClient;
PubSubClient client(espClient);

struct DeviceState {
  float baseX, baseY, baseZ;
  bool calibrated;
  bool connected;
  bool currentState;
  int batteryLevel;
  unsigned long lastBatteryCheck;
  unsigned long lastSendTime;
  bool sensorAvailable;
};

DeviceState state = {0, 0, 0, false, false, true, 100, 0, 0, true};

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  
  Serial.print("\n[");
  Serial.print(DEVICE_ID);
  Serial.print("] ESP32 Pico D4 с батареей 3.7В\n");
  
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  
  Wire.begin(I2C_SDA, I2C_SCL, 100000);
  
  if (!initSensor()) {
    state.sensorAvailable = false;
    Serial.println("[ERROR] Датчик не найден! Проверьте подключение.");
  } else {
    accel.begin();
    state.sensorAvailable = true;
  }
  
  setupWiFi();
  client.setServer(MQTT_SERVER, MQTT_PORT);
  
  if (state.sensorAvailable) {
    calibrateSensor();
  }
  
  checkBattery();
  
  Serial.print("[");
  Serial.print(DEVICE_ID);
  Serial.println("] Готов");
}

bool initSensor() {
  Serial.print("[");
  Serial.print(DEVICE_ID);
  Serial.print("] Поиск датчика...");
  
  for (int i = 0; i < 3; i++) {
    Wire.beginTransmission(0x68);
    if (Wire.endTransmission() == 0) {
      Serial.println(" найден (0x68)");
      return true;
    }
    
    Wire.beginTransmission(0x69);
    if (Wire.endTransmission() == 0) {
      Serial.println(" найден (0x69)");
      return true;
    }
    
    delay(100);
  }
  
  Serial.println(" НЕ НАЙДЕН!");
  return false;
}

void loop() {
  if (!state.connected && WiFi.status() != WL_CONNECTED) {
    setupWiFi();
  }
  
  if (!client.connected()) {
    reconnectMQTT();
  }
  client.loop();
  
  if (state.sensorAvailable) {
    float x = accel.readAX();
    float y = accel.readAY();
    float z = accel.readAZ();
    
    if (!isnan(x) && !isnan(y) && !isnan(z) && (x != 0 || y != 0 || z != 0)) {
      bool currentState = isStable(x, y, z);
      
      if (currentState != state.currentState) {
        state.currentState = currentState;
        if (currentState) {
          digitalWrite(LED_PIN, LOW);
          Serial.print("[");
          Serial.print(DEVICE_ID);
          Serial.println("] На месте");
        } else {
          digitalWrite(LED_PIN, HIGH);
          Serial.print("[");
          Serial.print(DEVICE_ID);
          Serial.println("] Поезд близко!");
        }
      }
    } else {
      Serial.println("[WARN] Некорректные данные с датчика");
      if (!initSensor()) {
        state.sensorAvailable = false;
      }
    }
  } else {
    static unsigned long lastSensorCheck = 0;
    if (millis() - lastSensorCheck > 30000) {
      lastSensorCheck = millis();
      if (initSensor()) {
        state.sensorAvailable = true;
        accel.begin();
        calibrateSensor();
      }
    }
  }
  
  if (millis() - state.lastBatteryCheck > BATTERY_CHECK_INTERVAL) {
    checkBattery();
    state.lastBatteryCheck = millis();
  }
  
  if (millis() - state.lastSendTime >= SEND_INTERVAL) {
    sendCurrentState();
    state.lastSendTime = millis();
  }
  
  delay(100);
}

void setupWiFi() {
  Serial.print("[");
  Serial.print(DEVICE_ID);
  Serial.print("] Wi-Fi: ");
  Serial.print(SSID);
  
  WiFi.begin(SSID, PASSWORD);
  
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 15) {
    Serial.print(".");
    delay(500);
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    state.connected = true;
    Serial.print("\n[");
    Serial.print(DEVICE_ID);
    Serial.print("] IP: ");
    Serial.println(WiFi.localIP());
  } else {
    state.connected = false;
    Serial.println("\n[ERROR] Wi-Fi");
  }
}

void reconnectMQTT() {
  Serial.print("[");
  Serial.print(DEVICE_ID);
  Serial.print("] MQTT...");
  
  if (client.connect(DEVICE_ID, MQTT_USER, MQTT_PASS)) {
    Serial.println("OK");
  } else {
    Serial.print("ERROR ");
    Serial.println(client.state());
    delay(5000);
  }
}

void calibrateSensor() {
  Serial.print("[");
  Serial.print(DEVICE_ID);
  Serial.println("] Калибровка...");
  
  float sumX = 0, sumY = 0, sumZ = 0;
  int validReadings = 0;
  
  for (int i = 0; i < 50; i++) {
    float x = accel.readAX();
    float y = accel.readAY();
    float z = accel.readAZ();
    
    if (!isnan(x) && !isnan(y) && !isnan(z)) {
      sumX += x;
      sumY += y;
      sumZ += z;
      validReadings++;
    }
    
    delay(100);
  }
  
  if (validReadings > 10) {
    state.baseX = sumX / validReadings;
    state.baseY = sumY / validReadings;
    state.baseZ = sumZ / validReadings;
    state.calibrated = true;
    Serial.println("[OK] Калибровка завершена");
  } else {
    Serial.println("[ERROR] Недостаточно данных для калибровки");
  }
}

bool isStable(float x, float y, float z) {
  if (!state.calibrated) return false;
  
  bool yStable = (y >= STABLE_Y_MIN) && (y <= STABLE_Y_MAX);
  bool xStable = (x >= STABLE_X_MIN) && (x <= STABLE_X_MAX);
  bool zStable = (z >= STABLE_Z_MIN) && (z <= STABLE_Z_MAX);
  
  return yStable && xStable && zStable;
}

void sendCurrentState() {
  char fullMsg[20];
  
  if (state.currentState) {
    snprintf(fullMsg, sizeof(fullMsg), "%s|%s|%d", DEVICE_ID, MSG_OK, state.batteryLevel);
  } else {
    snprintf(fullMsg, sizeof(fullMsg), "%s|%s|%d", DEVICE_ID, MSG_TRAIN_CLOSE, state.batteryLevel);
  }
  
  if (client.connected()) {
    if (client.publish(MQTT_TOPIC, fullMsg)) {
      Serial.print("[");
      Serial.print(DEVICE_ID);
      Serial.print("] Отправка: ");
      Serial.println(fullMsg);
    } else {
      Serial.print("[");
      Serial.print(DEVICE_ID);
      Serial.print("] Ошибка отправки: ");
      Serial.println(fullMsg);
    }
  } else {
    Serial.print("[");
    Serial.print(DEVICE_ID);
    Serial.print("] Нет соединения MQTT, данные не отправлены: ");
    Serial.println(fullMsg);
  }
}

void checkBattery() {
  int rawSum = 0;
  for (int i = 0; i < 10; i++) {
    rawSum += analogRead(BATTERY_PIN);
    delay(10);
  }
  
  int rawValue = rawSum / 10;
  float voltage = (rawValue / ADC_RESOLUTION) * ADC_REF_VOLTAGE;
  
  voltage = constrain(voltage, BATTERY_MIN_VOLTAGE, BATTERY_MAX_VOLTAGE);
  
  int percent = calculateBatteryPercent(voltage);
  state.batteryLevel = percent;
  
  Serial.print("[");
  Serial.print(DEVICE_ID);
  Serial.print("] Батарея: ");
  Serial.print(voltage, 2);
  Serial.print("V (");
  Serial.print(percent);
  Serial.println("%)");
  
  if (percent < 15) {
    Serial.print("[");
    Serial.print(DEVICE_ID);
    Serial.println("] LOW BATTERY!");
  }
}

int calculateBatteryPercent(float voltage) {
  if (voltage >= 4.15) return 100;
  if (voltage >= 4.10) return 95;
  if (voltage >= 4.05) return 90;
  if (voltage >= 4.00) return 80;
  if (voltage >= 3.95) return 70;
  if (voltage >= 3.90) return 60;
  if (voltage >= 3.85) return 50;
  if (voltage >= 3.80) return 40;
  if (voltage >= 3.75) return 30;
  if (voltage >= 3.70) return 25;
  if (voltage >= 3.65) return 20;
  if (voltage >= 3.60) return 15;
  if (voltage >= 3.55) return 10;
  if (voltage >= 3.50) return 5;
  if (voltage >= 3.45) return 2;
  return 0;
}
