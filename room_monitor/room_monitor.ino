/*
 * ROOM MONITOR – PHASE 1 COMPLETE VERSION + HC-SR04 (PRESENCE DETECTION)
 * 
 * All improvements integrated:
 * - LittleFS for HTML
 * - NTP time sync
 * - Gas sensor calibration (automatic + manual)
 * - OpenWeather fetch on ESP32 (API key kept private)
 * - MQTT publishing 
 * - Telegram push notifications (gas spike, temp spike, daily weather, presence)
 * - TELEGRAM BOT POLLING (Send /status to check system)
 * - OTA updates with password
 * - Hardware watchdog (ESP32 core 3.x compatible)
 * - Full rich dashboard UI
 * - HC-SR04 Ultrasonic Sensor for presence detection with master toggle
 * - SENSOR ONLINE/OFFLINE HEALTH CHECKS
 */
 
// ========== DEBUG SWITCH ==========
#define DEBUG_SERIAL 1   // comment out to disable Serial prints

// ========== INCLUDES ==========
#include <DHT.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <PubSubClient.h>
#include <HTTPClient.h>
#include <Update.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <time.h>

// ========== OBJECTS ==========
WebServer server(80);
Preferences preferences;
WiFiClient espClient;
PubSubClient mqttClient(espClient);

// ========== PIN DEFS ==========
const uint8_t DHT_PIN = 32;
const uint8_t MQ_AO_PIN = 34;
const uint8_t ONBOARD_LED = 2;
const uint8_t TRIG_PIN = 5;   // HC-SR04 Trigger
const uint8_t ECHO_PIN = 18;  // HC-SR04 Echo

// ========== DHT ==========
#define DHTTYPE DHT22
DHT dht(DHT_PIN, DHTTYPE);

// ========== CONFIG VARIABLES (saved in NVS) ==========
String ssid = "";
String password = "";
String apiKey = "";
String city = "";
float tempOffset = 0.0;
bool ledEnabled = true;

// These credentials are generated on the first boot and printed to Serial.
// Do not expose them through the dashboard or any API response.
String adminUser = "admin";
String adminPassword = "";
String setupApPassword = "";

// MQTT
String mqttServer = "";
int mqttPort = 1883;
String mqttUser = "";
String mqttPass = "";
String mqttTopic = "env/node1";
bool mqttEnabled = false;

// Telegram
bool telegramEnabled = false;
String botToken = "";
String chatId = "";
bool notifyGasSpike = true;
bool notifyTempSpike = true;
bool notifyDailyWeather = true;
bool presenceEnabled = true;       // Master toggle for HC-SR04
bool notifyPresence = false;       // Toggle for Telegram presence push
float tempSpikeThreshold = 5.0;    // °C/min
float tempHighLimit = 35.0;        // absolute °C
float presenceDistThr = 100.0;     // cm (Trigger if distance is LESS than this)
int dailyWeatherHour = 8;          // 0-23

// ========== GAS SENSOR ==========
const float RL_VAL = 10.0;          // change to 1.0 if resistor is 102
const unsigned long CALIBRATION_WARMUP_MS = 180000; // 3 min
float currentR0 = 275.0f;
float currentRs = 0.0;
bool isCalibrated = false;
unsigned long calibrationStartTime = 0;
float calibrationRsSum = 0.0;
int calibrationSampleCount = 0;

// ========== SENSOR VALUES & HEALTH ==========
float currentTemp = 25.0;
float currentHum = 50.0;
float currentPPM = 0.0;
float currentDistance = 0.0; 
float prevAQ = 0.0;
float aqRateOfChange = 0;

bool dhtOnline = false;
bool mqOnline = false;
bool hcOnline = false;

bool rapidRiseAlarm = false;
bool presenceAlarm = false;
const float ROC_THRESHOLD = 50.0;
const int HYSTERESIS_COUNT = 3;
int alarmClearCounter = 0;

// ========== LIVE BUFFER (2 min) ==========
const int LIVE_SIZE = 60;
float liveTemp[LIVE_SIZE];
float liveHum[LIVE_SIZE];
float liveAQ[LIVE_SIZE];
int liveIndex = 0;
int liveCount = 0;

// ========== LOG BUFFER (24h) ==========
const int LOG_SIZE = 1440;
struct LogEntry {
  float temp;
  float hum;
  float aq;
  uint32_t timestamp;  // Unix epoch
};
LogEntry logBuffer[LOG_SIZE];
int logIndex = 0;
int logCount = 0;

// ========== OUTDOOR WEATHER CACHE ==========
String outdoorTemp = "--";
String outdoorCondition = "N/A";
String outdoorCity = "";

// ========== WIFI STATE MACHINE ==========
enum WiFiState { DISCONNECTED, CONNECTING, CONNECTED, AP_MODE };
WiFiState wifiState = DISCONNECTED;
unsigned long previousWiFiRetryMillis = 0;
int wifiRetryCount = 0;

// ========== TIMING & TELEGRAM POLLING ==========
const unsigned long SAMPLE_INTERVAL = 2000;
const unsigned long LOGGING_INTERVAL = 60000;
const unsigned long MQTT_INTERVAL = 30000;
const unsigned long WEATHER_INTERVAL = 600000; // 10 min
const unsigned long MQTT_RETRY_INTERVAL = 30000;
const unsigned long TEMP_ALERT_COOLDOWN = 15UL * 60UL * 1000UL;
const unsigned long PRESENCE_COOLDOWN = 60000; // 1 min cooldown for presence alerts
const unsigned long TELEGRAM_POLL_INTERVAL = 5000; // Poll for commands every 5s
const uint16_t DASHBOARD_VERSION = 7; // Incremented for Sensor Health UI Update

unsigned long previousSampleMillis = 0;
unsigned long previousLogMillis = 0;
unsigned long previousMqttMillis = 0;
unsigned long previousWeatherMillis = 0;
unsigned long previousMqttRetryMillis = 0;
unsigned long previousTelegramPollMillis = 0;
long telegramLastUpdateId = 0;

// ========== NTP ==========
bool timeSynced = false;

// ========== TELEGRAM ALARM COOLDOWN ==========
unsigned long lastGasAlarmSent = 0;
unsigned long lastTempAlarmSent = 0;
unsigned long lastPresenceAlarmSent = 0;
int lastDailyWeatherAttemptDay = -1;

// ========== OTA PASSWORD ==========
// ========== DEBUG MACRO ==========
#ifdef DEBUG_SERIAL
  #define DEBUG_PRINT(x) Serial.print(x)
  #define DEBUG_PRINTLN(x) Serial.println(x)
  #define DEBUG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
  #define DEBUG_PRINT(x)
  #define DEBUG_PRINTLN(x)
  #define DEBUG_PRINTF(...)
#endif

// ========== FORWARD DECLARATIONS ==========
float calculateCO2PPM(int rawADC, float temp, float hum);
String randomSecret();
String jsonEscape(const String& value);
String limitedArg(const char* name, size_t maxLength, bool trim = true);
bool requireAuth();
void startSetupAP();
void calibrateSensor();
bool sendTelegramMessage(const String& message);
void pollTelegram();
String urlencode(const String& str);
void fetchWeather();
void handleRoot();
void handleData();
void handleTrends();
void handleGetConfig();
void handleHealth();
void handleDownload();
void handleSave();
void handleSaveMqtt();
void handleSaveTelegram();
void handleSaveAdmin();
void handleReset();
void handleCalibrate();
void handleFetchWeather();
void handleUpdate();
void handleUpdateUpload();
void reconnectMQTT();
void publishMQTT(float t, float h, float aq, float d);
bool initLittleFS();
void writeDefaultHTML();
String formatTime(time_t t);

// ========== SETUP ==========
void setup() {
  Serial.begin(115200);
  
  // Watchdog (ESP32 core 3.x compatible)
  esp_task_wdt_config_t wdt_config = {
    .timeout_ms = 10000,
    .idle_core_mask = (1 << 0) | (1 << 1),
    .trigger_panic = true
  };
  esp_task_wdt_init(&wdt_config);
  esp_task_wdt_add(NULL);

  pinMode(ONBOARD_LED, OUTPUT);
  pinMode(MQ_AO_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  
  analogReadResolution(12);
  dht.begin();

  // LittleFS
  if (!initLittleFS()) {
    DEBUG_PRINTLN("LittleFS mount failed, formatting...");
    LittleFS.format();
    LittleFS.begin(true);
  }
  // Load preferences
  preferences.begin("config", false);
  if (!LittleFS.exists("/index.html") || preferences.getUInt("uiVersion", 0) != DASHBOARD_VERSION) {
    DEBUG_PRINTLN("Installing dashboard UI");
    writeDefaultHTML();
    preferences.putUInt("uiVersion", DASHBOARD_VERSION);
  }
  ssid = preferences.getString("ssid", "");
  password = preferences.getString("password", "");
  apiKey = preferences.getString("apikey", "");
  city = preferences.getString("city", "");
  tempOffset = preferences.getFloat("tempOffset", 0.0);
  ledEnabled = preferences.getBool("ledEn", true);

  adminUser = preferences.getString("adminUser", "admin");
  adminPassword = preferences.getString("adminPass", "");
  setupApPassword = preferences.getString("apPass", "");
  if (adminPassword == "") {
    adminPassword = randomSecret();
    preferences.putString("adminPass", adminPassword);
    Serial.println("Management password generated; record it:");
    Serial.println(adminPassword);
  }
  if (setupApPassword == "") {
    setupApPassword = randomSecret();
    preferences.putString("apPass", setupApPassword);
    Serial.println("Setup AP password generated; record it:");
    Serial.println(setupApPassword);
  }

  mqttServer = preferences.getString("mqttServer", "");
  mqttPort = preferences.getInt("mqttPort", 1883);
  mqttUser = preferences.getString("mqttUser", "");
  mqttPass = preferences.getString("mqttPass", "");
  mqttTopic = preferences.getString("mqttTopic", "env/node1");
  mqttEnabled = preferences.getBool("mqttEn", false);

  telegramEnabled = preferences.getBool("telegramEn", false);
  botToken = preferences.getString("botToken", "");
  chatId = preferences.getString("chatId", "");
  notifyGasSpike = preferences.getBool("notifyGas", true);
  notifyTempSpike = preferences.getBool("notifyTemp", true);
  notifyDailyWeather = preferences.getBool("notifyDaily", true);
  
  presenceEnabled = preferences.getBool("presEn", true);
  notifyPresence = preferences.getBool("notifyPres", false);
  presenceDistThr = preferences.getFloat("presDist", 100.0);
  
  tempSpikeThreshold = preferences.getFloat("tempSpikeThr", 5.0);
  tempHighLimit = preferences.getFloat("tempHighLimit", 35.0);
  dailyWeatherHour = preferences.getInt("dailyWeatherHour", 8);

  // WiFi
  wifiState = DISCONNECTED;
  if (ssid != "") {
    WiFi.mode(WIFI_STA);
    wifiState = CONNECTING;
    WiFi.begin(ssid.c_str(), password.c_str());
    DEBUG_PRINT("Connecting to WiFi...");
  } else {
    startSetupAP();
    wifiState = AP_MODE;
    DEBUG_PRINTLN("AP mode started (no SSID)");
  }

  // Nigeria / West Africa Time
  configTzTime("WAT-1", "pool.ntp.org", "time.nist.gov");
  DEBUG_PRINTLN("NTP started");

  // MQTT
  if (mqttEnabled && mqttServer != "") {
    mqttClient.setServer(mqttServer.c_str(), mqttPort);
    mqttClient.setSocketTimeout(5);
  }

  // Web server routes
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/trends", handleTrends);
  server.on("/getConfig", handleGetConfig);
  server.on("/health", handleHealth);
  server.on("/download", handleDownload);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/saveMqtt", HTTP_POST, handleSaveMqtt);
  server.on("/saveTelegram", HTTP_POST, handleSaveTelegram);
  server.on("/saveAdmin", HTTP_POST, handleSaveAdmin);
  server.on("/reset", HTTP_POST, handleReset);
  server.on("/calibrate", HTTP_POST, handleCalibrate);
  server.on("/fetchWeather", HTTP_POST, handleFetchWeather);
  server.on("/update", HTTP_POST, handleUpdate, handleUpdateUpload);
  server.begin();

  MDNS.begin("envnode");
  ArduinoOTA.setPassword(adminPassword.c_str());
  ArduinoOTA.begin();

  // init buffers
  for (int i=0; i<LOG_SIZE; i++) {
    logBuffer[i].temp = 0.0;
    logBuffer[i].hum = 0.0;
    logBuffer[i].aq = 400.0;
    logBuffer[i].timestamp = 0;
  }
  for (int i=0; i<LIVE_SIZE; i++) {
    liveTemp[i] = 0.0;
    liveHum[i] = 0.0;
    liveAQ[i] = 0.0;
  }

  // start calibration
  calibrationStartTime = millis();
  isCalibrated = false;
  DEBUG_PRINTLN("Sensor warm-up started (3 min)");

  if (apiKey != "" && city != "") {
    fetchWeather();
    previousWeatherMillis = millis();
  }
}

// ========== MAIN LOOP ==========
void loop() {
  esp_task_wdt_reset();
  server.handleClient();
  ArduinoOTA.handle();

  unsigned long now = millis();

  // ---- WiFi state machine ----
  switch (wifiState) {
    case DISCONNECTED:
      if (ssid != "") {
        wifiState = CONNECTING;
        WiFi.begin(ssid.c_str(), password.c_str());
        DEBUG_PRINTLN("WiFi reconnecting...");
      }
      break;
    case CONNECTING:
      if (WiFi.status() == WL_CONNECTED) {
        wifiState = CONNECTED;
        wifiRetryCount = 0;
        DEBUG_PRINTLN("WiFi connected");
        MDNS.begin("envnode");
      } else if (now - previousWiFiRetryMillis > 30000) {
        previousWiFiRetryMillis = now;
        wifiRetryCount++;
        if (wifiRetryCount > 5) {
          startSetupAP();
          wifiState = AP_MODE;
          DEBUG_PRINTLN("WiFi fail, switched to AP mode");
        } else {
          WiFi.reconnect();
          DEBUG_PRINTLN("Retrying WiFi...");
        }
      }
      break;
    case CONNECTED:
      if (WiFi.status() != WL_CONNECTED) {
        wifiState = DISCONNECTED;
        DEBUG_PRINTLN("WiFi lost");
      }
      break;
    case AP_MODE:
      if (ssid != "" && now - previousWiFiRetryMillis > 30000) {
        previousWiFiRetryMillis = now;
        WiFi.begin(ssid.c_str(), password.c_str());
        wifiState = CONNECTING;
      }
      break;
  }

  // ---- MQTT ----
  if (mqttEnabled && wifiState == CONNECTED) {
    if (!mqttClient.connected() && now - previousMqttRetryMillis >= MQTT_RETRY_INTERVAL) {
      previousMqttRetryMillis = now;
      reconnectMQTT();
    }
    mqttClient.loop();
  }

  // ---- NTP sync check ----
  if (!timeSynced && wifiState == CONNECTED) {
    time_t now_ts = time(nullptr);
    if (now_ts > 1000000) {
      timeSynced = true;
      DEBUG_PRINTLN("NTP time synced");
    }
  }

  // ---- Sensor sampling (every 2s) ----
  if (now - previousSampleMillis >= SAMPLE_INTERVAL) {
    previousSampleMillis = now;

    // LED blink
    if (ledEnabled && !rapidRiseAlarm) {
      digitalWrite(ONBOARD_LED, !digitalRead(ONBOARD_LED));
    } else if (!ledEnabled && !rapidRiseAlarm) {
      digitalWrite(ONBOARD_LED, LOW);
    }

    // Read DHT
    float h = dht.readHumidity();
    float t = dht.readTemperature();
    dhtOnline = (!isnan(t) && !isnan(h));
    if (dhtOnline) {
      currentTemp = t + tempOffset;
      currentHum = h;
    }

    // Read HC-SR04 (Ultrasonic Distance) ONLY if enabled
    if (presenceEnabled) {
      digitalWrite(TRIG_PIN, LOW);
      delayMicroseconds(2);
      digitalWrite(TRIG_PIN, HIGH);
      delayMicroseconds(10);
      digitalWrite(TRIG_PIN, LOW);
      long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30ms timeout
      
      hcOnline = (duration > 0);
      if (hcOnline) {
        currentDistance = (duration * 0.0343) / 2.0;
        // Check Presence Threshold 
        if (currentDistance > 0.0 && currentDistance <= presenceDistThr) {
          presenceAlarm = true;
        } else {
          presenceAlarm = false;
        }
      } else {
        currentDistance = 0.0;
        presenceAlarm = false;
      }
    } else {
      hcOnline = false;
      currentDistance = 0.0;
      presenceAlarm = false;
    }

    // Read gas
    int rawGas = analogRead(MQ_AO_PIN);
    mqOnline = (rawGas >= 5 && rawGas <= 4090); // Health check bounds
    
    if (mqOnline) {
      currentPPM = calculateCO2PPM(rawGas, currentTemp, currentHum);

      // Calibration logic
      if (!isCalibrated) {
        if (now - calibrationStartTime < CALIBRATION_WARMUP_MS) {
          calibrationRsSum += currentRs;
          calibrationSampleCount++;
        } else {
          if (calibrationSampleCount > 0) {
            float avgRs = calibrationRsSum / calibrationSampleCount;
            currentR0 = avgRs / 3.6;   
            if (currentR0 < 1.0) currentR0 = 275.0;
          }
          isCalibrated = true;
          prevAQ = currentPPM; 
          DEBUG_PRINT("Calibration done. R0 = "); DEBUG_PRINTLN(currentR0);
        }
      } else {
        // Alarm detection
        float diff = currentPPM - prevAQ;
        aqRateOfChange = diff / (SAMPLE_INTERVAL / 60000.0);
        if (!rapidRiseAlarm) {
          if (aqRateOfChange > ROC_THRESHOLD) {
            rapidRiseAlarm = true;
            alarmClearCounter = 0;
            if (ledEnabled) digitalWrite(ONBOARD_LED, HIGH);
          }
        } else {
          // Clear only after several genuinely calm readings
          if (aqRateOfChange < (ROC_THRESHOLD * 0.5f)) {
            alarmClearCounter++;
            if (alarmClearCounter > HYSTERESIS_COUNT) {
              rapidRiseAlarm = false;
              if (ledEnabled) digitalWrite(ONBOARD_LED, LOW);
            }
          } else {
            alarmClearCounter = 0;
          }
        }
        prevAQ = currentPPM;
      }
    }

    // Save to live buffer
    liveTemp[liveIndex] = currentTemp;
    liveHum[liveIndex] = currentHum;
    liveAQ[liveIndex] = currentPPM;
    liveIndex = (liveIndex + 1) % LIVE_SIZE;
    if (liveCount < LIVE_SIZE) liveCount++;
  }

  // ---- Logging (every minute) ----
  if (now - previousLogMillis >= LOGGING_INTERVAL) {
    previousLogMillis = now;
    logBuffer[logIndex].temp = currentTemp;
    logBuffer[logIndex].hum = currentHum;
    logBuffer[logIndex].aq = currentPPM;
    logBuffer[logIndex].timestamp = time(nullptr);
    logIndex = (logIndex + 1) % LOG_SIZE;
    if (logCount < LOG_SIZE) logCount++;
  }

  // ---- MQTT publish (every 30s) ----
  if (mqttEnabled && wifiState == CONNECTED && (now - previousMqttMillis > MQTT_INTERVAL)) {
    previousMqttMillis = now;
    if (mqttClient.connected()) {
      publishMQTT(currentTemp, currentHum, currentPPM, currentDistance);
    }
  }

  // ---- Weather fetch (every 10 min) ----
  if (apiKey != "" && city != "" && wifiState == CONNECTED) {
    if (now - previousWeatherMillis > WEATHER_INTERVAL) {
      previousWeatherMillis = now;
      fetchWeather();
    }
  }
  
  // ---- Telegram Incoming Command Polling (every 5s) ----
  if (telegramEnabled && wifiState == CONNECTED && timeSynced) {
    if (now - previousTelegramPollMillis >= TELEGRAM_POLL_INTERVAL) {
      previousTelegramPollMillis = now;
      pollTelegram();
    }
  }

  // ---- Telegram Alert Notifications ----
  if (telegramEnabled && wifiState == CONNECTED && timeSynced) {
    // Gas spike
    if (mqOnline && notifyGasSpike && rapidRiseAlarm) {
      if (now - lastGasAlarmSent > 60000) { 
        String msg = "🚨 <b>Gas Spike Detected!</b>\n";
        msg += "CO₂: " + String(currentPPM, 0) + " ppm\n";
        msg += "Rate: " + String(aqRateOfChange, 1) + " ppm/min";
        lastGasAlarmSent = now;
        sendTelegramMessage(msg);
      }
    }
    
    // Presence Alert
    if (hcOnline && presenceEnabled && notifyPresence && presenceAlarm) {
      if (now - lastPresenceAlarmSent >= PRESENCE_COOLDOWN) { 
        String msg = "🚶 <b>Presence Detected!</b>\n";
        msg += "Distance: " + String(currentDistance, 1) + " cm\n";
        msg += "Threshold: " + String(presenceDistThr, 1) + " cm";
        if (sendTelegramMessage(msg)) lastPresenceAlarmSent = now;
      }
    }

    // Temperature spike (checked every minute)
    if (dhtOnline && notifyTempSpike) {
      static float lastTemp = currentTemp;
      static unsigned long lastTempCheck = millis();
      if (now - lastTempCheck >= 60000) {
        float delta = currentTemp - lastTemp;
        if ((abs(delta) > tempSpikeThreshold || currentTemp > tempHighLimit) &&
            now - lastTempAlarmSent >= TEMP_ALERT_COOLDOWN) {
          String msg = "🌡️ <b>Temperature Alert!</b>\n";
          msg += "Current: " + String(currentTemp, 1) + "°C\n";
          if (abs(delta) > tempSpikeThreshold) 
            msg += "Change: " + String(delta, 1) + "°C in 1 min\n";
          if (currentTemp > tempHighLimit)
            msg += "Exceeds limit: " + String(tempHighLimit, 1) + "°C";
          if (sendTelegramMessage(msg)) lastTempAlarmSent = now;
        }
        lastTemp = currentTemp;
        lastTempCheck = now;
      }
    }

    // Daily weather summary
    if (notifyDailyWeather) {
      time_t now_ts = time(nullptr);
      struct tm* timeinfo = localtime(&now_ts);
      if (timeinfo->tm_hour == dailyWeatherHour && timeinfo->tm_min < 5) {
        if (lastDailyWeatherAttemptDay != timeinfo->tm_mday) {
          lastDailyWeatherAttemptDay = timeinfo->tm_mday;
          String msg = "☀️ <b>Daily Weather Summary</b>\n";
          msg += "Indoor: " + (dhtOnline ? String(currentTemp, 1) + "°C, " + String(currentHum, 1) + "% RH, " : "Temp/Hum Offline, ");
          msg += "CO₂: " + (mqOnline ? String(currentPPM, 0) + " ppm\n" : "Offline\n");
          if (outdoorTemp != "--") {
            msg += "Outdoor: " + outdoorTemp + "°C, " + outdoorCondition;
          } else {
            msg += "Outdoor: Not available";
          }
          sendTelegramMessage(msg);
        }
      }
    }
  }
}

// ========== GAS SENSOR CALCULATION ==========
float calculateCO2PPM(int rawADC, float temp, float hum) {
  if (rawADC < 10) {
    DEBUG_PRINTLN("MQ-135: very low ADC reading; reporting live estimate.");
  }
  if (rawADC < 1) rawADC = 1; 
  float espVoltage = (rawADC / 4095.0) * 3.3;
  if (espVoltage < 0.01) espVoltage = 0.01;
  float trueSensorVoltage = espVoltage * 1.5;   // divider 1.5x
  currentRs = ((5.0 - trueSensorVoltage) * RL_VAL) / trueSensorVoltage;
  
  float compFactor = 1.0;
  if (temp > -20 && hum > 0 && temp < 80) {
    compFactor = 1.0 + 0.015 * (temp - 20.0) + 0.005 * (hum - 33.0);
  }
  float compRs = currentRs / compFactor;
  float ratio = compRs / currentR0;
  float ppm = 110.47 * pow(ratio, -2.862);
  
  if (isnan(ppm) || isinf(ppm) || ppm < 0.0) ppm = 0.0;
  if (ppm > 5000.0) ppm = 5000.0;
  return ppm;
}

String randomSecret() {
  char value[17];
  snprintf(value, sizeof(value), "%08lx%08lx", (unsigned long)esp_random(), (unsigned long)esp_random());
  return String(value);
}

String jsonEscape(const String& value) {
  String result;
  result.reserve(value.length() + 8);
  for (size_t i = 0; i < value.length(); ++i) {
    char c = value[i];
    switch (c) {
      case '\\': result += "\\\\"; break;
      case '\"': result += "\\\""; break;
      case '\n': result += "\\n"; break;
      case '\r': result += "\\r"; break;
      case '\t': result += "\\t"; break;
      default:
        if ((uint8_t)c < 0x20) { char escaped[7]; snprintf(escaped, sizeof(escaped), "\\u%04x", (uint8_t)c); result += escaped; }
        else result += c;
    }
  }
  return result;
}

String limitedArg(const char* name, size_t maxLength, bool trim) {
  String value = server.arg(name);
  if (trim) value.trim();
  if (value.length() > maxLength) value.remove(maxLength);
  return value;
}

bool requireAuth() {
  if (server.authenticate(adminUser.c_str(), adminPassword.c_str())) return true;
  server.requestAuthentication(BASIC_AUTH, "EnvNode management");
  return false;
}

void startSetupAP() {
  WiFi.mode(WIFI_AP_STA);
  String name = "EnvNode-" + String((uint32_t)(ESP.getEfuseMac() & 0xFFFFFF), HEX);
  WiFi.softAP(name.c_str(), setupApPassword.c_str());
  DEBUG_PRINT("Setup AP: "); DEBUG_PRINTLN(name);
}

// ========== CALIBRATION TRIGGER ==========
void calibrateSensor() {
  isCalibrated = false;
  calibrationStartTime = millis();
  calibrationRsSum = 0.0;
  calibrationSampleCount = 0;
  DEBUG_PRINTLN("Calibration restarted");
}

// ========== TELEGRAM SEND & POLL ==========
bool sendTelegramMessage(const String& message) {
  if (!telegramEnabled || botToken == "" || chatId == "") return false;
  HTTPClient http;
  String url = "https://api.telegram.org/bot" + botToken + "/sendMessage";
  http.setConnectTimeout(5000);
  http.setTimeout(5000);
  http.begin(url);
  http.addHeader("Content-Type", "application/x-www-form-urlencoded");
  String payload = "chat_id=" + chatId + "&text=" + urlencode(message) + "&parse_mode=HTML";
  esp_task_wdt_reset();
  int httpCode = http.POST(payload);
  esp_task_wdt_reset();
  http.end();
  return (httpCode == 200);
}

void pollTelegram() {
  if (!telegramEnabled || botToken == "" || chatId == "") return;
  HTTPClient http;
  String url = "https://api.telegram.org/bot" + botToken + "/getUpdates?limit=1&offset=" + String(telegramLastUpdateId + 1);
  http.setConnectTimeout(3000);
  http.setTimeout(3000);
  http.begin(url);
  esp_task_wdt_reset();
  int httpCode = http.GET();
  esp_task_wdt_reset();
  
  if (httpCode == 200) {
    String payload = http.getString();
    
    // Parse update_id
    int updateIdx = payload.indexOf("\"update_id\":");
    if (updateIdx > 0) {
      int start = updateIdx + 12;
      int end = payload.indexOf(",", start);
      if (end < 0) end = payload.indexOf("}", start);
      long currentUpdateId = payload.substring(start, end).toInt();

      // Check for chat id to ensure security
      int chatIdx = payload.indexOf("\"chat\":{\"id\":");
      if (chatIdx > 0) {
         int cStart = chatIdx + 13;
         int cEnd = payload.indexOf(",", cStart);
         String msgChatId = payload.substring(cStart, cEnd);

         // Extract message text
         int textIdx = payload.indexOf("\"text\":\"");
         if (textIdx > 0) {
           int tStart = textIdx + 8;
           int tEnd = payload.indexOf("\"", tStart);
           String text = payload.substring(tStart, tEnd);

           // Process "/status" command if it is from the correct owner
           if (msgChatId == chatId && text.startsWith("/status")) {
              String msg = "📊 <b>System Status</b>\n";
              msg += "🌡️ Temp: " + String(dhtOnline ? String(currentTemp, 1) + "°C" : "Offline") + "\n";
              msg += "💧 Hum: " + String(dhtOnline ? String(currentHum, 1) + "%" : "Offline") + "\n";
              msg += "🌬️ CO₂ eq: " + String(mqOnline ? String(currentPPM, 0) + " ppm" : "Offline") + "\n";
              if (presenceEnabled) {
                 msg += "📏 Dist: " + String(hcOnline ? String(currentDistance, 1) + " cm" : "Offline / Timeout") + "\n";
              } else {
                 msg += "📏 Dist: Disabled\n";
              }
              if (outdoorTemp != "--") msg += "🌍 Out: " + outdoorTemp + "°C, " + outdoorCondition;
              sendTelegramMessage(msg);
           }
         }
      }
      telegramLastUpdateId = currentUpdateId; 
    }
  }
  http.end();
}

String urlencode(const String& str) {
  const char* hex = "0123456789ABCDEF";
  String encoded;
  encoded.reserve(str.length() * 3);
  for (size_t i = 0; i < str.length(); ++i) {
    uint8_t c = (uint8_t)str[i];
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.' || c == '~') encoded += (char)c;
    else { encoded += '%'; encoded += hex[c >> 4]; encoded += hex[c & 0x0F]; }
  }
  return encoded;
}

// ========== OPENWEATHER FETCH ==========
void fetchWeather() {
  if (apiKey == "" || city == "") return;
  if (WiFi.status() != WL_CONNECTED) return;
  HTTPClient http;
  String url = "https://api.openweathermap.org/data/2.5/weather?q=" + urlencode(city) + "&units=metric&appid=" + urlencode(apiKey);
  http.setConnectTimeout(5000);
  http.setTimeout(5000);
  http.begin(url);
  esp_task_wdt_reset();
  int code = http.GET();
  esp_task_wdt_reset();
  if (code == 200) {
    String payload = http.getString();
    int idxTemp = payload.indexOf("\"temp\":");
    if (idxTemp > 0) {
      int start = payload.indexOf(":", idxTemp) + 1;
      int end = payload.indexOf(",", start);
      if (end < 0) end = payload.indexOf("}", start);
      if (end > start) outdoorTemp = payload.substring(start, end);
    }
    int idxDesc = payload.indexOf("\"description\":\"");
    if (idxDesc > 0) {
      int start = idxDesc + 15;
      int end = payload.indexOf("\"", start);
      if (end > start) outdoorCondition = payload.substring(start, end);
    }
    int idxName = payload.indexOf("\"name\":\"");
    if (idxName > 0) {
      int start = idxName + 7;
      int end = payload.indexOf("\"", start);
      if (end > start) outdoorCity = payload.substring(start, end);
    }
    DEBUG_PRINTLN("Weather updated");
  } else {
    DEBUG_PRINT("Weather fetch error: "); DEBUG_PRINTLN(code);
  }
  http.end();
}

// ========== LITTLEFS & HTML ==========
bool initLittleFS() {
  return LittleFS.begin(true);
}

void writeDefaultHTML() {
  File file = LittleFS.open("/index.html", "w");
  if (!file) {
    DEBUG_PRINTLN("Failed to create index.html");
    return;
  }

  // ----- FULL DASHBOARD HTML -----
  const char* html = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Nerdard Room</title>
  <style>
    :root { --bg: #f1f5f9; --card: #ffffff; --text: #0f172a; --muted: #64748b; --border: #e2e8f0; 
            --red: #ef4444; --blue: #3b82f6; --green: #10b981; --yellow: #f59e0b; }
    body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; background: var(--bg); color: var(--text); margin: 0; padding: 20px; }
    .container { max-width: 1000px; margin: 0 auto; }
    
    .header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 1.5rem; }
    .header-copy h1 { margin: 0; font-size: clamp(1.5rem, 4vw, 2.1rem); }
    .header-copy p { margin: .35rem 0 0; color: var(--muted); }
    .status-row { display:flex; flex-wrap:wrap; gap:.5rem; justify-content:flex-end; }
    .tabs { display: flex; gap: 10px; margin-bottom: 1.5rem; border-bottom: 2px solid var(--border); }
    .tab-btn { padding: 10px 20px; border: none; background: none; cursor: pointer; font-weight: 600; color: var(--muted); border-bottom: 3px solid transparent; }
    .tab-btn.active { color: var(--blue); border-bottom-color: var(--blue); }
    .tab-content { display: none; }
    .tab-content.active { display: block; }
    
    .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(200px, 1fr)); gap: 1.25rem; margin-bottom: 1.5rem; }
    .card { background: var(--card); padding: 1.5rem; border-radius: 1rem; box-shadow: 0 4px 6px -1px rgb(0 0 0 / 0.05); border: 1px solid var(--border); position: relative; }
    .card.clickable { cursor: pointer; transition: transform 0.2s; }
    .card.clickable:hover { transform: translateY(-3px); border-color: var(--blue); }
    
    .label { font-size: 0.75rem; color: var(--muted); font-weight: 700; text-transform: uppercase; letter-spacing: 0.05em; }
    .value { font-size: 2.25rem; font-weight: 800; margin: 0.5rem 0; line-height: 1; }
    .unit { font-size: 1rem; color: var(--muted); font-weight: 500; }
    .sub-val { font-size: 0.85rem; color: var(--muted); margin-top: 5px; transition: color 0.3s;}
    
    .badge { display: inline-block; padding: 4px 8px; border-radius: 6px; font-size: 0.75rem; font-weight: 700; }
    .bg-green { background: #dcfce7; color: #166534; }
    .bg-red { background: #fee2e2; color: #991b1b; }
    .bg-yellow { background: #fef3c7; color: #b45309; }
    
    canvas { width: 100%; height: 260px; display: block; }
    
    table { width: 100%; border-collapse: collapse; font-size: 0.9rem; }
    th, td { text-align: left; padding: 12px; border-bottom: 1px solid var(--border); }
    th { color: var(--muted); font-weight: 600; }
    
    input[type="text"], input[type="password"], input[type="number"], select { width: 100%; padding: 10px; margin: 8px 0 20px; border: 1px solid var(--border); border-radius: 6px; box-sizing: border-box; }
    input[type="file"] { margin: 8px 0 20px; }
    button { width: 100%; padding: 12px; background: var(--blue); color: white; border: none; border-radius: 6px; font-weight: 600; cursor: pointer; }
    button.secondary { background: var(--muted); }
    button.danger { background: var(--red); }
    
    .modal { display: none; position: fixed; top: 0; left: 0; width: 100%; height: 100%; background: rgba(0,0,0,0.5); z-index: 1000; justify-content: center; align-items: center; }
    .modal-content { background: white; padding: 2rem; border-radius: 1rem; max-width: 500px; width: 90%; position: relative; }
    .close { position: absolute; top: 15px; right: 20px; font-size: 1.5rem; cursor: pointer; color: var(--muted); }
    
    .legend { display: flex; justify-content: center; gap: 1.5rem; margin-bottom: 0.75rem; font-size: 0.85rem; font-weight: 600; color: var(--muted); }
    .dot { display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 5px; }
    .hint { color: var(--muted); font-size: .85rem; margin: -12px 0 18px; }
    .notice { border-left: 4px solid var(--blue); background: #eff6ff; padding: 12px; border-radius: 6px; color: #1e3a8a; font-size: .9rem; margin-bottom: 18px; }
    @media (max-width: 600px) { body { padding: 12px; } .header { align-items:flex-start; gap:12px; flex-direction:column; } .status-row { justify-content:flex-start; } .tabs { overflow-x:auto; } .tab-btn { padding:10px 14px; white-space:nowrap; } .card { padding:1rem; } }
  </style>
</head>
<body>
  <div class="container">
    <div class="header">
      <div class="header-copy"><h1>Room Monitor</h1><p>Indoor comfort and gas-trend monitoring</p></div>
      <div class="status-row"><div id="sensorBadge" class="badge bg-green">Sensors: Active</div><div id="wifiBadge" class="badge bg-green">WiFi: --</div></div>
    </div>

    <div class="tabs">
      <button class="tab-btn active" onclick="showTab('dashboard', event)">Dashboard</button>
      <button class="tab-btn" onclick="showTab('settings', event)">Settings</button>
      <button class="tab-btn" onclick="showTab('health', event)">System Health</button>
    </div>

    <!-- DASHBOARD TAB -->
    <div id="dashboard" class="tab-content active">
      <div class="grid">
        <div class="card">
          <div class="label">🌡️ Temperature</div>
          <div class="value" id="valTemp">--<span class="unit">°C</span></div>
          <div class="sub-val" id="recTemp">Active</div>
        </div>
        <div class="card">
          <div class="label">💧 Humidity</div>
          <div class="value" id="valHum">--<span class="unit">%</span></div>
          <div class="sub-val" id="recHum">Relative</div>
        </div>
        <div class="card">
          <div class="label" id="outdoorLabel">🌍 Outdoor</div>
          <div class="value" id="valWeather">--<span class="unit">°C</span></div>
          <div class="sub-val" id="condWeather" style="text-transform: capitalize;">Waiting for data...</div>
        </div>
        
        <div class="card">
          <div class="label">🚶 Presence / Distance</div>
          <div class="value" id="valDist">--<span class="unit">cm</span></div>
          <div class="sub-val" id="recDist">HC-SR04 Ultrasonic</div>
          <div id="distAlarmBadge" style="display:none; position:absolute; top:12px; right:12px;" class="badge bg-yellow">PRESENCE</div>
        </div>
        
        <div class="card clickable" id="aqCard" onclick="openGasModal()">
          <div class="label">🌬️ Gas Trend (MQ-135)</div>
          <div class="value" id="valAQ">--<span class="unit">ppm</span></div>
          <div class="sub-val" id="aqStatus">Estimated CO₂ equivalent</div>
          <div id="alarmBadge" style="display:none; position:absolute; top:12px; right:12px;" class="badge bg-red">ALARM</div>
        </div>
      </div>

      <div class="card" style="margin-bottom: 1.5rem; padding: 1.25rem;">
        <div class="label" style="margin-bottom:.75rem;">Live trend · last 2 minutes</div>
        <div class="legend">
          <div><span class="dot" style="background:var(--red);"></span>Temp (°C)</div>
          <div><span class="dot" style="background:var(--blue);"></span>Humidity (%)</div>
          <div><span class="dot" style="background:var(--green);"></span>Gas trend (eCO₂ ppm)</div>
        </div>
        <canvas id="mainGraph" width="900" height="260"></canvas>
      </div>

      <div class="card" style="margin-bottom: 1.5rem; padding: 1.25rem;">
        <div class="label" style="margin-bottom:.75rem;">Long-term trend · up to 24 hours since boot</div>
        <div class="legend">
          <div><span class="dot" style="background:var(--red);"></span>Temp (°C)</div>
          <div><span class="dot" style="background:var(--blue);"></span>Humidity (%)</div>
          <div><span class="dot" style="background:var(--green);"></span>Gas trend (eCO₂ ppm)</div>
        </div>
        <canvas id="trendGraph" width="900" height="260"></canvas>
        <p class="hint" id="trendStatus">Collecting one reading per minute…</p>
      </div>
      
      <div style="display: flex; gap: 10px; justify-content: flex-end;">
        <button class="secondary" style="width: auto;" onclick="downloadCSV()">⬇️ Download CSV Log (24h)</button>
        <button class="secondary" style="width: auto;" onclick="fetchWeatherManually()">🔄 Refresh Weather</button>
      </div>
    </div>

    <!-- SETTINGS TAB -->
    <div id="settings" class="tab-content">
      <div class="card">
        <h3>Hardware & Configuration</h3>
        <div class="notice">This dashboard is password-protected. Blank secret fields keep their saved value; secrets are never displayed after saving.</div>
        <form action="/save" method="POST">
          <label>Wi-Fi SSID</label><input type="text" name="ssid" id="setSsid">
          <label>Wi-Fi Password</label><input type="password" name="password" placeholder="Leave blank to keep">
          
          <label>Onboard LED Activity</label>
          <select name="ledEn" id="setLedEn">
            <option value="1">Enabled (Blinks on read, solid on alarm)</option>
            <option value="0">Disabled (Always off)</option>
          </select>
          
          <label>OpenWeather API Key</label><input type="password" name="apikey" id="setApi" placeholder="Leave blank to keep saved key">
          <label>City</label><input type="text" name="city" id="setCity">
          <label>Temp Offset (°C)</label><input type="number" step="0.1" name="tempOffset" id="setOffset">
          <button type="submit">Save & Reboot</button>
        </form>
      </div>
      <br>
      <div class="card">
        <h3>MQTT Configuration</h3>
        <form action="/saveMqtt" method="POST">
          <label>Enable MQTT</label>
          <select name="mqttEn" id="setMqttEn">
            <option value="0">Disabled</option>
            <option value="1">Enabled</option>
          </select>
          <label>Broker IP/URL</label><input type="text" name="mqttServer" id="setMqttHost">
          <label>Port</label><input type="number" name="mqttPort" id="setMqttPort">
          <label>Username (Optional)</label><input type="text" name="mqttUser" id="setMqttUser">
          <label>Password (Optional)</label><input type="password" name="mqttPass" id="setMqttPass" placeholder="Leave blank to keep saved password">
          <label>Topic Prefix</label><input type="text" name="mqttTopic" id="setMqttTopic">
          <button type="submit" class="secondary">Save MQTT</button>
        </form>
      </div>
      <br>
      <div class="card">
        <h3>📱 Telegram Notifications</h3>
        <p class="hint">Send <b>/status</b> to the bot at any time to receive instant sensor readings.</p>
        <form action="/saveTelegram" method="POST">
          <label>Enable Telegram Alerts & Bot Polling</label>
          <select name="telegramEn" id="setTelegramEn">
            <option value="0">Disabled</option>
            <option value="1">Enabled</option>
          </select>
          <label>Bot Token</label><input type="password" name="botToken" id="setBotToken" placeholder="Leave blank to keep saved token">
          <label>Chat ID</label><input type="text" name="chatId" id="setChatId" placeholder="123456789">
          <hr>
          
          <label>Enable Presence Detection (Turns on/off HC-SR04 entirely)</label>
          <select name="presEn" id="setPresEn"><option value="0">No</option><option value="1">Yes</option></select>
          
          <label>Push Telegram Alert for Presence</label>
          <select name="notifyPresence" id="setNotifyPresence"><option value="0">No</option><option value="1">Yes</option></select>
          
          <label>Presence Detection Distance (cm) - Triggers when object is closer than this</label>
          <input type="number" step="0.5" name="presenceDist" id="setPresenceDist">
          
          <hr>
          
          <label>Notify Gas Spike</label>
          <select name="notifyGas" id="setNotifyGas"><option value="0">No</option><option value="1">Yes</option></select>
          <label>Notify Temp Spike</label>
          <select name="notifyTemp" id="setNotifyTemp"><option value="0">No</option><option value="1">Yes</option></select>
          <label>Temperature Spike Threshold (°C/min)</label>
          <input type="number" step="0.5" name="tempSpikeThr" id="setTempSpikeThr">
          <label>Temperature High Limit (°C)</label>
          <input type="number" step="0.5" name="tempHighLimit" id="setTempHighLimit">
          <label>Notify Daily Weather</label>
          <select name="notifyDaily" id="setNotifyDaily"><option value="0">No</option><option value="1">Yes</option></select>
          <label>Daily Weather Hour (0-23)</label>
          <input type="number" min="0" max="23" name="dailyWeatherHour" id="setDailyWeatherHour">
          <button type="submit" class="secondary">Save Telegram Settings</button>
        </form>
        <button onclick="fetch('/calibrate',{method:'POST'}).then(()=>alert('Calibration started!'))" style="margin-top:10px;">Recalibrate Gas Sensor</button>
      </div>
      <br>
      <div class="card">
        <h3>Management Password</h3>
        <p class="hint">Use at least 12 characters. Changing it also changes the Arduino OTA password.</p>
        <form action="/saveAdmin" method="POST">
          <label>Current Password</label><input type="password" name="currentPassword" required autocomplete="current-password">
          <label>New Password</label><input type="password" name="newPassword" minlength="12" required autocomplete="new-password">
          <button type="submit" class="secondary">Change Management Password</button>
        </form>
      </div>
    </div>

    <!-- HEALTH TAB -->
    <div id="health" class="tab-content">
      <div class="card">
        <h3>System Diagnostics</h3>
        <table>
          <tr><th>Metric</th><th>Value</th></tr>
          <tr><td>Uptime</td><td id="hUptime">--</td></tr>
          <tr><td>Free Heap</td><td id="hHeap">--</td></tr>
          <tr><td>Reset Reason</td><td id="hReset">--</td></tr>
          <tr><td>Gas Sensor ADC</td><td id="hGasRaw">--</td></tr>
          <tr><td>Gas R0 Baseline</td><td id="hGasR0">--</td></tr>
          <tr><td>Time Synced</td><td id="hTimeSynced">--</td></tr>
        </table>
        
        <hr style="border:0; border-top:1px solid var(--border); margin: 25px 0;">
        
        <h3>Firmware Update (Web OTA)</h3>
        <form method="POST" action="/update" enctype="multipart/form-data" id="otaForm">
          <input type="file" name="update" accept=".bin" required>
          <button type="submit" class="secondary">Upload & Flash .bin</button>
        </form>

        <hr style="border:0; border-top:1px solid var(--border); margin: 25px 0;">
        <button class="danger" onclick="factoryReset()">Factory Reset</button>
      </div>
    </div>
  </div>

  <!-- GAS MODAL -->
  <div id="gasModal" class="modal" onclick="if(event.target===this) closeGasModal()">
    <div class="modal-content">
      <span class="close" onclick="closeGasModal()">&times;</span>
      <h2>🌬️ Air Quality Details</h2>
      <p>Sensor: <strong>MQ-135</strong></p>
      <p>MQ-135 readings are a relative gas/VOC trend and an estimated CO₂ equivalent—not a laboratory CO₂ measurement.</p>
      <hr style="border:0; border-top:1px solid var(--border); margin: 15px 0;">
      <h3>Detectable Gases:</h3>
      <ul style="line-height: 1.6;">
        <li>🏭 <strong>CO₂</strong> & Ammonia (NH₃)</li>
        <li>🚬 <strong>Smoke</strong> & Particulates</li>
        <li>🍺 <strong>Alcohol</strong> & Solvents</li>
      </ul>
    </div>
  </div>

  <script>
    // ----- Tabs -----
    function showTab(id, evt) {
      document.querySelectorAll('.tab-content').forEach(el => el.classList.remove('active'));
      document.querySelectorAll('.tab-btn').forEach(el => el.classList.remove('active'));
      document.getElementById(id).classList.add('active');
      evt.currentTarget.classList.add('active');
      if(id === 'health') fetchHealth();
    }

    function openGasModal() { document.getElementById('gasModal').style.display = 'flex'; }
    function closeGasModal() { document.getElementById('gasModal').style.display = 'none'; }
    function downloadCSV() { window.location.href = '/download'; }

    // Manual weather refresh
    async function fetchWeatherManually() {
      const res = await fetch('/fetchWeather', {method:'POST'});
      const data = await res.json();
      alert(data.status);
      updateDash(); 
    }

    // Intercept OTA form
    document.getElementById('otaForm').addEventListener('submit', function(e) {
      const btn = this.querySelector('button');
      btn.innerText = "Uploading... Do not close page!";
      btn.style.background = "#f59e0b";
    });

    // ----- Fetch config and populate settings -----
    async function fetchConfig() {
      try {
        const res = await fetch('/getConfig');
        const d = await res.json();
        document.getElementById('setSsid').value = d.ssid || '';
        document.getElementById('setApi').placeholder = d.hasApiKey ? 'Saved — leave blank to keep' : 'Enter API key';
        document.getElementById('setCity').value = d.city || '';
        document.getElementById('setOffset').value = d.tempOffset || 0;
        document.getElementById('setLedEn').value = d.ledEn ? '1' : '0';
        document.getElementById('setMqttEn').value = d.mqttEn ? '1' : '0';
        document.getElementById('setMqttHost').value = d.mqttServer || '';
        document.getElementById('setMqttPort').value = d.mqttPort || 1883;
        document.getElementById('setMqttUser').value = d.mqttUser || '';
        document.getElementById('setMqttPass').placeholder = d.hasMqttPass ? 'Saved — leave blank to keep' : 'Optional';
        document.getElementById('setMqttTopic').value = d.mqttTopic || '';
        document.getElementById('setTelegramEn').value = d.telegramEn ? '1' : '0';
        document.getElementById('setBotToken').placeholder = d.hasBotToken ? 'Saved — leave blank to keep' : '123456:ABC-DEF...';
        document.getElementById('setChatId').value = d.chatId || '';
        
        document.getElementById('setPresEn').value = d.presEn ? '1' : '0';
        document.getElementById('setNotifyPresence').value = d.notifyPresence ? '1' : '0';
        document.getElementById('setPresenceDist').value = d.presenceDist || 100.0;
        
        document.getElementById('setNotifyGas').value = d.notifyGas ? '1' : '0';
        document.getElementById('setNotifyTemp').value = d.notifyTemp ? '1' : '0';
        document.getElementById('setNotifyDaily').value = d.notifyDaily ? '1' : '0';
        document.getElementById('setTempSpikeThr').value = d.tempSpikeThr || 5.0;
        document.getElementById('setTempHighLimit').value = d.tempHighLimit || 35.0;
        document.getElementById('setDailyWeatherHour').value = d.dailyWeatherHour || 8;
      } catch(e) { console.error(e); }
    }

    // ----- Dashboard update -----
    async function updateDash() {
      try {
        const res = await fetch('/data');
        const d = await res.json();
        
        const last = d.current;
        const s = d.sensors;

        // Temp & Hum Status check
        if (s.dht) {
            document.getElementById('valTemp').innerHTML = last.t + '<span class="unit">°C</span>';
            document.getElementById('valHum').innerHTML = last.h + '<span class="unit">%</span>';
            document.getElementById('recTemp').innerText = 'Active';
            document.getElementById('recTemp').style.color = 'var(--muted)';
            document.getElementById('recHum').innerText = 'Relative';
            document.getElementById('recHum').style.color = 'var(--muted)';
        } else {
            document.getElementById('valTemp').innerHTML = '--<span class="unit">°C</span>';
            document.getElementById('valHum').innerHTML = '--<span class="unit">%</span>';
            document.getElementById('recTemp').innerText = 'Offline / Error';
            document.getElementById('recTemp').style.color = 'var(--red)';
            document.getElementById('recHum').innerText = 'Offline / Error';
            document.getElementById('recHum').style.color = 'var(--red)';
        }
        
        // Presence / Distance check
        if (!d.presEn) {
            document.getElementById('valDist').innerHTML = '--<span class="unit">cm</span>';
            document.getElementById('recDist').innerText = 'Disabled in Settings';
            document.getElementById('recDist').style.color = 'var(--muted)';
        } else if (s.hc) {
            document.getElementById('valDist').innerHTML = last.d + '<span class="unit">cm</span>'; 
            document.getElementById('recDist').innerText = 'HC-SR04 Ultrasonic';
            document.getElementById('recDist').style.color = 'var(--muted)';
        } else {
            document.getElementById('valDist').innerHTML = '--<span class="unit">cm</span>';
            document.getElementById('recDist').innerText = 'Timeout / Offline';
            document.getElementById('recDist').style.color = 'var(--red)';
        }

        // Gas check
        const aqEl = document.getElementById('aqStatus');
        if (s.mq) {
            document.getElementById('valAQ').innerHTML = last.a + '<span class="unit">ppm</span>';
            if (!d.calibrated) { aqEl.innerText = "Calibrating Sensor (Warmup)..."; aqEl.style.color = "var(--blue)"; }
            else if (last.a < 600) { aqEl.innerText = "Good Air Quality"; aqEl.style.color = "var(--green)"; }
            else if (last.a < 1200) { aqEl.innerText = "Moderate Ventilation Needed"; aqEl.style.color = "var(--yellow)"; }
            else { aqEl.innerText = "Poor - Ventilate Room!"; aqEl.style.color = "var(--red)"; }
        } else {
            document.getElementById('valAQ').innerHTML = '--<span class="unit">ppm</span>';
            aqEl.innerText = "Offline / Error";
            aqEl.style.color = "var(--red)";
        }
        
        const badge = document.getElementById('alarmBadge');
        badge.style.display = last.alarm ? 'inline-block' : 'none';
        
        const pBadge = document.getElementById('distAlarmBadge');
        if (pBadge) pBadge.style.display = last.pAlarm ? 'inline-block' : 'none';
        
        const sensorBadge = document.getElementById('sensorBadge');
        if (s.dht && s.mq && (s.hc || !d.presEn)) {
             sensorBadge.innerText = d.calibrated ? 'Sensors: Active' : 'Sensors: Calibrating';
             sensorBadge.className = 'badge ' + (d.calibrated ? 'bg-green' : 'bg-yellow');
        } else {
             sensorBadge.innerText = 'Sensors: Fault';
             sensorBadge.className = 'badge bg-red';
        }

        // Outdoor (from ESP)
        document.getElementById('valWeather').innerHTML = (d.outdoor.temp !== '--') ? d.outdoor.temp + '<span class="unit">°C</span>' : '--<span class="unit">°C</span>';
        document.getElementById('condWeather').innerText = d.outdoor.cond || 'N/A';
        document.getElementById('outdoorLabel').innerText = '🌍 Outdoor' + (d.outdoor.city ? ' ('+d.outdoor.city+')' : '');

        // Graph
        drawGraph(d.history, 'mainGraph', 2000);
        // WiFi RSSI
        document.getElementById('wifiBadge').innerText = "WiFi: " + d.rssi + " dBm";
      } catch(e) { console.error(e); }
    }

    async function factoryReset() {
      if (!confirm('Factory reset removes all saved Wi-Fi, API, and management credentials. Continue?')) return;
      const res = await fetch('/reset', {method:'POST'});
      document.body.innerHTML = await res.text();
    }

    // ----- Graph drawing -----
    function drawGraph(history, canvasId, intervalMs) {
      const canvas = document.getElementById(canvasId);
      const ctx = canvas.getContext('2d');
      const w = canvas.width;
      const h = canvas.height;
      const padLeft = 60; 
      const padRight = 45;
      const padBottom = 25;
      const padTop = 15;
      const plotW = w - padLeft - padRight;
      const plotH = h - padTop - padBottom;
      ctx.clearRect(0, 0, w, h);
      
      const temps = history.temp || [];
      const hums = history.hum || [];
      const aqs = history.aq || [];
      if(temps.length === 0) return;

      // Grid
      ctx.strokeStyle = '#e2e8f0';
      ctx.lineWidth = 1;
      ctx.beginPath();
      for(let i = 0; i <= 4; i++) {
        let y = padTop + (i * (plotH / 4));
        ctx.moveTo(padLeft, y);
        ctx.lineTo(w - padRight, y);
      }
      ctx.stroke();

      const minT = 0, maxT = 60;
      const minH = 0, maxH = 100;
      const minAQ = 300, maxAQ = 2000;
      ctx.font = '11px -apple-system, sans-serif';
      
      ctx.fillStyle = '#ef4444';
      ctx.textAlign = 'right';
      ctx.fillText(maxT+'°', padLeft - 6, padTop + 10);
      ctx.fillText(minT+'°', padLeft - 6, padTop + plotH);
      
      ctx.fillStyle = '#3b82f6';
      ctx.textAlign = 'right';
      ctx.fillText(maxH+'%', padLeft - 26, padTop + 10);
      ctx.fillText(minH+'%', padLeft - 26, padTop + plotH);

      ctx.fillStyle = '#10b981';
      ctx.textAlign = 'left';
      ctx.fillText(maxAQ+'p', w - padRight + 6, padTop + 10);
      ctx.fillText(minAQ+'p', w - padRight + 6, padTop + plotH);

      function plot(data, color, minV, maxV) {
        if(data.length === 0) return;
        ctx.beginPath();
        ctx.strokeStyle = color;
        ctx.lineWidth = 2.5;
        ctx.lineJoin = 'round';
        ctx.lineCap = 'round';
        let stepX = plotW / (data.length > 1 ? data.length - 1 : 1);
        for(let i = 0; i < data.length; i++) {
          let val = data[i];
          let x = padLeft + (i * stepX);
          let y = padTop + plotH - (((val - minV) / (maxV - minV)) * plotH);
          if (y < padTop) y = padTop;
          if (y > padTop + plotH) y = padTop + plotH;
          if (i === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        }
        ctx.stroke();
      }

      plot(aqs, '#10b981', minAQ, maxAQ);
      plot(hums, '#3b82f6', minH, maxH);
      plot(temps, '#ef4444', minT, maxT);

      ctx.fillStyle = '#64748b';
      ctx.textAlign = 'center';
      const now = new Date();
      const numLabels = 5;
      for(let i = 0; i < numLabels; i++) {
        let frac = i / (numLabels - 1);
        let x = padLeft + (frac * plotW);
        let idx = Math.round(frac * (temps.length - 1));
        let pointsAgo = (temps.length - 1) - idx;
        let msAgo = pointsAgo * intervalMs;
        let d = new Date(now.getTime() - msAgo);
        let timeStr = d.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
        if (i === 0) ctx.textAlign = 'left';
        else if (i === numLabels - 1) ctx.textAlign = 'right';
        else ctx.textAlign = 'center';
        ctx.fillText(timeStr, x, h - 5);
      }
    }

    async function updateTrends() {
      try {
        const res = await fetch('/trends');
        const d = await res.json();
        drawGraph(d.history, 'trendGraph', 60000);
        const count = (d.history.temp || []).length;
        document.getElementById('trendStatus').innerText = count
          ? `${count} one-minute readings · ${Math.min(count, 1440)} of 1,440 available`
          : 'Collecting the first one-minute reading…';
      } catch(e) { console.error(e); }
    }

    // ----- Health -----
    async function fetchHealth() {
      try {
        const res = await fetch('/health');
        const d = await res.json();
        document.getElementById('hUptime').innerText = d.uptime;
        document.getElementById('hHeap').innerText = d.freeHeap + ' bytes';
        document.getElementById('hReset').innerText = d.resetReason;
        document.getElementById('hGasRaw').innerText = d.gasRaw;
        document.getElementById('hGasR0').innerText = d.gasR0;
        document.getElementById('hTimeSynced').innerText = d.timeSynced ? 'Yes' : 'No';
      } catch(e) { console.error(e); }
    }

    // ----- Initialise -----
    fetchConfig();
    setInterval(updateDash, 2000);
    setInterval(updateTrends, 60000);
    updateDash();
    updateTrends();
  </script>
</body>
</html>
)rawliteral";
  // ----------------------------------------------------------

  file.print(html);
  file.close();
  DEBUG_PRINTLN("Full dashboard HTML written to LittleFS.");
}

// ========== WEB HANDLERS ==========

void handleRoot() {
  if (!requireAuth()) return;
  if (!LittleFS.exists("/index.html")) {
    server.send(404, "text/plain", "Not Found");
    return;
  }
  File file = LittleFS.open("/index.html", "r");
  server.streamFile(file, "text/html");
  file.close();
}

void handleData() {
  if (!requireAuth()) return;
  String json = "{";
  json.reserve(4096);
  json += "\"calibrated\":" + String(isCalibrated ? "true" : "false") + ",";
  json += "\"presEn\":" + String(presenceEnabled ? "true" : "false") + ",";
  
  // Appending Sensor Health values
  json += "\"sensors\":{\"dht\":" + String(dhtOnline?"true":"false") + ",\"mq\":" + String(mqOnline?"true":"false") + ",\"hc\":" + String(hcOnline?"true":"false") + "},";
  
  json += "\"current\":{\"t\":" + String(currentTemp,1) + ",\"h\":" + String(currentHum,1) + ",\"a\":" + String(currentPPM,1) + ",\"d\":" + String(currentDistance,1) + ",\"alarm\":" + String(rapidRiseAlarm?"true":"false") + ",\"pAlarm\":" + String(presenceAlarm?"true":"false") + "},";
  
  // live history
  json += "\"history\":{\"temp\":[";
  int cnt = min(liveCount, LIVE_SIZE);
  for (int i=cnt-1; i>=0; i--) {
    int idx = (liveIndex - 1 - i + LIVE_SIZE) % LIVE_SIZE;
    json += String(liveTemp[idx],1);
    if (i>0) json += ",";
  }
  json += "],\"hum\":[";
  for (int i=cnt-1; i>=0; i--) {
    int idx = (liveIndex - 1 - i + LIVE_SIZE) % LIVE_SIZE;
    json += String(liveHum[idx],1);
    if (i>0) json += ",";
  }
  json += "],\"aq\":[";
  for (int i=cnt-1; i>=0; i--) {
    int idx = (liveIndex - 1 - i + LIVE_SIZE) % LIVE_SIZE;
    json += String(liveAQ[idx],1);
    if (i>0) json += ",";
  }
  json += "]},";
  json += "\"outdoor\":{\"temp\":\"" + jsonEscape(outdoorTemp) + "\",\"cond\":\"" + jsonEscape(outdoorCondition) + "\",\"city\":\"" + jsonEscape(outdoorCity) + "\"},";
  time_t now = time(nullptr);
  json += "\"lastUpdate\":\"" + (timeSynced ? formatTime(now) : "N/A") + "\",";
  json += "\"rssi\":" + String(WiFi.RSSI());
  json += "}";
  server.send(200, "application/json", json);
}

void handleTrends() {
  if (!requireAuth()) return;
  String json;
  json.reserve(40000);
  json = "{\"history\":{\"temp\":[";
  int cnt = min(logCount, LOG_SIZE);
  for (int i = 0; i < cnt; ++i) {
    int idx = (logIndex - cnt + i + LOG_SIZE) % LOG_SIZE;
    json += String(logBuffer[idx].temp, 1);
    if (i < cnt - 1) json += ",";
  }
  json += "],\"hum\":[";
  for (int i = 0; i < cnt; ++i) {
    int idx = (logIndex - cnt + i + LOG_SIZE) % LOG_SIZE;
    json += String(logBuffer[idx].hum, 1);
    if (i < cnt - 1) json += ",";
  }
  json += "],\"aq\":[";
  for (int i = 0; i < cnt; ++i) {
    int idx = (logIndex - cnt + i + LOG_SIZE) % LOG_SIZE;
    json += String(logBuffer[idx].aq, 1);
    if (i < cnt - 1) json += ",";
  }
  json += "]}}";
  server.send(200, "application/json", json);
}

void handleGetConfig() {
  if (!requireAuth()) return;
  String json = "{";
  json += "\"ssid\":\"" + jsonEscape(ssid) + "\",";
  json += "\"hasApiKey\":" + String(apiKey != "" ? "true" : "false") + ",";
  json += "\"city\":\"" + jsonEscape(city) + "\",";
  json += "\"tempOffset\":" + String(tempOffset) + ",";
  json += "\"ledEn\":" + String(ledEnabled ? 1 : 0) + ",";
  json += "\"mqttEn\":" + String(mqttEnabled ? 1 : 0) + ",";
  json += "\"mqttServer\":\"" + jsonEscape(mqttServer) + "\",";
  json += "\"mqttPort\":" + String(mqttPort) + ",";
  json += "\"mqttUser\":\"" + jsonEscape(mqttUser) + "\",";
  json += "\"mqttTopic\":\"" + jsonEscape(mqttTopic) + "\",";
  json += "\"hasMqttPass\":" + String(mqttPass != "" ? "true" : "false") + ",";
  json += "\"telegramEn\":" + String(telegramEnabled ? 1 : 0) + ",";
  json += "\"hasBotToken\":" + String(botToken != "" ? "true" : "false") + ",";
  json += "\"chatId\":\"" + jsonEscape(chatId) + "\",";
  
  json += "\"presEn\":" + String(presenceEnabled ? 1 : 0) + ",";
  json += "\"notifyPresence\":" + String(notifyPresence ? 1 : 0) + ",";
  json += "\"presenceDist\":" + String(presenceDistThr) + ",";
  
  json += "\"notifyGas\":" + String(notifyGasSpike ? 1 : 0) + ",";
  json += "\"notifyTemp\":" + String(notifyTempSpike ? 1 : 0) + ",";
  json += "\"notifyDaily\":" + String(notifyDailyWeather ? 1 : 0) + ",";
  json += "\"tempSpikeThr\":" + String(tempSpikeThreshold) + ",";
  json += "\"tempHighLimit\":" + String(tempHighLimit) + ",";
  json += "\"dailyWeatherHour\":" + String(dailyWeatherHour);
  json += "}";
  server.send(200, "application/json", json);
}

void handleHealth() {
  if (!requireAuth()) return;
  String json = "{";
  json += "\"uptime\":\"" + String(millis()/1000) + "s\",";
  json += "\"freeHeap\":" + String(ESP.getFreeHeap()) + ",";
  json += "\"resetReason\":\"" + String(esp_reset_reason()) + "\",";
  json += "\"gasRaw\":" + String(analogRead(MQ_AO_PIN)) + ",";
  json += "\"gasR0\":" + String(currentR0,2) + ",";
  json += "\"timeSynced\":" + String(timeSynced ? "true" : "false");
  json += "}";
  server.send(200, "application/json", json);
}

void handleDownload() {
  if (!requireAuth()) return;
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "Index,Timestamp,Temp(C),Hum(%),AQ_PPM\n");
  int cnt = min(logCount, LOG_SIZE);
  for (int i=0; i<cnt; i++) {
    int idx = (logIndex - cnt + i + LOG_SIZE) % LOG_SIZE;
    String ts = timeSynced ? formatTime(logBuffer[idx].timestamp) : "N/A";
    String row = String(i) + "," + ts + "," +
                 String(logBuffer[idx].temp,1) + "," +
                 String(logBuffer[idx].hum,1) + "," +
                 String(logBuffer[idx].aq,1) + "\n";
    server.sendContent(row);
  }
  server.sendContent("");
}

void handleSave() {
  if (!requireAuth()) return;
  if (server.hasArg("ssid")) preferences.putString("ssid", limitedArg("ssid", 32));
  if (server.hasArg("password") && server.arg("password") != "") 
    preferences.putString("password", limitedArg("password", 63, false));
  if (server.hasArg("apikey") && server.arg("apikey") != "") preferences.putString("apikey", limitedArg("apikey", 128, false));
  if (server.hasArg("city")) preferences.putString("city", limitedArg("city", 64));
  if (server.hasArg("tempOffset")) preferences.putFloat("tempOffset", constrain(server.arg("tempOffset").toFloat(), -10.0f, 10.0f));
  if (server.hasArg("ledEn")) preferences.putBool("ledEn", server.arg("ledEn") == "1");
  server.send(200, "text/html", "<h3>Saved! Rebooting...</h3><script>setTimeout(()=>location.href='/',2000)</script>");
  delay(1000);
  ESP.restart();
}

void handleSaveMqtt() {
  if (!requireAuth()) return;
  if (server.hasArg("mqttEn")) preferences.putBool("mqttEn", server.arg("mqttEn") == "1");
  if (server.hasArg("mqttServer")) preferences.putString("mqttServer", limitedArg("mqttServer", 128));
  if (server.hasArg("mqttPort")) preferences.putInt("mqttPort", constrain(server.arg("mqttPort").toInt(), 1, 65535));
  if (server.hasArg("mqttUser")) preferences.putString("mqttUser", limitedArg("mqttUser", 64));
  if (server.hasArg("mqttPass") && server.arg("mqttPass") != "") preferences.putString("mqttPass", limitedArg("mqttPass", 128, false));
  if (server.hasArg("mqttTopic")) preferences.putString("mqttTopic", limitedArg("mqttTopic", 128));
  server.send(200, "text/html", "<h3>MQTT saved! Rebooting...</h3><script>setTimeout(()=>location.href='/',2000)</script>");
  delay(1000);
  ESP.restart();
}

void handleSaveTelegram() {
  if (!requireAuth()) return;
  if (server.hasArg("telegramEn")) preferences.putBool("telegramEn", server.arg("telegramEn") == "1");
  if (server.hasArg("botToken") && server.arg("botToken") != "") preferences.putString("botToken", limitedArg("botToken", 128, false));
  if (server.hasArg("chatId")) preferences.putString("chatId", limitedArg("chatId", 32));
  
  if (server.hasArg("presEn")) preferences.putBool("presEn", server.arg("presEn") == "1");
  if (server.hasArg("notifyPresence")) preferences.putBool("notifyPres", server.arg("notifyPresence") == "1");
  if (server.hasArg("presenceDist")) preferences.putFloat("presDist", constrain(server.arg("presenceDist").toFloat(), 1.0f, 400.0f));
  
  if (server.hasArg("notifyGas")) preferences.putBool("notifyGas", server.arg("notifyGas") == "1");
  if (server.hasArg("notifyTemp")) preferences.putBool("notifyTemp", server.arg("notifyTemp") == "1");
  if (server.hasArg("notifyDaily")) preferences.putBool("notifyDaily", server.arg("notifyDaily") == "1");
  if (server.hasArg("tempSpikeThr")) preferences.putFloat("tempSpikeThr", constrain(server.arg("tempSpikeThr").toFloat(), 0.1f, 30.0f));
  if (server.hasArg("tempHighLimit")) preferences.putFloat("tempHighLimit", constrain(server.arg("tempHighLimit").toFloat(), -20.0f, 80.0f));
  if (server.hasArg("dailyWeatherHour")) preferences.putInt("dailyWeatherHour", constrain(server.arg("dailyWeatherHour").toInt(), 0, 23));
  server.send(200, "text/html", "<h3>Telegram settings saved! Rebooting...</h3><script>setTimeout(()=>location.href='/',2000)</script>");
  delay(1000);
  ESP.restart();
}

void handleSaveAdmin() {
  if (!requireAuth()) return;
  String current = limitedArg("currentPassword", 128, false);
  String next = limitedArg("newPassword", 128, false);
  if (current != adminPassword || next.length() < 12) {
    server.send(400, "text/plain", "Password not changed. Check the current password; the new password must be at least 12 characters.");
    return;
  }
  preferences.putString("adminPass", next);
  server.send(200, "text/html", "<h3>Management password saved. Rebooting...</h3>");
  delay(1000);
  ESP.restart();
}

void handleReset() {
  if (!requireAuth()) return;
  preferences.clear();
  LittleFS.format();
  server.send(200, "text/html", "<h3>Factory Reset Complete</h3><script>setTimeout(()=>location.href='/',5000)</script>");
  delay(2000);
  ESP.restart();
}

void handleCalibrate() {
  if (!requireAuth()) return;
  calibrateSensor();
  server.send(200, "application/json", "{\"status\":\"calibration started\"}");
}

void handleFetchWeather() {
  if (!requireAuth()) return;
  fetchWeather();
  server.send(200, "application/json", "{\"status\":\"Weather refreshed\"}");
}

void handleUpdate() {
  if (!requireAuth()) return;
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", Update.hasError() ? "Update Failed" : "Update Success");
  delay(1000);
  ESP.restart();
}

void handleUpdateUpload() {
  if (!requireAuth()) return;
  HTTPUpload& upload = server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    DEBUG_PRINTF("OTA start: %s\n", upload.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize)
      Update.printError(Serial);
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      DEBUG_PRINTF("OTA success: %u bytes\n", upload.totalSize);
    } else {
      Update.printError(Serial);
    }
  }
}

// ========== MQTT ==========
void reconnectMQTT() {
  if (!mqttEnabled || mqttServer == "") return;
  if (mqttClient.connected()) return;
  String clientId = "EnvNode-" + String((uint32_t)(ESP.getEfuseMac() & 0xFFFFFF), HEX);
  esp_task_wdt_reset();
  if (mqttClient.connect(clientId.c_str(), mqttUser.c_str(), mqttPass.c_str())) {
    DEBUG_PRINTLN("MQTT connected");
  } else {
    DEBUG_PRINT("MQTT fail, rc="); DEBUG_PRINTLN(mqttClient.state());
  }
  esp_task_wdt_reset();
}

void publishMQTT(float t, float h, float aq, float d) {
  if (!mqttClient.connected()) return;
  mqttClient.publish((mqttTopic + "/temp").c_str(), String(t,1).c_str());
  mqttClient.publish((mqttTopic + "/hum").c_str(), String(h,1).c_str());
  mqttClient.publish((mqttTopic + "/co2").c_str(), String(aq,1).c_str());
  mqttClient.publish((mqttTopic + "/dist").c_str(), String(d,1).c_str()); // HC-SR04 Published
  mqttClient.publish((mqttTopic + "/alarm").c_str(), rapidRiseAlarm ? "TRUE" : "FALSE");
}

// ========== TIME HELPER ==========
String formatTime(time_t t) {
  struct tm* ti = localtime(&t);
  char buf[30];
  strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", ti);
  return String(buf);
}