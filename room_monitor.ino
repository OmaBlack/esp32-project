#include <DHT.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <PubSubClient.h>
#include <HTTPClient.h>
#include <esp_system.h>
#include <Update.h> // Added for Web OTA Firmware Updates

// --- System Objects ---
WebServer server(80);
Preferences preferences;
WiFiClient espClient;
PubSubClient mqttClient(espClient);

// --- Pin Definitions ---
const uint8_t DHT_PIN = 4;
const uint8_t MQ_AO_PIN = 34; 
const uint8_t DO_OUT_PIN = 13;    
const uint8_t ONBOARD_LED = 2;

// --- DHT Setup ---
#define DHTTYPE DHT22
DHT dht(DHT_PIN, DHTTYPE);

// --- Configuration Variables ---
String ssid = "";
String password = "";
String apiKey = "";
String city = "";
float tempOffset = 0.0;
bool ledEnabled = true;

// --- Gas Sensor Variables & Calibration ---
const float RL_VAL = 10.0; // ** CHANGE TO 1.0 IF YOUR BOARD HAS A '102' RESISTOR **
const float FRESH_AIR_R_0_REFERENCE = 275.0f;    
const unsigned long CALIBRATION_TIMEOUT_MS = 180 * 1000UL; // 3-minute warmup
float currentR0 = FRESH_AIR_R_0_REFERENCE;
float currentRs = 0.0;
bool initialCalibrated = false;
bool firstRead = true; 

// --- MQTT Config ---
String mqttServer = "";
int mqttPort = 1883;
String mqttUser = "";
String mqttPass = "";
String mqttTopic = "env/node1";
bool mqttEnabled = false;

// --- Timing & State ---
const unsigned long SAMPLE_INTERVAL = 2000; 
unsigned long previousSampleMillis = 0;

const unsigned long LOGGING_INTERVAL = 60000;  // 1 minute per log entry
unsigned long previousLogMillis = 0;

const unsigned long MQTT_INTERVAL = 30000;  
unsigned long previousMqttMillis = 0;

unsigned long previousWiFiMillis = 0; 

// --- Current Sensor Values ---
float currentTemp = 25.0;
float currentHum = 50.0;
float currentPPM = 400.0;

// --- Sensor Filters & Alarm Logic ---
// 1.0 means NO approximation/smoothing. Exact raw data is passed instantly.
const float EMA_ALPHA = 1.0; 
float smoothedGasRaw = 0.0;
float prevAQ = 400.0;
float aqRateOfChange = 0;
bool rapidRiseAlarm = false;
const float ROC_THRESHOLD = 50.0; 
const int HYSTERESIS_COUNT = 3;   
int alarmClearCounter = 0;

// --- Live Graph Buffer (Updates every 2 seconds for instant dashboard feedback) ---
const int LIVE_SIZE = 60; // Holds the last 120 seconds of exact live data
float liveTemp[LIVE_SIZE];
float liveHum[LIVE_SIZE];
float liveAQ[LIVE_SIZE];
int liveIndex = 0;
int liveCount = 0;

// --- Data Logging (24 Hour Ring Buffer for CSV Download) ---
const int LOG_SIZE = 1440; 
struct LogEntry {
  float temp;   
  float hum;    
  float aq;     
  uint32_t timestamp; 
};

LogEntry logBuffer[LOG_SIZE];
int logIndex = 0;
int logCount = 0;
uint32_t flashWriteCount = 0; 

// --- Diagnostics ---
int rssiHistory[10];
int rssiIndex = 0;
esp_reset_reason_t resetReason;

// --- HTML: Dashboard ---
const char dashboard_html[] PROGMEM = R"rawliteral(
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
    .sub-val { font-size: 0.85rem; color: var(--muted); margin-top: 5px; }
    
    .badge { display: inline-block; padding: 4px 8px; border-radius: 6px; font-size: 0.75rem; font-weight: 700; }
    .bg-green { background: #dcfce7; color: #166534; }
    .bg-red { background: #fee2e2; color: #991b1b; }
    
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
  </style>
</head>
<body>
  <div class="container">
    <div class="header">
      <h1>Nerdard Room Node</h1>
      <div id="wifiBadge" class="badge bg-green">WiFi: --</div>
    </div>

    <div class="tabs">
      <button class="tab-btn active" onclick="showTab('dashboard')">Dashboard</button>
      <button class="tab-btn" onclick="showTab('settings')">Settings</button>
      <button class="tab-btn" onclick="showTab('health')">System Health</button>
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
          <div class="sub-val" id="condWeather" style="text-transform: capitalize;">Requires API Key</div>
        </div>
        <div class="card clickable" id="aqCard" onclick="openGasModal()">
          <div class="label">🌬️ Air Quality (Est. CO₂)</div>
          <div class="value" id="valAQ">--<span class="unit">ppm</span></div>
          <div class="sub-val" id="aqStatus">Live Gas Sensor</div>
          <div id="alarmBadge" style="display:none; position:absolute; top:12px; right:12px;" class="badge bg-red">ALARM</div>
        </div>
      </div>

      <div class="card" style="margin-bottom: 1.5rem; padding: 1.25rem;">
        <div class="legend">
          <div><span class="dot" style="background:var(--red);"></span>Temp (°C)</div>
          <div><span class="dot" style="background:var(--blue);"></span>Humidity (%)</div>
          <div><span class="dot" style="background:var(--green);"></span>Air Quality (ppm)</div>
        </div>
        <!-- Graph now shows a 2-minute live rolling window -->
        <canvas id="mainGraph" width="900" height="260"></canvas>
      </div>
      
      <div style="text-align: right;">
        <button class="secondary" style="width: auto;" onclick="downloadCSV()">⬇️ Download CSV Log (24h)</button>
      </div>
    </div>

    <!-- SETTINGS TAB -->
    <div id="settings" class="tab-content">
      <div class="card">
        <h3>Hardware & Configuration</h3>
        <form action="/save" method="POST">
          <label>Wi-Fi SSID</label><input type="text" name="ssid" id="setSsid">
          <label>Wi-Fi Password</label><input type="password" name="password" placeholder="Leave blank to keep">
          
          <label>Onboard LED Activity</label>
          <select name="ledEn" id="setLedEn">
            <option value="1">Enabled (Blinks on read, solid on alarm)</option>
            <option value="0">Disabled (Always off)</option>
          </select>
          
          <label>OpenWeather API Key</label><input type="text" name="apikey" id="setApi">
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
          <label>Password (Optional)</label><input type="password" name="mqttPass" id="setMqttPass">
          <label>Topic Prefix</label><input type="text" name="mqttTopic" id="setMqttTopic">
          <button type="submit" class="secondary">Save MQTT</button>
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
        </table>
        
        <hr style="border:0; border-top:1px solid var(--border); margin: 25px 0;">
        
        <h3>Firmware Update (Web OTA)</h3>
        <form method="POST" action="/update" enctype="multipart/form-data" id="otaForm">
          <input type="file" name="update" accept=".bin" required>
          <button type="submit" class="secondary">Upload & Flash .bin</button>
        </form>

        <hr style="border:0; border-top:1px solid var(--border); margin: 25px 0;">
        <button class="danger" onclick="if(confirm('Factory Reset?')) window.location.href='/reset'">Factory Reset</button>
      </div>
    </div>
  </div>

  <!-- GAS MODAL -->
  <div id="gasModal" class="modal" onclick="if(event.target===this) closeGasModal()">
    <div class="modal-content">
      <span class="close" onclick="closeGasModal()">&times;</span>
      <h2>🌬️ Air Quality Details</h2>
      <p>Sensor: <strong>MQ-135</strong></p>
      <p>Displays exact estimated CO₂ equivalent (ppm) and detected oxidizable gases.</p>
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
    function showTab(id) {
      document.querySelectorAll('.tab-content').forEach(el => el.classList.remove('active'));
      document.querySelectorAll('.tab-btn').forEach(el => el.classList.remove('active'));
      document.getElementById(id).classList.add('active');
      event.target.classList.add('active');
      if(id === 'health') fetchHealth();
    }

    function openGasModal() { document.getElementById('gasModal').style.display = 'flex'; }
    function closeGasModal() { document.getElementById('gasModal').style.display = 'none'; }
    function downloadCSV() { window.location.href = '/download'; }

    // Intercept OTA Form to show status
    document.getElementById('otaForm').addEventListener('submit', function(e) {
      const btn = this.querySelector('button');
      btn.innerText = "Uploading... Do not close page!";
      btn.style.background = "#f59e0b";
    });

    async function fetchConfig() {
      try {
        const res = await fetch('/getConfig');
        const d = await res.json();
        
        document.getElementById('setSsid').value = d.ssid || '';
        document.getElementById('setApi').value = d.apikey || '';
        document.getElementById('setCity').value = d.city || '';
        document.getElementById('setOffset').value = d.tempOffset || 0;
        document.getElementById('setLedEn').value = d.ledEn ? '1' : '0';
        document.getElementById('setMqttEn').value = d.mqttEn ? '1' : '0';
        document.getElementById('setMqttHost').value = d.mqttServer || '';
        document.getElementById('setMqttPort').value = d.mqttPort || 1883;
        document.getElementById('setMqttUser').value = d.mqttUser || '';
        document.getElementById('setMqttTopic').value = d.mqttTopic || '';
        
        if (d.apikey && d.city) {
          fetchOutdoorWeather(d.city, d.apikey);
          setInterval(() => fetchOutdoorWeather(d.city, d.apikey), 600000); 
        }
      } catch(e) {}
    }

    async function fetchOutdoorWeather(city, apiKey) {
      try {
        const url = `https://api.openweathermap.org/data/2.5/weather?q=${city}&units=metric&appid=${apiKey}`;
        const res = await fetch(url);
        if (!res.ok) throw new Error('API Error');
        const data = await res.json();
        
        document.getElementById('valWeather').innerHTML = `${data.main.temp.toFixed(1)}<span class="unit">°C</span>`;
        document.getElementById('condWeather').innerText = data.weather[0].description;
        document.getElementById('outdoorLabel').innerText = `🌍 Outdoor (${data.name})`;
      } catch (e) {
        document.getElementById('condWeather').innerText = "API Error";
      }
    }

    async function fetchHealth() {
      try {
        const res = await fetch('/health');
        const d = await res.json();
        document.getElementById('hUptime').innerText = d.uptime;
        document.getElementById('hHeap').innerText = d.freeHeap + ' bytes';
        document.getElementById('hReset').innerText = d.resetReason;
        document.getElementById('hGasRaw').innerText = d.gasRaw;
        document.getElementById('hGasR0').innerText = d.gasR0;
      } catch(e) {}
    }

    function drawGraph(history) {
      const canvas = document.getElementById('mainGraph');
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

      // Draw Grid Lines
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
      ctx.fillText(`${maxT}°`, padLeft - 6, padTop + 10);
      ctx.fillText(`${minT}°`, padLeft - 6, padTop + plotH);
      
      ctx.fillStyle = '#3b82f6';
      ctx.textAlign = 'right';
      ctx.fillText(`${maxH}%`, padLeft - 26, padTop + 10);
      ctx.fillText(`${minH}%`, padLeft - 26, padTop + plotH);

      ctx.fillStyle = '#10b981';
      ctx.textAlign = 'left';
      ctx.fillText(`${maxAQ}p`, w - padRight + 6, padTop + 10);
      ctx.fillText(`${minAQ}p`, w - padRight + 6, padTop + plotH);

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
        let msAgo = pointsAgo * 2000; // Graph now reflects the 2-second LIVE buffer
        let d = new Date(now.getTime() - msAgo);
        let timeStr = d.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
        
        if (i === 0) ctx.textAlign = 'left';
        else if (i === numLabels - 1) ctx.textAlign = 'right';
        else ctx.textAlign = 'center';
        
        ctx.fillText(timeStr, x, h - 5);
      }
    }

    async function updateDash() {
      try {
        const res = await fetch('/data');
        const d = await res.json();
        
        const last = d.current;
        document.getElementById('valTemp').innerHTML = last.t + '<span class="unit">°C</span>';
        document.getElementById('valHum').innerHTML = last.h + '<span class="unit">%</span>';
        document.getElementById('valAQ').innerHTML = last.a + '<span class="unit">ppm</span>'; // Exact float
        
        const badge = document.getElementById('alarmBadge');
        if(last.alarm) {
          badge.style.display = 'inline-block';
        } else {
          badge.style.display = 'none';
        }

        const aqEl = document.getElementById('aqStatus');
        if(!d.calibrated) { aqEl.innerText = "Calibrating Sensor (Warmup)..."; aqEl.style.color = "#3b82f6"; }
        else if (last.a < 600) { aqEl.innerText = "Good Air Quality"; aqEl.style.color = "#10b981"; }
        else if (last.a < 1200) { aqEl.innerText = "Moderate Ventilation Needed"; aqEl.style.color = "#f59e0b"; }
        else { aqEl.innerText = "Poor - Ventilate Room!"; aqEl.style.color = "#ef4444"; }

        drawGraph(d.history);
        document.getElementById('wifiBadge').innerText = "WiFi: " + d.rssi + " dBm";
      } catch(e) { console.error(e); }
    }

    fetchConfig();
    setInterval(updateDash, 2000);
    updateDash();
  </script>
</body>
</html>
)rawliteral";

// --- Sensor Processing Functions ---

float calculateCO2PPM(int rawADC, float temp, float hum) {
  if (rawADC < 10) {
    Serial.println("⚠️ MQ-135 Error: Raw ADC < 10. Check wiring!");
    return 400.0;
  }
  
  // Exact current data (EMA_ALPHA = 1.0 means NO smoothing/approximation)
  if (smoothedGasRaw <= 0) smoothedGasRaw = rawADC;
  else smoothedGasRaw = (rawADC * EMA_ALPHA) + (smoothedGasRaw * (1.0 - EMA_ALPHA));

  // Calculate voltage at the ESP32 pin (0 - 3.3V)
  float espVoltage = (smoothedGasRaw / 4095.0) * 3.3;
  if (espVoltage < 0.01) espVoltage = 0.01; 
  
  // Reverse the Voltage Divider math to find the TRUE voltage at the sensor (0 - 5.0V)
  // Assuming 10k/20k divider, multiplier is 1.5
  float trueSensorVoltage = espVoltage * 1.5; 
  
  // Calculate Rs using 5.0V as the source voltage
  currentRs = ((5.0 - trueSensorVoltage) * RL_VAL) / trueSensorVoltage;
  
  // Apply Temperature & Humidity Compensation
  float compFactor = 1.0;
  if (temp > -20 && hum > 0 && temp < 80) { 
    compFactor = 1.0 + (0.015 * (temp - 20.0)) + (0.005 * (hum - 33.0));
  }
  float compRs = currentRs / compFactor;
  
  // Calculate Ratio against clean air baseline
  float ratio = compRs / currentR0;
  
  // Calculate exact PPM 
  float ppm = 110.47 * pow(ratio, -2.862); 
  
  Serial.printf("RawADC: %4d | TrueVolts: %.2fV | Rs: %.2fk | R0: %.2fk | Ratio: %.2f | Exact PPM: %.1f\n", 
                rawADC, trueSensorVoltage, currentRs, currentR0, ratio, ppm);

  // Constrain bounds 
  if (isnan(ppm) || ppm < 400.0) ppm = 400.0;
  if (ppm > 5000.0) ppm = 5000.0;
  
  return ppm;
}

// --- Web Handlers ---

void handleRoot() {
  server.send(200, "text/html", dashboard_html);
}

void handleGetConfig() {
  String json = "{";
  json += "\"ssid\":\"" + ssid + "\",";
  json += "\"apikey\":\"" + apiKey + "\",";
  json += "\"city\":\"" + city + "\",";
  json += "\"tempOffset\":" + String(tempOffset) + ",";
  json += "\"ledEn\":" + String(ledEnabled ? 1 : 0) + ",";
  json += "\"mqttEn\":" + String(mqttEnabled ? 1 : 0) + ",";
  json += "\"mqttServer\":\"" + mqttServer + "\",";
  json += "\"mqttPort\":" + String(mqttPort) + ",";
  json += "\"mqttUser\":\"" + mqttUser + "\",";
  json += "\"mqttTopic\":\"" + mqttTopic + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

void handleData() {
  String json = "{";
  
  json += "\"calibrated\":" + String(initialCalibrated ? "true" : "false") + ",";
  
  // Exact current floats to 1 decimal place
  json += "\"current\":{\"t\":" + String(currentTemp, 1) + 
          ",\"h\":" + String(currentHum, 1) + 
          ",\"a\":" + String(currentPPM, 1) + 
          ",\"alarm\":" + String(rapidRiseAlarm ? "true" : "false") + "},";
  
  // Send the LIVE buffer instead of the 1-minute historical buffer for the instant graph
  json += "\"history\":{\"temp\":[";
  int count = min(liveCount, LIVE_SIZE); 
  for(int i = count - 1; i >= 0; i--) {
    int idx = (liveIndex - 1 - i + LIVE_SIZE) % LIVE_SIZE;
    json += String(liveTemp[idx], 1);
    if(i > 0) json += ",";
  }
  
  json += "],\"hum\":[";
  for(int i = count - 1; i >= 0; i--) {
    int idx = (liveIndex - 1 - i + LIVE_SIZE) % LIVE_SIZE;
    json += String(liveHum[idx], 1);
    if(i > 0) json += ",";
  }
  
  json += "],\"aq\":[";
  for(int i = count - 1; i >= 0; i--) {
    int idx = (liveIndex - 1 - i + LIVE_SIZE) % LIVE_SIZE;
    json += String(liveAQ[idx], 1);
    if(i > 0) json += ",";
  }
  json += "]},\"rssi\":" + String(WiFi.RSSI());
  json += "}";
  
  server.send(200, "application/json", json);
}

void handleHealth() {
  String json = "{";
  json += "\"uptime\":\"" + String(millis()/1000) + "s\",";
  json += "\"freeHeap\":" + String(ESP.getFreeHeap()) + ",";
  
  String reason = "";
  switch(resetReason) {
    case ESP_RST_POWERON:    reason = "Power On"; break;
    case ESP_RST_SW:         reason = "Soft Reset"; break;
    case ESP_RST_DEEPSLEEP:  reason = "Deep Sleep"; break;
    case ESP_RST_PANIC:      reason = "Crash/Panic"; break;
    case ESP_RST_INT_WDT:    reason = "Watchdog"; break;
    default:                 reason = "Standard"; break;
  }
  json += "\"resetReason\":\"" + reason + "\",";
  json += "\"gasRaw\":" + String((int)smoothedGasRaw) + ",";
  json += "\"gasR0\":" + String(currentR0, 2);
  json += "}";
  server.send(200, "application/json", json);
}

void handleDownload() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/csv", "Index,Temp(C),Hum(%),AQ_PPM\n");
  
  int count = min(logCount, LOG_SIZE);
  for(int i = 0; i < count; i++) {
    int idx = (logIndex - count + i + LOG_SIZE) % LOG_SIZE; 
    String row = String(i) + "," + 
                 String(logBuffer[idx].temp, 1) + "," +
                 String(logBuffer[idx].hum, 1) + "," +
                 String(logBuffer[idx].aq, 1) + "\n";
    server.sendContent(row);
  }
  server.sendContent(""); 
}

void handleSave() {
  if(server.hasArg("ssid")) preferences.putString("ssid", server.arg("ssid"));
  if(server.hasArg("password") && server.arg("password") != "") preferences.putString("password", server.arg("password"));
  if(server.hasArg("apikey")) preferences.putString("apikey", server.arg("apikey"));
  if(server.hasArg("city")) preferences.putString("city", server.arg("city"));
  if(server.hasArg("tempOffset")) preferences.putFloat("tempOffset", server.arg("tempOffset").toFloat());
  if(server.hasArg("ledEn")) preferences.putBool("ledEn", (server.arg("ledEn") == "1"));
  
  server.send(200, "text/html", "<h3>Saved! Rebooting...</h3><script>setTimeout(()=>location.href='/',2000)</script>");
  delay(1000); ESP.restart();
}

void handleSaveMqtt() {
  if(server.hasArg("mqttEn")) preferences.putBool("mqttEn", (server.arg("mqttEn") == "1"));
  if(server.hasArg("mqttServer")) preferences.putString("mqttServer", server.arg("mqttServer"));
  if(server.hasArg("mqttPort")) preferences.putInt("mqttPort", server.arg("mqttPort").toInt());
  if(server.hasArg("mqttUser")) preferences.putString("mqttUser", server.arg("mqttUser"));
  if(server.hasArg("mqttPass")) preferences.putString("mqttPass", server.arg("mqttPass"));
  if(server.hasArg("mqttTopic")) preferences.putString("mqttTopic", server.arg("mqttTopic"));
  
  server.send(200, "text/html", "<h3>MQTT Saved!</h3><script>setTimeout(()=>location.href='/',2000)</script>");
  delay(1000); ESP.restart();
}

void handleReset() {
  preferences.clear();
  LittleFS.format();
  server.send(200, "text/html", "<h3>Factory Reset Complete</h3><script>setTimeout(()=>location.href='/',5000)</script>");
  delay(2000); ESP.restart();
}

void reconnectMQTT() {
  if (!mqttEnabled || mqttServer == "") return;
  if (mqttClient.connected()) return;
  
  if (mqttClient.connect("ESP32_Node", mqttUser.c_str(), mqttPass.c_str())) {
    Serial.println("🔗 MQTT Connected");
  }
}

void publishMQTT(float t, float h, float aq) {
  if (!mqttClient.connected()) return;
  mqttClient.publish((mqttTopic + "/temp").c_str(), String(t, 1).c_str());
  mqttClient.publish((mqttTopic + "/hum").c_str(), String(h, 1).c_str());
  mqttClient.publish((mqttTopic + "/co2").c_str(), String(aq, 1).c_str());
  mqttClient.publish((mqttTopic + "/alarm").c_str(), rapidRiseAlarm ? "TRUE" : "FALSE");
}

void setup() {
  Serial.begin(115200);
  resetReason = esp_reset_reason();
  
  pinMode(ONBOARD_LED, OUTPUT);
  pinMode(MQ_AO_PIN, INPUT);
  analogReadResolution(12);
  
  dht.begin();
  
  if (!LittleFS.begin(true)) {
    Serial.println("❌ FS Mount Failed");
  }
  
  preferences.begin("config", false);
  ssid = preferences.getString("ssid", "");
  password = preferences.getString("password", "");
  apiKey = preferences.getString("apikey", "");
  city = preferences.getString("city", "");
  tempOffset = preferences.getFloat("tempOffset", 0.0);
  ledEnabled = preferences.getBool("ledEn", true);
  
  mqttServer = preferences.getString("mqttServer", "");
  mqttPort = preferences.getInt("mqttPort", 1883);
  mqttUser = preferences.getString("mqttUser", "");
  mqttPass = preferences.getString("mqttPass", "");
  mqttTopic = preferences.getString("mqttTopic", "env/node1");
  mqttEnabled = preferences.getBool("mqttEn", false);

  if (ssid != "") {
    WiFi.begin(ssid.c_str(), password.c_str());
    if (WiFi.waitForConnectResult() != WL_CONNECTED) {
      WiFi.mode(WIFI_AP_STA);
      WiFi.softAP("EnvNode-Setup", "12345678");
    } else {
      MDNS.begin("envnode");
    }
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("EnvNode-Setup", "12345678");
  }
  
  if (mqttEnabled && mqttServer != "") {
    mqttClient.setServer(mqttServer.c_str(), mqttPort);
  }
  
  // --- Standard Routes ---
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/getConfig", handleGetConfig);
  server.on("/health", handleHealth);
  server.on("/download", handleDownload);
  server.on("/save", HTTP_POST, handleSave);
  server.on("/saveMqtt", HTTP_POST, handleSaveMqtt);
  server.on("/reset", handleReset);
  
  // --- Web OTA Update Route ---
  server.on("/update", HTTP_POST, []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", (Update.hasError()) ? "Update Failed. Rebooting..." : "Update Success! Rebooting...");
    delay(1000);
    ESP.restart();
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      Serial.printf("OTA Update Started: %s\n", upload.filename.c_str());
      if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
        Update.printError(Serial);
      }
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
        Update.printError(Serial);
      }
    } else if (upload.status == UPLOAD_FILE_END) {
      if (Update.end(true)) {
        Serial.printf("OTA Update Success: %u bytes\n", upload.totalSize);
      } else {
        Update.printError(Serial);
      }
    }
  });

  server.begin();
  ArduinoOTA.begin();
  
  // Initialize buffers
  for(int i=0; i<LOG_SIZE; i++) {
    logBuffer[i].temp = 0.0;
    logBuffer[i].hum = 0.0;
    logBuffer[i].aq = 400.0;
  }
  for(int i=0; i<LIVE_SIZE; i++) {
    liveTemp[i] = 0.0;
    liveHum[i] = 0.0;
    liveAQ[i] = 400.0;
  }
}

void loop() {
  server.handleClient();
  ArduinoOTA.handle();
  
  unsigned long now = millis();

  // --- Non-blocking WiFi Reconnect ---
  if (WiFi.status() != WL_CONNECTED && ssid != "") {
    if (now - previousWiFiMillis >= 30000) { 
      WiFi.reconnect(); 
      previousWiFiMillis = now;
    }
  }

  // --- MQTT Maintenance ---
  if (mqttEnabled && WiFi.status() == WL_CONNECTED) {
    if (!mqttClient.connected()) reconnectMQTT();
    mqttClient.loop();
  }
  
  // --- High-Speed Sensor Sampling (2 seconds) ---
  if (now - previousSampleMillis >= SAMPLE_INTERVAL) {
    previousSampleMillis = now;
    
    if (ledEnabled && !rapidRiseAlarm) {
      digitalWrite(ONBOARD_LED, !digitalRead(ONBOARD_LED));
    } else if (!ledEnabled && !rapidRiseAlarm) {
      digitalWrite(ONBOARD_LED, LOW);
    }
    
    // Read DHT
    float h = dht.readHumidity();
    float t = dht.readTemperature();
    if (!isnan(t)) currentTemp = t + tempOffset;
    if (!isnan(h)) currentHum = h;
    
    // Read exact Gas values
    int rawGas = analogRead(MQ_AO_PIN);  
    currentPPM = calculateCO2PPM(rawGas, currentTemp, currentHum);
    
    // Calibration Check
    if (!initialCalibrated) {
      if (now > CALIBRATION_TIMEOUT_MS) {
        initialCalibrated = true;
        currentR0 = currentRs / 3.6; 
        Serial.println("⏱️ Calibration complete. New R0 set to: " + String(currentR0));
      }
    }
    
    // Process Alarms 
    if (initialCalibrated) {
      if (firstRead) {
        prevAQ = currentPPM;
        firstRead = false;
      } else {
        float diff = currentPPM - prevAQ;
        aqRateOfChange = diff / (SAMPLE_INTERVAL / 60000.0);
        
        if (aqRateOfChange > ROC_THRESHOLD) {
          rapidRiseAlarm = true;
          alarmClearCounter = 0;
          if (ledEnabled) digitalWrite(ONBOARD_LED, HIGH);
        } else if (rapidRiseAlarm) {
          alarmClearCounter++;
          if (alarmClearCounter > HYSTERESIS_COUNT) {
            rapidRiseAlarm = false;
            if (ledEnabled) digitalWrite(ONBOARD_LED, LOW);
          }
        }
      }
      prevAQ = currentPPM;
    }

    // --- Save to Live Buffer for exact real-time graph ---
    liveTemp[liveIndex] = currentTemp;
    liveHum[liveIndex] = currentHum;
    liveAQ[liveIndex] = currentPPM;
    
    liveIndex = (liveIndex + 1) % LIVE_SIZE;
    if (liveCount < LIVE_SIZE) liveCount++;
  }
  
  // --- 24-Hour Historical Ring Buffer (60 seconds) ---
  if (now - previousLogMillis >= LOGGING_INTERVAL) {
    previousLogMillis = now;
    
    logBuffer[logIndex].temp = currentTemp;
    logBuffer[logIndex].hum = currentHum;
    logBuffer[logIndex].aq = currentPPM;
    
    logIndex = (logIndex + 1) % LOG_SIZE;
    if (logCount < LOG_SIZE) logCount++;

    rssiHistory[rssiIndex] = WiFi.RSSI();
    rssiIndex = (rssiIndex + 1) % 10;
  }

  // --- MQTT Publishing (30 seconds) ---
  if (mqttEnabled && now - previousMqttMillis > MQTT_INTERVAL) {
    previousMqttMillis = now;
    publishMQTT(currentTemp, currentHum, currentPPM);
  }
}