#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <ArduinoOTA.h>
#include <PubSubClient.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <ArduinoJson.h>
#include <math.h>
#include "local_secrets.h"

// ====== CONFIGURATION ======
// Secrets are provided by include/local_secrets.h (gitignored).

// ====== OTA HARDENING & BEST PRACTICES ======
// OTA Stability depends on:
// 1. WiFi Signal: RSSI > -70 dBm (move closer to router if failing)
// 2. WiFi Band: Locked to 802.11g (20 MHz) for stability, not 11b
// 3. WiFi Power: Disabled sleep mode to maintain connection during transfer
// 4. Loop Priority: ArduinoOTA.handle() gets minimal competing tasks during OTA
// 5. Stall Detection: Monitors 20-second timeout for transfer progress
// 6. Error Reporting: Detailed error messages guide troubleshooting
// 
// If OTA fails during transfer (not authentication):
// - Check WiFi RSSI with: Serial Monitor after connecting
// - Relocate device < 2 meters from router
// - Reduce 2.4GHz interference (microwave, cordless phone, neighbor WiFi)
// - Retry OTA upload; it may succeed on second attempt

// GPIO pins for 8 fans
const int fanPins[8] = {0, 13, 12, 14, 2, 3, 4, 5};

// PWM source control
const int pwmOutputPin = 15; // Internal PWM output
const int pwmSourceSelectPin = 16; // LOW: internal GPIO15 source, HIGH: external analog source
const uint16_t pwmRange = 1023;
uint16_t pwmFrequencyHz = 25000;  // Configurable for frequency variation testing
const unsigned long wifiConnectTimeoutMs = 30000;
const unsigned long wifiReconnectIntervalMs = 10000;
const char *configPath = "/config.json";

// Climate PWM config structure with defaults
struct ClimatePwmConfig {
  uint8_t startupThresholdPercent = 20;
  float baseScore = 18.0f;
  float dewMarginCoeff = 4.0f;
  float dewMarginMultiplier = 16.0f;
  float humidityGapCoeff = 3.0f;
  float humidityGapMax = 24.0f;
  float relHumExcessCoeff = 0.45f;
  float relHumExcessMax = 16.0f;
  float relHumThreshold = 60.0f;
  float outsideHumidityPenalty = -50.0f;
  float pressureCoeff = 0.03f;
  float pressureAdjustMax = 4.0f;
  float referencePressure = 1013.25f;
  uint16_t pwmOverrideDurationSec = 300;  // 5 minutes
  uint8_t disableFanOperation = 0;        // 1 = disabled, 0 = enabled
  uint16_t pwmFrequency = 25000;          // PWM frequency in Hz (100-40000)
};

// MQTT topics configuration
struct MqttTopicsConfig {
  char tempDome[128] = "openknx.0.Sensoren.Raumtemperaturen.Raumtemperatur_Sternwarte_Kuppel";
  char relHumDome[128] = "openknx.0.Sensoren.Relative_Luftfeuchtigkeit.Relative_Luftfeuchte_Kuppel";
  char relHumOutdoors[128] = "openknx.0.Sensoren.Relative_Luftfeuchtigkeit.Relative_Luftfeuchte_Dach";
  char pressureDome[128] = "openknx.0.Sensoren.Wetterstation_Universal.Luftdruck_Kuppel_Sternwarte";
  char pressureOutdoors[128] = "openknx.0.Sensoren.Wetterstation_Universal.Luftdruck";
  char tempOutdoors[128] = "openknx.0.Sensoren.Wetterstation_Universal.Temperatur";
  char absHumRoofMeasured[128] = "openknx.0.Sensoren.Absolute_Luftfeuchtigkeit.Absolute_Luftfeuchte_Dach";
  char absHumDomeMeasured[128] = "openknx.0.Sensoren.Absolute_Luftfeuchtigkeit.Absolute_Luftfeuchte_Kuppel";
};

ClimatePwmConfig climateConfig;
MqttTopicsConfig mqttTopics;

// Forward declarations
bool saveConfig();
bool loadConfig();
void resubscribeMqtt();

bool useInternalPwm = true;
uint8_t fanSpeedPercent = 0;
bool pwmOverrideActive = false;
unsigned long pwmOverrideUntilMs = 0;
bool otaUpdateInProgress = false;
unsigned long otaProgressLastMs = 0;
unsigned long otaProgressTimeoutMs = 20000;  // 20 second timeout for OTA stall detection
bool wifiMacValidated = false;
unsigned long lastWiFiReconnectAttemptMs = 0;

// KNX climate input topics from ioBroker publish mapping
// These are now loaded from config.json, but keep old const char* for reference
// const char *topicKnxTempDome = "openknx.0.Sensoren.Raumtemperaturen.Raumtemperatur_Sternwarte_Kuppel";

// Latest climate readings
float relHumDome = NAN;
float relHumOutdoors = NAN;
float tempDomeC = NAN;
float tempOutdoorsC = NAN;
float pressureDomeHpa = NAN;
float pressureOutdoorsHpa = NAN;
float absHumidityDomeMeasured = NAN;
float absHumidityRoofMeasured = NAN;

// Derived values
float dewPointDomeC = NAN;
float dewPointOutdoorsC = NAN;
float absHumidityDome = NAN;
float absHumidityOutdoors = NAN;

unsigned long lastClimateControlMs = 0;
unsigned long lastMqttReceiveMs = 0;
unsigned long lastAnyMqttReceiveMs = 0;
unsigned long mqttRxCount = 0;
String lastMqttTopic = "";

// Pulse counters
volatile unsigned long pulseCount[8] = {0};
volatile unsigned long lastInterruptTime[8] = {0};  // Debounce timing for each fan
const unsigned long debounceIntervalMicros = 1000;  // Minimum 1ms between counted pulses (prevents bounce)
unsigned int rpm[8] = {0};

// MQTT client
WiFiClient espClient;
PubSubClient mqttClient(espClient);

// Web server
AsyncWebServer server(80);

// ====== HTML Template ======
const char htmlTemplate[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Fan RPM Monitor</title>
  <script src="https://cdnjs.cloudflare.com/ajax/libs/highcharts/11.4.8/highcharts.min.js"></script>
  <style>
    body { font-family: Arial, sans-serif; background: #f4f4f4; margin: 0; padding: 20px; }
    h1 { text-align: center; color: #333; }
    .container { max-width: 900px; margin: auto; background: #fff; padding: 20px; border-radius: 8px; box-shadow: 0 0 10px rgba(0,0,0,0.1); }
    .control-panel { margin: 0 0 20px 0; padding: 14px; border: 1px solid #ddd; border-radius: 8px; background: #fafafa; }
    .climate-panel { margin: 0 0 20px 0; padding: 14px; border: 1px solid #ddd; border-radius: 8px; background: #fafafa; }
    .control-row { display: flex; flex-wrap: wrap; gap: 12px; align-items: center; }
    .control-row label { font-weight: 600; }
    .control-row input[type="number"] { width: 90px; padding: 6px; }
    .control-row button { padding: 7px 14px; cursor: pointer; }
    .control-row button:disabled { opacity: 0.5; cursor: not-allowed; }
    #controlStatus { margin-top: 8px; color: #444; font-size: 0.95em; }
    #mqttStatus { margin-bottom: 8px; font-size: 0.9em; padding: 5px 10px; border-radius: 4px; display: inline-block; }
    .mqtt-ok { background: #e6f4ea; color: #1a7a2e; border: 1px solid #a8d5b0; }
    .mqtt-warn { background: #fff8e1; color: #7a5c00; border: 1px solid #ffe082; }
    .mqtt-err { background: #fdecea; color: #b00020; border: 1px solid #f5c6cb; }
    .climate-columns { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 14px; }
    .climate-section { background: #fff; border: 1px solid #e6e6e6; border-radius: 8px; padding: 12px; }
    .climate-section-title { font-size: 1em; font-weight: 700; color: #333; margin-bottom: 10px; }
    .climate-grid { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 10px; }
    .climate-item { background: #fff; border: 1px solid #e6e6e6; border-radius: 6px; padding: 10px 12px; }
    .climate-spacer { visibility: hidden; }
    .climate-label { font-size: 0.85em; color: #666; margin-bottom: 4px; }
    .climate-value { font-size: 1.1em; font-weight: 600; color: #222; }
    .climate-full-width { margin-top: 14px; }
    .climate-full-width .climate-item { text-align: center; }
    .climate-note { margin-top: 10px; color: #666; font-size: 0.85em; }
    .mqtt-debug { margin-top: 8px; color: #555; font-size: 0.8em; word-break: break-all; }
    #humidityDeltaChart { height: 240px; margin-bottom: 20px; }
    .risk-legend { margin: -8px 0 16px 0; font-size: 0.85em; color: #444; display: flex; flex-wrap: wrap; gap: 12px; align-items: center; }
    .risk-chip { display: inline-flex; align-items: center; gap: 6px; }
    .risk-dot { width: 10px; height: 10px; border-radius: 50%; display: inline-block; }
    #rpmChart { height: 320px; margin-bottom: 20px; }
    #historyChart { height: 360px; margin-bottom: 10px; }
    footer { text-align: center; margin-top: 20px; font-size: 0.9em; color: #666; }
    @media (max-width: 760px) {
      .climate-columns { grid-template-columns: 1fr; }
      .climate-grid { grid-template-columns: 1fr; }
    }
  </style>
</head>
<body>
  <div class="container">
    <h1>Fan RPM Monitor</h1>
    <div class="climate-panel">
      <div id="mqttStatus" class="mqtt-err">MQTT: unknown</div>
      <div class="climate-columns">
        <div class="climate-section">
          <div class="climate-section-title">Dome</div>
          <div class="climate-grid">
            <div class="climate-item"><div class="climate-label">RH</div><div class="climate-value" id="climateRhDome">--</div></div>
            <div class="climate-item"><div class="climate-label">Temp</div><div class="climate-value" id="climateTempDome">--</div></div>
            <div class="climate-item"><div class="climate-label">Dew Point</div><div class="climate-value" id="climateDewPointDome">--</div></div>
            <div class="climate-item"><div class="climate-label">Pressure</div><div class="climate-value" id="climatePressureDome">--</div></div>
            <div class="climate-item"><div class="climate-label">Calc. Abs Humidity</div><div class="climate-value" id="climateAbsHumidityDomeCalc">--</div></div>
            <div class="climate-item"><div class="climate-label">Meas. Abs Humidity</div><div class="climate-value" id="climateAbsHumidityDomeMeasured">--</div></div>
          </div>
        </div>
        <div class="climate-section">
          <div class="climate-section-title">Outdoors</div>
          <div class="climate-grid">
            <div class="climate-item"><div class="climate-label">RH</div><div class="climate-value" id="climateRhOutdoors">--</div></div>
            <div class="climate-item"><div class="climate-label">Temp</div><div class="climate-value" id="climateTempOutdoors">--</div></div>
            <div class="climate-item"><div class="climate-label">Dew Point</div><div class="climate-value" id="climateDewPointOutdoors">--</div></div>
            <div class="climate-item"><div class="climate-label">Pressure</div><div class="climate-value" id="climatePressureOutdoors">--</div></div>
            <div class="climate-item"><div class="climate-label">Calc. Abs Humidity</div><div class="climate-value" id="climateAbsHumidityOutdoorsCalc">--</div></div>
            <div class="climate-item"><div class="climate-label">Meas. Abs Humidity</div><div class="climate-value" id="climateAbsHumidityRoofMeasured">--</div></div>
          </div>
        </div>
      </div>
      <div class="climate-full-width">
        <div class="climate-item"><div class="climate-label">Smart PWM Speed</div><div class="climate-value" id="climateSmartPwmPercent" style="border-radius: 4px; padding: 2px 6px; text-align: center;">--</div></div>
      </div>
      <div class="climate-note">Measured absolute humidity values are display-only. Smart PWM control uses the derived values from temperature and relative humidity. Automatic PWM values below 20% are forced to 0% because the fans do not start reliably below that level.</div>
    </div>
    <div id="humidityDeltaChart"></div>
    <div class="risk-legend" id="humidityRiskLegend">
      <span>Condensation Risk:</span>
      <span class="risk-chip"><span class="risk-dot" style="background:#d73027;"></span>High (dew margin ≤ 1.0 C)</span>
      <span class="risk-chip"><span class="risk-dot" style="background:#f39c12;"></span>Medium (dew margin ≤ 3.0 C)</span>
      <span class="risk-chip"><span class="risk-dot" style="background:#2c7fb8;"></span>Low (dew margin &gt; 3.0 C)</span>
    </div>
    <div id="rpmChart"></div>
    <div id="historyChart"></div>

    <div class="control-panel">
      <div class="control-row">
        <label>
          <input type="checkbox" id="internalPwmToggle" checked>
          Use internal PWM on GPIO15 (GPIO16 HIGH)
        </label>
        <label for="fanSpeedInput">Fan speed (%)</label>
        <input type="number" id="fanSpeedInput" min="0" max="100" value="0">
        <button type="button" id="applyControlButton">Apply</button>
      </div>
      <div id="controlStatus">Source: external PWM input (GPIO16 LOW)</div>
    </div>

    <div class="control-panel" id="configPanel">
      <div style="font-weight: 600; font-size: 1.05em; cursor: pointer; user-select: none; padding: 4px; margin: -4px;" id="cfgToggleHeader">
        ⚙️ <span id="cfgToggleText">Climate Config</span>
      </div>
      <div id="cfgContent" style="display: none; margin-top: 14px;">
        <div class="climate-columns" style="gap: 20px;">
          <div style="background: #f9f9f9; padding: 12px; border-radius: 6px;">
            <div style="font-weight: 600; margin-bottom: 12px; color: #333;">Thresholds & Weights</div>
            <div style="display: grid; grid-template-columns: 1fr; gap: 10px; font-size: 0.95em;">
              <div><label>Startup Threshold (%) <input type="number" id="cfgStartup" min="0" max="100" step="1" style="width: 70px; padding: 4px;"></label></div>
              <div><label>Base Score <input type="number" id="cfgBase" min="0" max="50" step="0.5" style="width: 70px; padding: 4px;"></label></div>
              <div><label>RH Threshold (%) <input type="number" id="cfgRhThreshold" min="20" max="80" step="1" style="width: 70px; padding: 4px;"></label></div>
              <div><label>RH Excess Coeff <input type="number" id="cfgRhExcessCoeff" min="0" max="2" step="0.05" style="width: 70px; padding: 4px;"></label></div>
              <div><label>RH Excess Max <input type="number" id="cfgRhExcessMax" min="5" max="30" step="1" style="width: 70px; padding: 4px;"></label></div>
            </div>
          </div>
          <div style="background: #f9f9f9; padding: 12px; border-radius: 6px;">
            <div style="font-weight: 600; margin-bottom: 12px; color: #333;">Advanced Parameters</div>
            <div style="display: grid; grid-template-columns: 1fr; gap: 10px; font-size: 0.95em;">
              <div><label>Dew Margin Coeff <input type="number" id="cfgDewMarginCoeff" min="0" max="10" step="0.5" style="width: 70px; padding: 4px;"></label></div>
              <div><label>Dew Margin Multiplier <input type="number" id="cfgDewMarginMult" min="5" max="40" step="1" style="width: 70px; padding: 4px;"></label></div>
              <div><label>Humidity Gap Coeff <input type="number" id="cfgHumidityCoeff" min="0.5" max="10" step="0.5" style="width: 70px; padding: 4px;"></label></div>
              <div><label>Humidity Gap Max <input type="number" id="cfgHumidityMax" min="10" max="50" step="1" style="width: 70px; padding: 4px;"></label></div>
            </div>
          </div>
          <div style="background: #f9f9f9; padding: 12px; border-radius: 6px;">
            <div style="font-weight: 600; margin-bottom: 12px; color: #333;">Pressure & Penalties</div>
            <div style="display: grid; grid-template-columns: 1fr; gap: 10px; font-size: 0.95em;">
              <div><label>Reference Pressure (hPa) <input type="number" id="cfgRefPressure" min="1000" max="1030" step="0.1" style="width: 70px; padding: 4px;"></label></div>
              <div><label>Pressure Coeff <input type="number" id="cfgPressureCoeff" min="0" max="0.1" step="0.005" style="width: 70px; padding: 4px;"></label></div>
              <div><label>Pressure Adjust Max <input type="number" id="cfgPressureMax" min="1" max="10" step="0.5" style="width: 70px; padding: 4px;"></label></div>
              <div><label>Outside Humidity Penalty <input type="number" id="cfgOutsidePenalty" min="-100" max="0" step="5" style="width: 70px; padding: 4px;"></label></div>
              <div><label>Override Duration (sec) <input type="number" id="cfgOverrideDur" min="60" max="3600" step="60" style="width: 70px; padding: 4px;"></label></div>
              <div><label><input type="checkbox" id="cfgDisableFan"> Disable Fan Operation</label></div>
            </div>
          </div>
          <div style="background: #f9f9f9; padding: 12px; border-radius: 6px;">
            <div style="font-weight: 600; margin-bottom: 12px; color: #333;">PWM Test (Fan Speed Variation Diagnosis)</div>
            <div style="display: grid; grid-template-columns: 1fr; gap: 10px; font-size: 0.95em;">
              <div><label>PWM Frequency (Hz) <input type="number" id="cfgPwmFreq" min="100" max="40000" step="100" style="width: 100px; padding: 4px;"></label></div>
              <div style="font-size: 0.85em; color: #666;">Test different PWM frequencies to see if fan speed variation changes. Typical: 25000 Hz. Try 1000, 5000, 10000 Hz.</div>
            </div>
          </div>
          <div style="background: #f9f9f9; padding: 12px; border-radius: 6px;">
            <div style="font-weight: 600; margin-bottom: 12px; color: #333;">MQTT Topics</div>
            <div style="display: grid; grid-template-columns: 1fr; gap: 10px; font-size: 0.90em;">
              <div><label>Dome Temp: <input type="text" id="cfgMqttTempDome" style="width: 100%; padding: 4px; box-sizing: border-box; font-size: 0.9em;"></label></div>
              <div><label>Dome RH: <input type="text" id="cfgMqttRelHumDome" style="width: 100%; padding: 4px; box-sizing: border-box; font-size: 0.9em;"></label></div>
              <div><label>Outdoors RH: <input type="text" id="cfgMqttRelHumOutdoors" style="width: 100%; padding: 4px; box-sizing: border-box; font-size: 0.9em;"></label></div>
              <div><label>Dome Pressure: <input type="text" id="cfgMqttPressureDome" style="width: 100%; padding: 4px; box-sizing: border-box; font-size: 0.9em;"></label></div>
              <div><label>Pressure: <input type="text" id="cfgMqttPressure" style="width: 100%; padding: 4px; box-sizing: border-box; font-size: 0.9em;"></label></div>
              <div><label>Outdoors Temp: <input type="text" id="cfgMqttTempOutdoors" style="width: 100%; padding: 4px; box-sizing: border-box; font-size: 0.9em;"></label></div>
              <div><label>Roof Abs. Hum: <input type="text" id="cfgMqttAbsHumRoof" style="width: 100%; padding: 4px; box-sizing: border-box; font-size: 0.9em;"></label></div>
              <div><label>Dome Abs. Hum: <input type="text" id="cfgMqttAbsHumDome" style="width: 100%; padding: 4px; box-sizing: border-box; font-size: 0.9em;"></label></div>
            </div>
          </div>
        </div>
        <div style="margin-top: 14px; display: flex; gap: 10px; flex-wrap: wrap;">
          <button type="button" id="cfgLoadBtn" style="padding: 7px 14px; cursor: pointer;">Load from Device</button>
          <button type="button" id="cfgSaveBtn" style="padding: 7px 14px; cursor: pointer;">Save to Device</button>
          <button type="button" id="cfgResetBtn" style="padding: 7px 14px; cursor: pointer; background: #f5a623;">Reset to Defaults</button>
        </div>
        <div id="cfgStatus" style="margin-top: 10px; color: #666; font-size: 0.9em;"></div>
      </div>
    </div>

    <footer>Updated every 2 seconds</footer>
  </div>

  <script>
    const fanLabels = ['Fan 1', 'Fan 2', 'Fan 3', 'Fan 4', 'Fan 5', 'Fan 6', 'Fan 7', 'Fan 8'];
    const maxRpm = 2000;
    const sampleIntervalMs = 2000;
    const historyWindowMs = 30 * 60 * 1000;
    const maxHistoryPoints = Math.floor(historyWindowMs / sampleIntervalMs);

    function rpmToColor(value) {
      if (value < 600) return '#2d7ff9';     // low
      if (value < 1200) return '#f5a623';    // medium
      return '#e74c3c';                      // high
    }

    function pwmToColor(value) {
      if (value < 34) return '#2d7ff9';      // low (blue)
      if (value < 67) return '#f5a623';     // medium (orange)
      return '#e74c3c';                     // high (red)
    }

    function toChartPoints(values) {
      return values.map((value) => ({ y: value, color: rpmToColor(value) }));
    }

    function toPressureDeltaSeries(deltaHpa) {
      if (!Number.isFinite(Number(deltaHpa))) {
        return fanLabels.map(() => null);
      }
      const delta = Number(deltaHpa);
      return fanLabels.map(() => delta);
    }

    function toAbsHumidityDelta(value) {
      if (!Number.isFinite(Number(value))) {
        return null;
      }
      return Number(value);
    }

    function toDewMargin(tempDomeC, dewPointDomeC) {
      if (!Number.isFinite(Number(tempDomeC)) || !Number.isFinite(Number(dewPointDomeC))) {
        return null;
      }
      return Number(tempDomeC) - Number(dewPointDomeC);
    }

    function getDewRiskColor(dewMarginC) {
      if (!Number.isFinite(Number(dewMarginC))) {
        return '#2c7fb8';
      }
      if (dewMarginC <= 1.0) {
        return '#d73027';
      }
      if (dewMarginC <= 3.0) {
        return '#f39c12';
      }
      return '#2c7fb8';
    }

    let humidityDeltaChart = null;
    let chart = null;
    let historyChart = null;
    const humidityDeltaChartContainer = document.getElementById('humidityDeltaChart');
    const chartContainer = document.getElementById('rpmChart');
    const historyContainer = document.getElementById('historyChart');
    const internalPwmToggle = document.getElementById('internalPwmToggle');
    const fanSpeedInput = document.getElementById('fanSpeedInput');
    const applyControlButton = document.getElementById('applyControlButton');
    const controlStatus = document.getElementById('controlStatus');
    const mqttStatusEl = document.getElementById('mqttStatus');

    function updateMqttStatusUi(connected, lastReceiveSec) {
      if (!connected) {
        mqttStatusEl.textContent = 'MQTT: disconnected';
        mqttStatusEl.className = 'mqtt-err';
      } else if (lastReceiveSec === null || lastReceiveSec > 120) {
        mqttStatusEl.textContent = 'MQTT: connected, no data received yet';
        mqttStatusEl.className = 'mqtt-warn';
      } else {
        const timestamp = new Date(Date.now() - lastReceiveSec * 1000).toLocaleTimeString();
        mqttStatusEl.textContent = `MQTT: connected, last data ${lastReceiveSec}s ago at ${timestamp}`;
        mqttStatusEl.className = 'mqtt-ok';
      }
    }

    const climateElements = {
      rhDome: document.getElementById('climateRhDome'),
      rhOutdoors: document.getElementById('climateRhOutdoors'),
      tempDome: document.getElementById('climateTempDome'),
      tempOutdoors: document.getElementById('climateTempOutdoors'),
      pressureDome: document.getElementById('climatePressureDome'),
      pressureOutdoors: document.getElementById('climatePressureOutdoors'),
      dewPointDome: document.getElementById('climateDewPointDome'),
      dewPointOutdoors: document.getElementById('climateDewPointOutdoors'),
      absHumidityDomeCalc: document.getElementById('climateAbsHumidityDomeCalc'),
      absHumidityOutdoorsCalc: document.getElementById('climateAbsHumidityOutdoorsCalc'),
      absHumidityDomeMeasured: document.getElementById('climateAbsHumidityDomeMeasured'),
      absHumidityRoofMeasured: document.getElementById('climateAbsHumidityRoofMeasured')
    };

    let speedDirty = false;

    function clampPercent(value) {
      const numeric = Number(value);
      if (!Number.isFinite(numeric)) return 0;
      return Math.max(0, Math.min(100, Math.round(numeric)));
    }

    function formatClimateValue(value, unit) {
      if (value === null || value === undefined || !Number.isFinite(Number(value))) {
        return '--';
      }
      return `${Number(value).toFixed(2)} ${unit}`;
    }

    function updateClimateUi(climate, pwmPercent) {
      climateElements.rhDome.textContent = formatClimateValue(climate.rh_dome, '%');
      climateElements.rhOutdoors.textContent = formatClimateValue(climate.rh_outdoors, '%');
      climateElements.tempDome.textContent = formatClimateValue(climate.temp_dome_c, 'C');
      climateElements.tempOutdoors.textContent = formatClimateValue(climate.temp_outdoors_c, 'C');
      climateElements.pressureDome.textContent = formatClimateValue(climate.pressure_dome_hpa, 'hPa');
      climateElements.pressureOutdoors.textContent = formatClimateValue(climate.pressure_outdoors_hpa, 'hPa');
      climateElements.dewPointDome.textContent = formatClimateValue(climate.dew_point_dome_c, 'C');
      climateElements.dewPointOutdoors.textContent = formatClimateValue(climate.dew_point_outdoors_c, 'C');
      climateElements.absHumidityDomeCalc.textContent = formatClimateValue(climate.abs_humidity_dome_gm3, 'g/m3');
      climateElements.absHumidityOutdoorsCalc.textContent = formatClimateValue(climate.abs_humidity_outdoors_gm3, 'g/m3');
      climateElements.absHumidityDomeMeasured.textContent = formatClimateValue(climate.abs_humidity_dome_measured_gm3, 'g/m3');
      climateElements.absHumidityRoofMeasured.textContent = formatClimateValue(climate.abs_humidity_roof_measured_gm3, 'g/m3');
      
      const pwmEl = document.getElementById('climateSmartPwmPercent');
      if (pwmPercent !== null && pwmPercent !== undefined) {
        pwmEl.textContent = `${pwmPercent}%`;
        pwmEl.style.backgroundColor = pwmToColor(pwmPercent);
        pwmEl.style.color = '#fff';
      } else {
        pwmEl.textContent = '--';
        pwmEl.style.backgroundColor = '';
        pwmEl.style.color = '';
      }
    }

    function updateControlUi(data) {
      if (!speedDirty) {
        fanSpeedInput.value = clampPercent(data.fan_speed_percent);
      }
      internalPwmToggle.checked = !!data.pwm_internal;
      applyControlButton.disabled = !data.pwm_internal;
      applyControlButton.textContent = data.pwm_override_active ? 'Auto Control' : 'Manual Override';
      fanSpeedInput.disabled = !data.pwm_override_active || !data.pwm_internal;
      if (!data.pwm_internal) {
        controlStatus.textContent = 'Source: external PWM input (GPIO16 LOW)';
      } else if (data.pwm_override_active) {
        controlStatus.textContent = `Source: manual override on GPIO15 (GPIO16 HIGH), speed ${clampPercent(data.fan_speed_percent)}%`;
      } else {
        controlStatus.textContent = `Source: auto climate control on GPIO15 (GPIO16 HIGH), speed ${clampPercent(data.fan_speed_percent)}%`;
      }
    }

    function setSourceInternal(internal) {
      fetch(`/set_pwm?internal=${internal ? 1 : 0}`)
        .then(response => response.json())
        .then(data => {
          updateControlUi(data);
        })
        .catch(() => {
          controlStatus.textContent = 'Failed to switch PWM source';
        });
    }

    function applyFanSpeed() {
      if (!internalPwmToggle.checked) {
        return;
      }

      if (applyControlButton.textContent === 'Auto Control') {
        fetch('/set_pwm?stop_override=1')
          .then(response => response.json())
          .then(data => {
            speedDirty = false;
            updateControlUi(data);
          })
          .catch(() => {
            controlStatus.textContent = 'Failed to switch to auto control';
          });
        return;
      }

      const speed = clampPercent(fanSpeedInput.value);

      fetch(`/set_pwm?speed=${speed}`)
        .then(response => response.json())
        .then(data => {
          speedDirty = false;
          updateControlUi(data);
        })
        .catch(() => {
          controlStatus.textContent = 'Failed to apply PWM speed';
        });
    }

    applyControlButton.addEventListener('click', applyFanSpeed);
    internalPwmToggle.addEventListener('change', () => { setSourceInternal(internalPwmToggle.checked); });
    fanSpeedInput.addEventListener('input', () => {
      speedDirty = true;
      if (!fanSpeedInput.disabled) {
        const speed = clampPercent(fanSpeedInput.value);
        fetch(`/set_pwm?speed=${speed}`)
          .then(response => response.json())
          .then(data => { updateControlUi(data); })
          .catch(() => { controlStatus.textContent = 'Failed to apply PWM speed'; });
      }
    });

    if (window.Highcharts) {
      Highcharts.setOptions({
        accessibility: { enabled: false }
      });

      humidityDeltaChart = Highcharts.chart('humidityDeltaChart', {
        chart: { type: 'spline' },
        title: { text: 'Humidity Delta and Dew Margin (Dome)' },
        xAxis: {
          type: 'datetime',
          title: { text: 'Time' }
        },
        yAxis: [{
          title: { text: 'Delta (g/m3)' },
          plotLines: [{
            value: 0,
            color: '#888',
            width: 1,
            dashStyle: 'ShortDot'
          }]
        }, {
          title: { text: 'Dew Point Margin (C)' },
          opposite: true,
          plotLines: [{
            value: 0,
            color: '#d73027',
            width: 1,
            dashStyle: 'ShortDot'
          }]
        }],
        tooltip: {
          shared: true,
          xDateFormat: '%H:%M:%S'
        },
        series: [{
          name: 'Abs Humidity Delta',
          data: [],
          yAxis: 0,
          color: '#2c7fb8',
          lineWidth: 2,
          marker: { enabled: false },
          tooltip: { valueSuffix: ' g/m3' }
        }, {
          name: 'Dew Point Margin',
          data: [],
          yAxis: 1,
          color: '#2c7fb8',
          lineWidth: 2,
          marker: { enabled: false },
          dashStyle: 'ShortDash',
          tooltip: { valueSuffix: ' C' }
        }],
        credits: { enabled: false }
      });

      chart = Highcharts.chart('rpmChart', {
        chart: { type: 'column' },
        title: { text: 'Live Fan Speeds' },
        xAxis: { categories: fanLabels },
        yAxis: [{
          min: 0,
          max: maxRpm,
          title: { text: 'RPM' }
        }, {
          title: { text: 'Pressure Delta (hPa)' },
          opposite: true
        }],
        legend: { enabled: true },
        series: [{
          name: 'RPM',
          data: toChartPoints([0, 0, 0, 0, 0, 0, 0, 0])
        }, {
          type: 'spline',
          name: 'Pressure Delta (Dome - Ambient)',
          data: toPressureDeltaSeries(null),
          yAxis: 1,
          color: '#1f7a8c',
          marker: { enabled: false },
          lineWidth: 2,
          dashStyle: 'ShortDash'
        }],
        credits: { enabled: false }
      });

      historyChart = Highcharts.chart('historyChart', {
        chart: { type: 'spline' },
        title: { text: 'Fan Speed History (Last 30 Minutes)' },
        xAxis: {
          type: 'datetime',
          title: { text: 'Time' }
        },
        yAxis: [{
          min: 0,
          max: maxRpm,
          title: { text: 'RPM' }
        }, {
          min: 0,
          max: 100,
          title: { text: 'PWM %' },
          opposite: true
        }],
        tooltip: {
          shared: true,
          xDateFormat: '%H:%M:%S'
        },
        series: fanLabels.map((label) => ({
          name: label,
          data: [],
          yAxis: 0
        })).concat([{
          name: 'PWM %',
          data: [],
          yAxis: 1,
          color: '#8e44ad',
          lineWidth: 2,
          dashStyle: 'ShortDot'
        }]),
        credits: { enabled: false }
      });
    } else {
      const fallback = '<div style="padding:16px; text-align:center; color:#b30000; background:#fff3f3; border:1px solid #ffd0d0; border-radius:6px;">Highcharts could not be loaded from CDN (403/network block).</div>';
      humidityDeltaChartContainer.innerHTML = fallback;
      chartContainer.innerHTML = fallback;
      historyContainer.innerHTML = fallback;
    }

    function updateData() {
      fetch('/data')
        .then(response => response.json())
        .then(data => {
          updateControlUi(data);
          updateMqttStatusUi(data.mqtt_connected, data.mqtt_last_receive_sec);
          updateClimateUi(data.climate, data.fan_speed_percent);

          if (chart) {
            chart.series[0].setData(toChartPoints(data.rpm), true, false, false);
            chart.series[1].setData(toPressureDeltaSeries(data.climate.pressure_delta_hpa), true, false, false);
          }

          if (humidityDeltaChart) {
            const now = Date.now();
            const absHumDelta = toAbsHumidityDelta(data.climate.abs_humidity_dome_gm3 - data.climate.abs_humidity_outdoors_gm3);
            const dewMargin = toDewMargin(data.climate.temp_dome_c, data.climate.dew_point_dome_c);
            const riskColor = getDewRiskColor(dewMargin);
            const shouldShiftDelta = humidityDeltaChart.series[0].data.length >= maxHistoryPoints;

            humidityDeltaChart.series[0].update({ color: riskColor }, false);
            humidityDeltaChart.series[1].update({ color: riskColor }, false);
            humidityDeltaChart.series[0].addPoint([now, absHumDelta], false, shouldShiftDelta, false);
            humidityDeltaChart.series[1].addPoint([now, dewMargin], false, shouldShiftDelta, false);
            humidityDeltaChart.redraw();
          }

          if (historyChart) {
            const now = Date.now();
            for (let i = 0; i < fanLabels.length; i++) {
              const shouldShift = historyChart.series[i].data.length >= maxHistoryPoints;
              historyChart.series[i].addPoint([now, data.rpm[i]], false, shouldShift, false);
            }

            const pwmSeries = historyChart.series[fanLabels.length];
            const shouldShiftPwm = pwmSeries.data.length >= maxHistoryPoints;
            pwmSeries.addPoint([now, clampPercent(data.fan_speed_percent)], false, shouldShiftPwm, false);

            historyChart.redraw();
          }
        })
        .catch((error) => {
          // Keep last values shown if request fails.
          console.error('Data fetch error:', error);
        });
    }

    updateData();
    setInterval(updateData, 2000);

    // Configuration panel management
    const configPanel = document.getElementById('configPanel');
    const cfgContent = document.getElementById('cfgContent');
    const cfgToggleHeader = document.getElementById('cfgToggleHeader');
    const cfgToggleText = document.getElementById('cfgToggleText');
    const cfgLoadBtn = document.getElementById('cfgLoadBtn');
    const cfgSaveBtn = document.getElementById('cfgSaveBtn');
    const cfgResetBtn = document.getElementById('cfgResetBtn');
    const cfgStatus = document.getElementById('cfgStatus');

    const configInputs = {
      startup: document.getElementById('cfgStartup'),
      base: document.getElementById('cfgBase'),
      dewMarginCoeff: document.getElementById('cfgDewMarginCoeff'),
      dewMarginMult: document.getElementById('cfgDewMarginMult'),
      humidityCoeff: document.getElementById('cfgHumidityCoeff'),
      humidityMax: document.getElementById('cfgHumidityMax'),
      rhExcessCoeff: document.getElementById('cfgRhExcessCoeff'),
      rhExcessMax: document.getElementById('cfgRhExcessMax'),
      rhThreshold: document.getElementById('cfgRhThreshold'),
      outsidePenalty: document.getElementById('cfgOutsidePenalty'),
      refPressure: document.getElementById('cfgRefPressure'),
      pressureCoeff: document.getElementById('cfgPressureCoeff'),
      pressureMax: document.getElementById('cfgPressureMax'),
      overrideDur: document.getElementById('cfgOverrideDur'),
      disableFan: document.getElementById('cfgDisableFan'),
      pwmFreq: document.getElementById('cfgPwmFreq'),
      mqttTempDome: document.getElementById('cfgMqttTempDome'),
      mqttRelHumDome: document.getElementById('cfgMqttRelHumDome'),
      mqttRelHumOutdoors: document.getElementById('cfgMqttRelHumOutdoors'),
      mqttPressureDome: document.getElementById('cfgMqttPressureDome'),
      mqttPressure: document.getElementById('cfgMqttPressure'),
      mqttTempOutdoors: document.getElementById('cfgMqttTempOutdoors'),
      mqttAbsHumRoof: document.getElementById('cfgMqttAbsHumRoof'),
      mqttAbsHumDome: document.getElementById('cfgMqttAbsHumDome')
    };

    function setConfigStatus(message, isError) {
      cfgStatus.textContent = message;
      cfgStatus.style.color = isError ? '#b00020' : '#1a7a2e';
    }

    function loadConfigFromDevice() {
      cfgStatus.textContent = 'Loading...';
      cfgStatus.style.color = '#666';
      fetch('/api/config')
        .then(response => response.json())
        .then(data => {
          configInputs.startup.value = data.startupThresholdPercent;
          configInputs.base.value = data.baseScore;
          configInputs.dewMarginCoeff.value = data.dewMarginCoeff;
          configInputs.dewMarginMult.value = data.dewMarginMultiplier;
          configInputs.humidityCoeff.value = data.humidityGapCoeff;
          configInputs.humidityMax.value = data.humidityGapMax;
          configInputs.rhExcessCoeff.value = data.relHumExcessCoeff;
          configInputs.rhExcessMax.value = data.relHumExcessMax;
          configInputs.rhThreshold.value = data.relHumThreshold;
          configInputs.outsidePenalty.value = data.outsideHumidityPenalty;
          configInputs.refPressure.value = data.referencePressure;
          configInputs.pressureCoeff.value = data.pressureCoeff;
          configInputs.pressureMax.value = data.pressureAdjustMax;
          configInputs.overrideDur.value = data.pwmOverrideDurationSec;
          configInputs.disableFan.checked = data.disableFanOperation ? true : false;
          configInputs.pwmFreq.value = data.pwmFrequency || 25000;
          if (data.mqtt) {
            configInputs.mqttTempDome.value = data.mqtt.tempDome || '';
            configInputs.mqttRelHumDome.value = data.mqtt.relHumDome || '';
            configInputs.mqttRelHumOutdoors.value = data.mqtt.relHumOutdoors || '';
            configInputs.mqttPressureDome.value = data.mqtt.pressureDome || '';
            configInputs.mqttPressure.value = data.mqtt.pressureOutdoors || '';
            configInputs.mqttTempOutdoors.value = data.mqtt.tempOutdoors || '';
            configInputs.mqttAbsHumRoof.value = data.mqtt.absHumRoofMeasured || '';
            configInputs.mqttAbsHumDome.value = data.mqtt.absHumDomeMeasured || '';
          }
          setConfigStatus('Configuration loaded successfully', false);
        })
        .catch(() => {
          setConfigStatus('Failed to load configuration', true);
        });
    }

    function saveConfigToDevice() {
      cfgStatus.textContent = 'Saving...';
      cfgStatus.style.color = '#666';

      const payload = {
        startupThresholdPercent: parseInt(configInputs.startup.value),
        baseScore: parseFloat(configInputs.base.value),
        dewMarginCoeff: parseFloat(configInputs.dewMarginCoeff.value),
        dewMarginMultiplier: parseFloat(configInputs.dewMarginMult.value),
        humidityGapCoeff: parseFloat(configInputs.humidityCoeff.value),
        humidityGapMax: parseFloat(configInputs.humidityMax.value),
        relHumExcessCoeff: parseFloat(configInputs.rhExcessCoeff.value),
        relHumExcessMax: parseFloat(configInputs.rhExcessMax.value),
        relHumThreshold: parseFloat(configInputs.rhThreshold.value),
        outsideHumidityPenalty: parseFloat(configInputs.outsidePenalty.value),
        referencePressure: parseFloat(configInputs.refPressure.value),
        pressureCoeff: parseFloat(configInputs.pressureCoeff.value),
        pressureAdjustMax: parseFloat(configInputs.pressureMax.value),
        pwmOverrideDurationSec: parseInt(configInputs.overrideDur.value),
        disableFanOperation: configInputs.disableFan.checked ? 1 : 0,
        pwmFrequency: parseInt(configInputs.pwmFreq.value),
        mqtt: {
          tempDome: configInputs.mqttTempDome.value,
          relHumDome: configInputs.mqttRelHumDome.value,
          relHumOutdoors: configInputs.mqttRelHumOutdoors.value,
          pressureDome: configInputs.mqttPressureDome.value,
          pressureOutdoors: configInputs.mqttPressure.value,
          tempOutdoors: configInputs.mqttTempOutdoors.value,
          absHumRoofMeasured: configInputs.mqttAbsHumRoof.value,
          absHumDomeMeasured: configInputs.mqttAbsHumDome.value
        }
      };

      fetch('/api/config', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload)
      })
        .then(response => response.json())
        .then(data => {
          if (data.status === 'saved') {
            setConfigStatus('Configuration saved successfully', false);
          } else if (data.error === 'ota_in_progress') {
            setConfigStatus('Cannot save during OTA update', true);
          } else {
            setConfigStatus('Save failed: ' + (data.error || 'unknown error'), true);
          }
        })
        .catch(() => {
          setConfigStatus('Failed to save configuration', true);
        });
    }

    function resetToDefaults() {
      configInputs.startup.value = 20;
      configInputs.base.value = 18.0;
      configInputs.dewMarginCoeff.value = 4.0;
      configInputs.dewMarginMult.value = 16.0;
      configInputs.humidityCoeff.value = 3.0;
      configInputs.humidityMax.value = 24.0;
      configInputs.rhExcessCoeff.value = 0.45;
      configInputs.rhExcessMax.value = 16.0;
      configInputs.rhThreshold.value = 60.0;
      configInputs.outsidePenalty.value = -50.0;
      configInputs.refPressure.value = 1013.25;
      configInputs.pressureCoeff.value = 0.03;
      configInputs.pressureMax.value = 4.0;
      configInputs.overrideDur.value = 300;
      configInputs.disableFan.checked = false;
      configInputs.pwmFreq.value = 25000;
      configInputs.mqttTempDome.value = "openknx.0.Sensoren.Raumtemperaturen.Raumtemperatur_Sternwarte_Kuppel";
      configInputs.mqttRelHumDome.value = "openknx.0.Sensoren.Relative_Luftfeuchtigkeit.Relative_Luftfeuchte_Kuppel";
      configInputs.mqttRelHumOutdoors.value = "openknx.0.Sensoren.Relative_Luftfeuchtigkeit.Relative_Luftfeuchte_Dach";
      configInputs.mqttPressureDome.value = "openknx.0.Sensoren.Wetterstation_Universal.Luftdruck_Kuppel_Sternwarte";
      configInputs.mqttPressure.value = "openknx.0.Sensoren.Wetterstation_Universal.Luftdruck";
      configInputs.mqttTempOutdoors.value = "openknx.0.Sensoren.Wetterstation_Universal.Temperatur";
      configInputs.mqttAbsHumRoof.value = "openknx.0.Sensoren.Absolute_Luftfeuchtigkeit.Absolute_Luftfeuchte_Dach";
      configInputs.mqttAbsHumDome.value = "openknx.0.Sensoren.Absolute_Luftfeuchtigkeit.Absolute_Luftfeuchte_Kuppel";
      setConfigStatus('Reset to defaults', false);
    }

    cfgToggleHeader.addEventListener('click', () => {
      if (cfgContent.style.display === 'none') {
        cfgContent.style.display = 'block';
        cfgToggleText.textContent = 'Climate Config (Collapse)';
        loadConfigFromDevice();
      } else {
        cfgContent.style.display = 'none';
        cfgToggleText.textContent = 'Climate Config';
      }
    });

    cfgLoadBtn.addEventListener('click', loadConfigFromDevice);
    cfgSaveBtn.addEventListener('click', saveConfigToDevice);
    cfgResetBtn.addEventListener('click', resetToDefaults);
  </script>
</body>
</html>
)rawliteral";

// ====== INTERRUPT HANDLERS ======
// Debounced interrupt handler: only count pulse if minimum interval has passed
#define DEBOUNCED_ISR(index) \
  void IRAM_ATTR tachISR##index() { \
    unsigned long now = micros(); \
    if ((now - lastInterruptTime[index]) >= debounceIntervalMicros) { \
      pulseCount[index]++; \
      lastInterruptTime[index] = now; \
    } \
  }

DEBOUNCED_ISR(0)
DEBOUNCED_ISR(1)
DEBOUNCED_ISR(2)
DEBOUNCED_ISR(3)
DEBOUNCED_ISR(4)
DEBOUNCED_ISR(5)
DEBOUNCED_ISR(6)
DEBOUNCED_ISR(7)

void reattachTachInterruptForIndex(int index)
{
  switch (index)
  {
  case 0:
    attachInterrupt(fanPins[0], tachISR0, FALLING);
    break;
  case 1:
    attachInterrupt(fanPins[1], tachISR1, FALLING);
    break;
  case 2:
    attachInterrupt(fanPins[2], tachISR2, FALLING);
    break;
  case 3:
    attachInterrupt(fanPins[3], tachISR3, FALLING);
    break;
  case 4:
    attachInterrupt(fanPins[4], tachISR4, FALLING);
    break;
  case 5:
    attachInterrupt(fanPins[5], tachISR5, FALLING);
    break;
  case 6:
    attachInterrupt(fanPins[6], tachISR6, FALLING);
    break;
  case 7:
    attachInterrupt(fanPins[7], tachISR7, FALLING);
    break;
  default:
    break;
  }
}

void flashBootIndicator()
{
#ifdef LED_BUILTIN
  const int ledPin = LED_BUILTIN;
  int sharedFanIndex = -1;
  for (int i = 0; i < 8; i++)
  {
    if (fanPins[i] == ledPin)
    {
      sharedFanIndex = i;
      break;
    }
  }

  if (sharedFanIndex >= 0)
  {
    detachInterrupt(fanPins[sharedFanIndex]);
  }

  // ESP8266 onboard LED is typically active-low.
  pinMode(ledPin, OUTPUT);
  digitalWrite(ledPin, HIGH);

  for (int i = 0; i < 5; i++)
  {
    digitalWrite(ledPin, LOW);
    delay(1000);
    digitalWrite(ledPin, HIGH);
    delay(1000);
  }

  if (sharedFanIndex >= 0)
  {
    pinMode(fanPins[sharedFanIndex], INPUT_PULLUP);
    reattachTachInterruptForIndex(sharedFanIndex);
  }
#endif
}

uint8_t clampPercentInt(int value);

float clampFloat(float value, float minValue, float maxValue)
{
  if (value < minValue)
  {
    return minValue;
  }
  if (value > maxValue)
  {
    return maxValue;
  }
  return value;
}

bool isFiniteClimateValue(float value)
{
  return !isnan(value) && isfinite(value);
}

String canonicalTopic(const char *topic)
{
  String normalized(topic);
  normalized.toLowerCase();
  normalized.replace('/', '.');
  while (normalized.startsWith("."))
  {
    normalized.remove(0, 1);
  }
  return normalized;
}

bool topicMatchesCanonical(const String &incomingCanonical, const char *expectedTopic)
{
  return incomingCanonical == canonicalTopic(expectedTopic);
}

String jsonEscapeString(const String &input)
{
  String output;
  output.reserve(input.length() + 8);

  for (size_t i = 0; i < input.length(); i++)
  {
    const char c = input.charAt(i);
    if (c == '\\' || c == '"')
    {
      output += '\\';
    }
    output += c;
  }

  return output;
}

float parsePayloadToFloat(const byte *payload, unsigned int length)
{
  if (length == 0)
  {
    return NAN;
  }

  char buffer[32];
  unsigned int copyLength = length;
  if (copyLength >= sizeof(buffer))
  {
    copyLength = sizeof(buffer) - 1;
  }

  for (unsigned int i = 0; i < copyLength; i++)
  {
    buffer[i] = static_cast<char>(payload[i]);
  }
  buffer[copyLength] = '\0';

  char *endPtr = nullptr;
  float parsed = strtof(buffer, &endPtr);
  if (endPtr != buffer)
  {
    return parsed;
  }

  // Also support JSON-like payloads such as {"val": 52.3} by scanning for first numeric token.
  for (unsigned int i = 0; i < copyLength; i++)
  {
    const char c = buffer[i];
    if ((c >= '0' && c <= '9') || c == '-' || c == '+')
    {
      parsed = strtof(&buffer[i], &endPtr);
      if (endPtr != &buffer[i])
      {
        return parsed;
      }
    }
  }
  return NAN;
}

float calculateDewPointC(float tempC, float relHumidityPercent)
{
  const float clampedRh = clampFloat(relHumidityPercent, 1.0f, 100.0f);
  const float a = 17.62f;
  const float b = 243.12f;
  const float gamma = log(clampedRh / 100.0f) + (a * tempC) / (b + tempC);
  return (b * gamma) / (a - gamma);
}

float calculateAbsoluteHumidityGm3(float tempC, float relHumidityPercent, float pressureHpa)
{
  const float clampedRh = clampFloat(relHumidityPercent, 0.0f, 100.0f);
  const float clampedPressureHpa = clampFloat(pressureHpa, 300.0f, 1200.0f);
  const float tempK = tempC + 273.15f;

  // Saturation vapor pressure (hPa), Magnus formula.
  const float saturationVaporPressureHpa = 6.112f * exp((17.67f * tempC) / (tempC + 243.5f));
  const float vaporPressureHpa = (clampedRh / 100.0f) * saturationVaporPressureHpa;

  // Pressure-dependent conversion via specific humidity and moist-air density.
  const float q = (0.622f * vaporPressureHpa) / (clampedPressureHpa - 0.378f * vaporPressureHpa);
  const float rhoMoistKgM3 = (clampedPressureHpa * 100.0f) / (287.05f * tempK * (1.0f + 0.61f * q));
  return q * rhoMoistKgM3 * 1000.0f;
}

bool climateInputsReady()
{
  return isFiniteClimateValue(relHumDome) &&
         isFiniteClimateValue(relHumOutdoors) &&
         isFiniteClimateValue(tempDomeC) &&
         isFiniteClimateValue(tempOutdoorsC) &&
         isFiniteClimateValue(pressureOutdoorsHpa);
}

void recalculateClimateDerivedValues()
{
  if (!climateInputsReady())
  {
    dewPointDomeC = NAN;
    dewPointOutdoorsC = NAN;
    absHumidityDome = NAN;
    absHumidityOutdoors = NAN;
    return;
  }

  dewPointDomeC = calculateDewPointC(tempDomeC, relHumDome);
  dewPointOutdoorsC = calculateDewPointC(tempOutdoorsC, relHumOutdoors);
  // Use outdoor barometric pressure for both locations (single pressure source available).
  absHumidityDome = calculateAbsoluteHumidityGm3(tempDomeC, relHumDome, pressureOutdoorsHpa);
  absHumidityOutdoors = calculateAbsoluteHumidityGm3(tempOutdoorsC, relHumOutdoors, pressureOutdoorsHpa);
}

uint8_t calculateSmartPwmPercent()
{
  if (climateConfig.disableFanOperation)
  {
    return 0;
  }

  if (!climateInputsReady())
  {
    return fanSpeedPercent;
  }

  const float dewMarginC = tempDomeC - dewPointDomeC;
  const float humidityGap = absHumidityDome - absHumidityOutdoors;
  const float relHumidityExcess = relHumDome - climateConfig.relHumThreshold;

  float score = climateConfig.baseScore;
  score += clampFloat((climateConfig.dewMarginCoeff - dewMarginC) * climateConfig.dewMarginMultiplier, 0.0f, climateConfig.dewMarginCoeff * climateConfig.dewMarginMultiplier);
  score += clampFloat(humidityGap * climateConfig.humidityGapCoeff, 0.0f, climateConfig.humidityGapMax);
  score += clampFloat(relHumidityExcess * climateConfig.relHumExcessCoeff, 0.0f, climateConfig.relHumExcessMax);

  // Do not ventilate if outside air is more humid than inside.
  if (humidityGap < 0.0f)
  {
    score += climateConfig.outsideHumidityPenalty;
  }

  // Slightly higher base ventilation at lower pressure to keep airflow stable.
  score += clampFloat((climateConfig.referencePressure - pressureOutdoorsHpa) * climateConfig.pressureCoeff, -climateConfig.pressureAdjustMax, climateConfig.pressureAdjustMax);

  const uint8_t calculatedPercent = clampPercentInt(static_cast<int>(roundf(clampFloat(score, 0.0f, 100.0f))));
  if (calculatedPercent < climateConfig.startupThresholdPercent)
  {
    return 0;
  }
  return calculatedPercent;
}

uint8_t clampPercentInt(int value)
{
  if (value < 0)
  {
    return 0;
  }
  if (value > 100)
  {
    return 100;
  }
  return static_cast<uint8_t>(value);
}

uint16_t percentToInternalPwmDuty(uint8_t percent)
{
  const uint16_t duty = (static_cast<uint32_t>(percent) * pwmRange) / 100;
  // Open-collector low-side switching requires inverse logic level at the PWM pin.
  return pwmRange - duty;
}

void applyPwmControl()
{
  digitalWrite(pwmSourceSelectPin, useInternalPwm ? HIGH : LOW);

  if (useInternalPwm)
  {
    analogWrite(pwmOutputPin, percentToInternalPwmDuty(fanSpeedPercent));
  }
  else
  {
    analogWrite(pwmOutputPin, 0);
  }
}

bool isPwmOverrideActiveNow()
{
  return pwmOverrideActive && static_cast<long>(pwmOverrideUntilMs - millis()) > 0;
}

unsigned long getPwmOverrideRemainingMs()
{
  if (!isPwmOverrideActiveNow())
  {
    return 0;
  }

  return pwmOverrideUntilMs - millis();
}

void stopPwmOverride()
{
  pwmOverrideActive = false;
  pwmOverrideUntilMs = 0;
}

void syncPwmOverrideState()
{
  if (!pwmOverrideActive)
  {
    return;
  }

  if (isPwmOverrideActiveNow())
  {
    return;
  }

  stopPwmOverride();

  if (useInternalPwm && climateInputsReady())
  {
    fanSpeedPercent = calculateSmartPwmPercent();
    applyPwmControl();
  }
}

void mqttCallback(char *topic, byte *payload, unsigned int length)
{
  mqttRxCount++;
  lastAnyMqttReceiveMs = millis();
  lastMqttTopic = String(topic);

  const float value = parsePayloadToFloat(payload, length);
  if (!isFiniteClimateValue(value))
  {
    return;
  }

  const String topicCanonical = canonicalTopic(topic);

  const bool isRelHumDome = topicMatchesCanonical(topicCanonical, mqttTopics.relHumDome);
  const bool isRelHumOutdoors = topicMatchesCanonical(topicCanonical, mqttTopics.relHumOutdoors);
  const bool isTempDome = topicMatchesCanonical(topicCanonical, mqttTopics.tempDome);
  const bool isTempOutdoors = topicMatchesCanonical(topicCanonical, mqttTopics.tempOutdoors);
  const bool isPressureDome = topicMatchesCanonical(topicCanonical, mqttTopics.pressureDome);
  const bool isPressureOutdoors = topicMatchesCanonical(topicCanonical, mqttTopics.pressureOutdoors);
  const bool isAbsHumDomeMeasured = topicMatchesCanonical(topicCanonical, mqttTopics.absHumDomeMeasured);
  const bool isAbsHumRoofMeasured = topicMatchesCanonical(topicCanonical, mqttTopics.absHumRoofMeasured);

  if (isRelHumDome)
  {
    relHumDome = clampFloat(value, 0.0f, 100.0f);
  }
  else if (isRelHumOutdoors)
  {
    relHumOutdoors = clampFloat(value, 0.0f, 100.0f);
  }
  else if (isTempDome)
  {
    tempDomeC = value;
  }
  else if (isTempOutdoors)
  {
    tempOutdoorsC = value;
  }
  else if (isPressureDome)
  {
    float pressureHpa = value;
    if (pressureHpa > 2000.0f)
    {
      pressureHpa /= 100.0f; // KNX sensors often publish pressure in Pa.
    }
    pressureDomeHpa = clampFloat(pressureHpa, 850.0f, 1100.0f);
  }
  else if (isPressureOutdoors)
  {
    float pressureHpa = value;
    if (pressureHpa > 2000.0f)
    {
      pressureHpa /= 100.0f; // KNX sensors often publish pressure in Pa.
    }
    pressureOutdoorsHpa = clampFloat(pressureHpa, 850.0f, 1100.0f);
  }
  else if (isAbsHumDomeMeasured)
  {
    absHumidityDomeMeasured = clampFloat(value, 0.0f, 50.0f);
  }
  else if (isAbsHumRoofMeasured)
  {
    absHumidityRoofMeasured = clampFloat(value, 0.0f, 50.0f);
  }
  else
  {
    return;
  }

  Serial.print("MQTT climate data received: ");
  Serial.print(topic);
  Serial.print(" = ");
  Serial.println(value, 2);

  lastMqttReceiveMs = millis();
  recalculateClimateDerivedValues();
}

void subscribeClimateTopics()
{
  // Subscribe to configured topics (using dot separator)
  mqttClient.subscribe(mqttTopics.tempDome);
  mqttClient.subscribe(mqttTopics.relHumDome);
  mqttClient.subscribe(mqttTopics.relHumOutdoors);
  mqttClient.subscribe(mqttTopics.pressureDome);
  mqttClient.subscribe(mqttTopics.pressureOutdoors);
  mqttClient.subscribe(mqttTopics.tempOutdoors);
  mqttClient.subscribe(mqttTopics.absHumRoofMeasured);
  mqttClient.subscribe(mqttTopics.absHumDomeMeasured);

  // Also subscribe to slash-separator variants (ioBroker MQTT adapters compatibility)
  String slashTempDome(mqttTopics.tempDome);
  slashTempDome.replace('.', '/');
  mqttClient.subscribe(slashTempDome.c_str());

  String slashRelHumDome(mqttTopics.relHumDome);
  slashRelHumDome.replace('.', '/');
  mqttClient.subscribe(slashRelHumDome.c_str());

  String slashRelHumOutdoors(mqttTopics.relHumOutdoors);
  slashRelHumOutdoors.replace('.', '/');
  mqttClient.subscribe(slashRelHumOutdoors.c_str());

  String slashPressureDome(mqttTopics.pressureDome);
  slashPressureDome.replace('.', '/');
  mqttClient.subscribe(slashPressureDome.c_str());

  String slashPressureOutdoors(mqttTopics.pressureOutdoors);
  slashPressureOutdoors.replace('.', '/');
  mqttClient.subscribe(slashPressureOutdoors.c_str());

  String slashTempOutdoors(mqttTopics.tempOutdoors);
  slashTempOutdoors.replace('.', '/');
  mqttClient.subscribe(slashTempOutdoors.c_str());

  String slashAbsHumRoof(mqttTopics.absHumRoofMeasured);
  slashAbsHumRoof.replace('.', '/');
  mqttClient.subscribe(slashAbsHumRoof.c_str());

  String slashAbsHumDome(mqttTopics.absHumDomeMeasured);
  slashAbsHumDome.replace('.', '/');
  mqttClient.subscribe(slashAbsHumDome.c_str());
}

void resubscribeMqtt()
{
  Serial.println("Re-subscribing to MQTT climate topics...");
  subscribeClimateTopics();
}

// ====== WIFI & MQTT ======
bool verifyConnectedMac()
{
  String expectedMac = String(mac_address);
  expectedMac.trim();

  if (expectedMac.length() == 0)
  {
    return true;
  }

  String connectedMac = WiFi.macAddress();
  connectedMac.toUpperCase();
  expectedMac.toUpperCase();

  if (connectedMac != expectedMac)
  {
    Serial.println("ERROR: Connected MAC does not match configured mac_address");
    Serial.println("Expected: " + expectedMac);
    Serial.println("Actual:   " + connectedMac);
    return false;
  }

  Serial.println("WiFi MAC verified: " + connectedMac);
  return true;
}

bool setupWiFi()
{
  WiFi.mode(WIFI_STA);
  
  // WiFi optimizations for stable OTA transfers
  WiFi.setPhyMode(WIFI_PHY_MODE_11G);  // Lock to 802.11g for stability
  WiFi.setSleepMode(WIFI_NONE_SLEEP);  // Disable WiFi power saving
  
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi (optimized for OTA)");

  const unsigned long connectStartMs = millis();
  while (WiFi.status() != WL_CONNECTED)
  {
    if (millis() - connectStartMs >= wifiConnectTimeoutMs)
    {
      Serial.println("\nERROR: WiFi connect timeout");
      return false;
    }

    delay(500);
    Serial.print(".");
    yield();
  }

  if (!verifyConnectedMac())
  {
    WiFi.disconnect();
    return false;
  }

  wifiMacValidated = true;
  Serial.println("\nWiFi connected, IP: " + WiFi.localIP().toString());
  return true;
}

void ensureWiFiConnected()
{
  if (WiFi.status() == WL_CONNECTED)
  {
    if (!wifiMacValidated)
    {
      wifiMacValidated = verifyConnectedMac();
      if (!wifiMacValidated)
      {
        WiFi.disconnect();
      }
    }
    return;
  }

  wifiMacValidated = false;

  const unsigned long now = millis();
  if (now - lastWiFiReconnectAttemptMs < wifiReconnectIntervalMs)
  {
    return;
  }

  lastWiFiReconnectAttemptMs = now;
  Serial.println("WiFi disconnected, retrying connection...");
  setupWiFi();
}

void reconnectMQTT()
{
  static unsigned long lastReconnectAttemptMs = 0;
  const unsigned long reconnectIntervalMs = 5000;
  const unsigned long now = millis();

  if (mqttClient.connected())
  {
    return;
  }

  if (now - lastReconnectAttemptMs < reconnectIntervalMs)
  {
    return;
  }

  lastReconnectAttemptMs = now;
  Serial.print("Connecting to MQTT...");
  String clientId = "FanHub-" + String(ESP.getChipId(), HEX);
  if (mqttClient.connect(clientId.c_str(), mqtt_user, mqtt_pass))
  {
    Serial.println("connected");
    subscribeClimateTopics();
  }
  else
  {
    Serial.print("failed, rc=");
    Serial.println(mqttClient.state());
  }
}

bool loadConfig()
{
  if (!LittleFS.exists(configPath))
  {
    Serial.println("Config file not found, creating default config...");
    return saveConfig();
  }

  File file = LittleFS.open(configPath, "r");
  if (!file)
  {
    Serial.println("Failed to open config file");
    return false;
  }

  const size_t capacity = JSON_OBJECT_SIZE(24) + 1400;
  DynamicJsonDocument doc(capacity);
  DeserializationError error = deserializeJson(doc, file);
  file.close();

  if (error)
  {
    Serial.println("Failed to parse config JSON");
    return false;
  }

  climateConfig.startupThresholdPercent = doc["startupThresholdPercent"] | 20;
  climateConfig.baseScore = doc["baseScore"] | 18.0f;
  climateConfig.dewMarginCoeff = doc["dewMarginCoeff"] | 4.0f;
  climateConfig.dewMarginMultiplier = doc["dewMarginMultiplier"] | 16.0f;
  climateConfig.humidityGapCoeff = doc["humidityGapCoeff"] | 3.0f;
  climateConfig.humidityGapMax = doc["humidityGapMax"] | 24.0f;
  climateConfig.relHumExcessCoeff = doc["relHumExcessCoeff"] | 0.45f;
  climateConfig.relHumExcessMax = doc["relHumExcessMax"] | 16.0f;
  climateConfig.relHumThreshold = doc["relHumThreshold"] | 60.0f;
  climateConfig.outsideHumidityPenalty = doc["outsideHumidityPenalty"] | -50.0f;
  climateConfig.pressureCoeff = doc["pressureCoeff"] | 0.03f;
  climateConfig.pressureAdjustMax = doc["pressureAdjustMax"] | 4.0f;
  climateConfig.referencePressure = doc["referencePressure"] | 1013.25f;
  climateConfig.pwmOverrideDurationSec = doc["pwmOverrideDurationSec"] | 300;
  climateConfig.disableFanOperation = doc["disableFanOperation"] | 0;
  climateConfig.pwmFrequency = doc["pwmFrequency"] | 25000;
  
  // Apply PWM frequency immediately
  pwmFrequencyHz = climateConfig.pwmFrequency;
  analogWriteFreq(pwmFrequencyHz);

  // Load MQTT topics
  strlcpy(mqttTopics.tempDome, doc["mqtt"]["tempDome"] | "openknx.0.Sensoren.Raumtemperaturen.Raumtemperatur_Sternwarte_Kuppel", sizeof(mqttTopics.tempDome));
  strlcpy(mqttTopics.relHumDome, doc["mqtt"]["relHumDome"] | "openknx.0.Sensoren.Relative_Luftfeuchtigkeit.Relative_Luftfeuchte_Kuppel", sizeof(mqttTopics.relHumDome));
  strlcpy(mqttTopics.relHumOutdoors, doc["mqtt"]["relHumOutdoors"] | "openknx.0.Sensoren.Relative_Luftfeuchtigkeit.Relative_Luftfeuchte_Dach", sizeof(mqttTopics.relHumOutdoors));
  strlcpy(mqttTopics.pressureDome, doc["mqtt"]["pressureDome"] | "openknx.0.Sensoren.Wetterstation_Universal.Luftdruck_Kuppel_Sternwarte", sizeof(mqttTopics.pressureDome));
  strlcpy(mqttTopics.pressureOutdoors, doc["mqtt"]["pressureOutdoors"] | "openknx.0.Sensoren.Wetterstation_Universal.Luftdruck", sizeof(mqttTopics.pressureOutdoors));
  strlcpy(mqttTopics.tempOutdoors, doc["mqtt"]["tempOutdoors"] | "openknx.0.Sensoren.Wetterstation_Universal.Temperatur", sizeof(mqttTopics.tempOutdoors));
  strlcpy(mqttTopics.absHumRoofMeasured, doc["mqtt"]["absHumRoofMeasured"] | "openknx.0.Sensoren.Absolute_Luftfeuchtigkeit.Absolute_Luftfeuchte_Dach", sizeof(mqttTopics.absHumRoofMeasured));
  strlcpy(mqttTopics.absHumDomeMeasured, doc["mqtt"]["absHumDomeMeasured"] | "openknx.0.Sensoren.Absolute_Luftfeuchtigkeit.Absolute_Luftfeuchte_Kuppel", sizeof(mqttTopics.absHumDomeMeasured));

  Serial.println("Config loaded successfully");
  return true;
}

bool saveConfig()
{
  const size_t capacity = JSON_OBJECT_SIZE(24) + 1400;
  DynamicJsonDocument doc(capacity);

  doc["startupThresholdPercent"] = climateConfig.startupThresholdPercent;
  doc["baseScore"] = climateConfig.baseScore;
  doc["dewMarginCoeff"] = climateConfig.dewMarginCoeff;
  doc["dewMarginMultiplier"] = climateConfig.dewMarginMultiplier;
  doc["humidityGapCoeff"] = climateConfig.humidityGapCoeff;
  doc["humidityGapMax"] = climateConfig.humidityGapMax;
  doc["relHumExcessCoeff"] = climateConfig.relHumExcessCoeff;
  doc["relHumExcessMax"] = climateConfig.relHumExcessMax;
  doc["relHumThreshold"] = climateConfig.relHumThreshold;
  doc["outsideHumidityPenalty"] = climateConfig.outsideHumidityPenalty;
  doc["pressureCoeff"] = climateConfig.pressureCoeff;
  doc["pressureAdjustMax"] = climateConfig.pressureAdjustMax;
  doc["referencePressure"] = climateConfig.referencePressure;
  doc["pwmOverrideDurationSec"] = climateConfig.pwmOverrideDurationSec;
  doc["disableFanOperation"] = climateConfig.disableFanOperation;
  doc["pwmFrequency"] = climateConfig.pwmFrequency;

  // Save MQTT topics
  doc["mqtt"]["tempDome"] = mqttTopics.tempDome;
  doc["mqtt"]["relHumDome"] = mqttTopics.relHumDome;
  doc["mqtt"]["relHumOutdoors"] = mqttTopics.relHumOutdoors;
  doc["mqtt"]["pressureDome"] = mqttTopics.pressureDome;
  doc["mqtt"]["pressureOutdoors"] = mqttTopics.pressureOutdoors;
  doc["mqtt"]["tempOutdoors"] = mqttTopics.tempOutdoors;
  doc["mqtt"]["absHumRoofMeasured"] = mqttTopics.absHumRoofMeasured;
  doc["mqtt"]["absHumDomeMeasured"] = mqttTopics.absHumDomeMeasured;

  File file = LittleFS.open(configPath, "w");
  if (!file)
  {
    Serial.println("Failed to open config file for writing");
    return false;
  }

  if (serializeJson(doc, file) == 0)
  {
    Serial.println("Failed to write config to JSON");
    file.close();
    return false;
  }

  file.close();
  Serial.println("Config saved successfully");
  return true;
}

void sendConfigJson(AsyncWebServerRequest *request)
{
  AsyncResponseStream *response = request->beginResponseStream("application/json");
  response->print(F("{\"startupThresholdPercent\":"));
  response->print(climateConfig.startupThresholdPercent);
  response->print(F(",\"baseScore\":"));
  response->print(climateConfig.baseScore, 2);
  response->print(F(",\"dewMarginCoeff\":"));
  response->print(climateConfig.dewMarginCoeff, 2);
  response->print(F(",\"dewMarginMultiplier\":"));
  response->print(climateConfig.dewMarginMultiplier, 2);
  response->print(F(",\"humidityGapCoeff\":"));
  response->print(climateConfig.humidityGapCoeff, 2);
  response->print(F(",\"humidityGapMax\":"));
  response->print(climateConfig.humidityGapMax, 2);
  response->print(F(",\"relHumExcessCoeff\":"));
  response->print(climateConfig.relHumExcessCoeff, 2);
  response->print(F(",\"relHumExcessMax\":"));
  response->print(climateConfig.relHumExcessMax, 2);
  response->print(F(",\"relHumThreshold\":"));
  response->print(climateConfig.relHumThreshold, 2);
  response->print(F(",\"outsideHumidityPenalty\":"));
  response->print(climateConfig.outsideHumidityPenalty, 2);
  response->print(F(",\"pressureCoeff\":"));
  response->print(climateConfig.pressureCoeff, 4);
  response->print(F(",\"pressureAdjustMax\":"));
  response->print(climateConfig.pressureAdjustMax, 2);
  response->print(F(",\"referencePressure\":"));
  response->print(climateConfig.referencePressure, 2);
  response->print(F(",\"pwmOverrideDurationSec\":"));
  response->print(climateConfig.pwmOverrideDurationSec);
  response->print(F(",\"disableFanOperation\":"));
  response->print(climateConfig.disableFanOperation);
  response->print(F(",\"pwmFrequency\":"));
  response->print(climateConfig.pwmFrequency);
  response->print(F(",\"mqtt\":{\"tempDome\":\""));
  response->print(mqttTopics.tempDome);
  response->print(F("\",\"relHumDome\":\""));
  response->print(mqttTopics.relHumDome);
  response->print(F("\",\"relHumOutdoors\":\""));
  response->print(mqttTopics.relHumOutdoors);
  response->print(F("\",\"pressureDome\":\""));
  response->print(mqttTopics.pressureDome);
  response->print(F("\",\"pressureOutdoors\":\""));
  response->print(mqttTopics.pressureOutdoors);
  response->print(F("\",\"tempOutdoors\":\""));
  response->print(mqttTopics.tempOutdoors);
  response->print(F("\",\"absHumRoofMeasured\":\""));
  response->print(mqttTopics.absHumRoofMeasured);
  response->print(F("\",\"absHumDomeMeasured\":\""));
  response->print(mqttTopics.absHumDomeMeasured);
  response->print(F("\"}}"));
  request->send(response);
}

void setupOTA()
{
  ArduinoOTA.setHostname(ota_hostname);
  ArduinoOTA.setPassword(ota_password);

  ArduinoOTA.onStart([]()
  {
    otaUpdateInProgress = true;
    otaProgressLastMs = millis();
    stopPwmOverride();
    mqttClient.disconnect();
    Serial.println("\n>>> OTA update STARTED - WiFi optimized for file transfer");
    Serial.println(">>> Recommendation: Position device near router, minimize interference");
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total)
  {
    otaProgressLastMs = millis();
    if (progress % 51200 == 0 || progress == total)
    {
      float percent = (progress * 100.0) / total;
      Serial.printf(">>> OTA Progress: %.1f%% (%u/%u bytes)\n", percent, progress, total);
    }
  });

  ArduinoOTA.onEnd([]()
  {
    otaUpdateInProgress = false;
    Serial.println("\n>>> OTA update FINISHED SUCCESSFULLY <<<\n");
  });

  ArduinoOTA.onError([](ota_error_t error)
  {
    otaUpdateInProgress = false;
    const char* errorStr = "Unknown";
    switch(error) {
      case OTA_AUTH_ERROR: errorStr = "Auth Failed"; break;
      case OTA_BEGIN_ERROR: errorStr = "Begin Failed"; break;
      case OTA_CONNECT_ERROR: errorStr = "Connect Failed"; break;
      case OTA_RECEIVE_ERROR: errorStr = "Receive Failed (network stall)"; break;
      case OTA_END_ERROR: errorStr = "End Failed"; break;
    }
    Serial.printf("\n!!! OTA ERROR: %s [%u] !!!\n", errorStr, error);
    Serial.println("WiFi Diagnostics:");
    Serial.printf("  - Current RSSI: %d dBm (target: > -70)\n", WiFi.RSSI());
    Serial.printf("  - WiFi Status: %d (3=WL_CONNECTED)\n", WiFi.status());
    Serial.println("Troubleshooting:");
    Serial.println("  1. Check WiFi signal strength (RSSI > -70 dBm recommended)");
    Serial.println("  2. Move device < 1 meter from router");
    Serial.println("  3. Restart device and retry OTA");
    Serial.println("  4. Try uploading via serial (pio run -e nodemcuv2 --target upload)");
  });

  ArduinoOTA.begin();
  Serial.println("\n========== OTA SYSTEM READY ==========");
  Serial.printf("  Hostname: %s\n", ota_hostname);
  Serial.printf("  Port: 8266 (UDP discovery -> TCP file transfer)\n");
  Serial.printf("  IP Address: %s\n", WiFi.localIP().toString().c_str());
  Serial.printf("  WiFi RSSI: %d dBm\n", WiFi.RSSI());
  Serial.printf("  WiFi Status: %d (3=connected)\n", WiFi.status());
  Serial.println("  Listening for OTA requests...\n");
}

bool isControlAuthorized(AsyncWebServerRequest *request)
{
  if (request->authenticate(web_user, web_pass))
  {
    return true;
  }

  request->requestAuthentication();
  return false;
}

void printJsonFloatOrNull(Print *out, float value)
{
  if (isFiniteClimateValue(value))
  {
    out->print(value, 2);
  }
  else
  {
    out->print(F("null"));
  }
}

void sendPwmStateJson(AsyncWebServerRequest *request)
{
  AsyncResponseStream *response = request->beginResponseStream("application/json");
  response->print(F("{\"pwm_internal\":"));
  response->print(useInternalPwm ? F("true") : F("false"));
  response->print(F(",\"fan_speed_percent\":"));
  response->print(fanSpeedPercent);
  response->print(F(",\"pwm_override_active\":"));
  response->print(isPwmOverrideActiveNow() ? F("true") : F("false"));
  response->print(F(",\"pwm_override_remaining_sec\":"));
  if (isPwmOverrideActiveNow())
  {
    response->print(getPwmOverrideRemainingMs() / 1000);
  }
  else
  {
    response->print(0);
  }
  response->print(F("}"));
  request->send(response);
}

void sendDashboardDataJson(AsyncWebServerRequest *request)
{
  AsyncResponseStream *response = request->beginResponseStream("application/json");
  response->print(F("{\"rpm\":["));
  for (int i = 0; i < 8; i++)
  {
    if (i > 0)
    {
      response->print(',');
    }
    response->print(rpm[i]);
  }

  response->print(F("],\"pwm_internal\":"));
  response->print(useInternalPwm ? F("true") : F("false"));
  response->print(F(",\"fan_speed_percent\":"));
  response->print(fanSpeedPercent);
  response->print(F(",\"pwm_override_active\":"));
  response->print(isPwmOverrideActiveNow() ? F("true") : F("false"));
  response->print(F(",\"pwm_override_remaining_sec\":"));
  if (isPwmOverrideActiveNow())
  {
    response->print(getPwmOverrideRemainingMs() / 1000);
  }
  else
  {
    response->print(0);
  }
  response->print(F(",\"mqtt_connected\":"));
  response->print(mqttClient.connected() ? F("true") : F("false"));
  response->print(F(",\"mqtt_last_receive_sec\":"));
  if (lastMqttReceiveMs == 0)
  {
    response->print(F("null"));
  }
  else
  {
    response->print((millis() - lastMqttReceiveMs) / 1000);
  }

  response->print(F(",\"mqtt_any_last_receive_sec\":"));
  if (lastAnyMqttReceiveMs == 0)
  {
    response->print(F("null"));
  }
  else
  {
    response->print((millis() - lastAnyMqttReceiveMs) / 1000);
  }

  response->print(F(",\"mqtt_rx_count\":"));
  response->print(mqttRxCount);
  response->print(F(",\"mqtt_last_topic\":"));
  if (lastMqttTopic.length() > 0)
  {
    response->print('"');
    response->print(jsonEscapeString(lastMqttTopic));
    response->print('"');
  }
  else
  {
    response->print(F("null"));
  }

  response->print(F(",\"climate\":{"));
  response->print(F("\"rh_dome\":"));
  printJsonFloatOrNull(response, relHumDome);
  response->print(F(",\"rh_outdoors\":"));
  printJsonFloatOrNull(response, relHumOutdoors);
  response->print(F(",\"temp_dome_c\":"));
  printJsonFloatOrNull(response, tempDomeC);
  response->print(F(",\"temp_outdoors_c\":"));
  printJsonFloatOrNull(response, tempOutdoorsC);
  response->print(F(",\"pressure_dome_hpa\":"));
  printJsonFloatOrNull(response, pressureDomeHpa);
  response->print(F(",\"pressure_outdoors_hpa\":"));
  printJsonFloatOrNull(response, pressureOutdoorsHpa);
  response->print(F(",\"pressure_delta_hpa\":"));
  if (isFiniteClimateValue(pressureDomeHpa) && isFiniteClimateValue(pressureOutdoorsHpa))
  {
    response->print(pressureDomeHpa - pressureOutdoorsHpa, 2);
  }
  else
  {
    response->print(F("null"));
  }
  response->print(F(",\"dew_point_dome_c\":"));
  printJsonFloatOrNull(response, dewPointDomeC);
  response->print(F(",\"dew_point_outdoors_c\":"));
  printJsonFloatOrNull(response, dewPointOutdoorsC);
  response->print(F(",\"abs_humidity_dome_gm3\":"));
  printJsonFloatOrNull(response, absHumidityDome);
  response->print(F(",\"abs_humidity_outdoors_gm3\":"));
  printJsonFloatOrNull(response, absHumidityOutdoors);
  response->print(F(",\"abs_humidity_dome_measured_gm3\":"));
  printJsonFloatOrNull(response, absHumidityDomeMeasured);
  response->print(F(",\"abs_humidity_roof_measured_gm3\":"));
  printJsonFloatOrNull(response, absHumidityRoofMeasured);
  response->print(F("}}"));
  request->send(response);
}

// ====== SETUP ======
void setup()
{
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("Booting fan monitor firmware...");

  if (!LittleFS.begin())
  {
    Serial.println("ERROR: LittleFS mount failed");
    while (true)
    {
      delay(1000);
    }
  }

  loadConfig();

  pinMode(pwmSourceSelectPin, OUTPUT);
  digitalWrite(pwmSourceSelectPin, LOW);
  pinMode(pwmOutputPin, OUTPUT);
  analogWriteRange(pwmRange);
  analogWriteFreq(pwmFrequencyHz);
  applyPwmControl();

  setupWiFi();
  setupOTA();
  mqttClient.setServer(mqtt_server, mqtt_port);
  mqttClient.setCallback(mqttCallback);

  // Configure tach pins
  for (int i = 0; i < 8; i++)
  {
    pinMode(fanPins[i], INPUT_PULLUP); // Add external 10k pull-up to 3.3V for reliability
  }

  // Attach interrupts
  attachInterrupt(fanPins[0], tachISR0, FALLING);
  attachInterrupt(fanPins[1], tachISR1, FALLING);
  attachInterrupt(fanPins[2], tachISR2, FALLING);
  attachInterrupt(fanPins[3], tachISR3, FALLING);
  attachInterrupt(fanPins[4], tachISR4, FALLING);
  attachInterrupt(fanPins[5], tachISR5, FALLING);
  attachInterrupt(fanPins[6], tachISR6, FALLING);
  attachInterrupt(fanPins[7], tachISR7, FALLING);

  // Web server route
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request)
            {
    if (!isControlAuthorized(request)) {
      return;
    }

    AsyncWebServerResponse *response = request->beginResponse_P(200, "text/html", htmlTemplate);
    request->send(response); });

  server.on("/data", HTTP_GET, [](AsyncWebServerRequest *request)
            {
    if (!isControlAuthorized(request)) {
      return;
    }

    syncPwmOverrideState();
    sendDashboardDataJson(request); });

  server.on("/set_pwm", HTTP_GET, [](AsyncWebServerRequest *request)
            {
    if (!isControlAuthorized(request)) {
      return;
    }

    if (otaUpdateInProgress) {
      request->send(503, "application/json", "{\"error\":\"ota_in_progress\"}");
      return;
    }

    syncPwmOverrideState();

    if (request->hasParam("internal")) {
      useInternalPwm = request->getParam("internal")->value().toInt() != 0;
      if (!useInternalPwm) {
        stopPwmOverride();
      }
    }

    if (request->hasParam("stop_override")) {
      stopPwmOverride();
    }

    if (request->hasParam("speed")) {
      fanSpeedPercent = clampPercentInt(request->getParam("speed")->value().toInt());
      pwmOverrideActive = true;
      pwmOverrideUntilMs = millis() + (climateConfig.pwmOverrideDurationSec * 1000UL);
    }

    if (!isPwmOverrideActiveNow() && useInternalPwm && climateInputsReady()) {
      fanSpeedPercent = calculateSmartPwmPercent();
    }

    applyPwmControl();
    sendPwmStateJson(request); });

  server.on("/favicon.ico", HTTP_GET, [](AsyncWebServerRequest *request)
            {
    request->send(204); });

  server.on("/api/config", HTTP_GET, [](AsyncWebServerRequest *request)
            {
    if (!isControlAuthorized(request)) {
      return;
    }
    sendConfigJson(request); });

  server.on("/api/config", HTTP_POST, [](AsyncWebServerRequest *request)
            {
    if (!isControlAuthorized(request)) {
      return;
    }

    if (otaUpdateInProgress) {
      request->send(503, "application/json", "{\"error\":\"ota_in_progress\"}");
      return;
    }

    DynamicJsonDocument doc(JSON_OBJECT_SIZE(24) + 1400);

    if (request->hasParam("body", true)) {
      String body = request->getParam("body", true)->value();
      if (deserializeJson(doc, body) != DeserializationError::Ok) {
        request->send(400, "application/json", "{\"error\":\"invalid_json\"}");
        return;
      }
    }

    if (doc.containsKey("startupThresholdPercent")) climateConfig.startupThresholdPercent = doc["startupThresholdPercent"];
    if (doc.containsKey("baseScore")) climateConfig.baseScore = doc["baseScore"];
    if (doc.containsKey("dewMarginCoeff")) climateConfig.dewMarginCoeff = doc["dewMarginCoeff"];
    if (doc.containsKey("dewMarginMultiplier")) climateConfig.dewMarginMultiplier = doc["dewMarginMultiplier"];
    if (doc.containsKey("humidityGapCoeff")) climateConfig.humidityGapCoeff = doc["humidityGapCoeff"];
    if (doc.containsKey("humidityGapMax")) climateConfig.humidityGapMax = doc["humidityGapMax"];
    if (doc.containsKey("relHumExcessCoeff")) climateConfig.relHumExcessCoeff = doc["relHumExcessCoeff"];
    if (doc.containsKey("relHumExcessMax")) climateConfig.relHumExcessMax = doc["relHumExcessMax"];
    if (doc.containsKey("relHumThreshold")) climateConfig.relHumThreshold = doc["relHumThreshold"];
    if (doc.containsKey("outsideHumidityPenalty")) climateConfig.outsideHumidityPenalty = doc["outsideHumidityPenalty"];
    if (doc.containsKey("pressureCoeff")) climateConfig.pressureCoeff = doc["pressureCoeff"];
    if (doc.containsKey("pressureAdjustMax")) climateConfig.pressureAdjustMax = doc["pressureAdjustMax"];
    if (doc.containsKey("referencePressure")) climateConfig.referencePressure = doc["referencePressure"];
    if (doc.containsKey("pwmOverrideDurationSec")) climateConfig.pwmOverrideDurationSec = doc["pwmOverrideDurationSec"];
    if (doc.containsKey("disableFanOperation")) climateConfig.disableFanOperation = doc["disableFanOperation"];
    
    // Handle PWM frequency change and apply immediately
    if (doc.containsKey("pwmFrequency")) {
      climateConfig.pwmFrequency = doc["pwmFrequency"];
      pwmFrequencyHz = climateConfig.pwmFrequency;
      analogWriteFreq(pwmFrequencyHz);
      Serial.printf("PWM frequency changed to %u Hz\n", pwmFrequencyHz);
    }

    // Handle MQTT topic updates
    bool topicsChanged = false;
    if (doc["mqtt"].containsKey("tempDome")) { strlcpy(mqttTopics.tempDome, doc["mqtt"]["tempDome"], sizeof(mqttTopics.tempDome)); topicsChanged = true; }
    if (doc["mqtt"].containsKey("relHumDome")) { strlcpy(mqttTopics.relHumDome, doc["mqtt"]["relHumDome"], sizeof(mqttTopics.relHumDome)); topicsChanged = true; }
    if (doc["mqtt"].containsKey("relHumOutdoors")) { strlcpy(mqttTopics.relHumOutdoors, doc["mqtt"]["relHumOutdoors"], sizeof(mqttTopics.relHumOutdoors)); topicsChanged = true; }
    if (doc["mqtt"].containsKey("pressureDome")) { strlcpy(mqttTopics.pressureDome, doc["mqtt"]["pressureDome"], sizeof(mqttTopics.pressureDome)); topicsChanged = true; }
    if (doc["mqtt"].containsKey("pressureOutdoors")) { strlcpy(mqttTopics.pressureOutdoors, doc["mqtt"]["pressureOutdoors"], sizeof(mqttTopics.pressureOutdoors)); topicsChanged = true; }
    if (doc["mqtt"].containsKey("tempOutdoors")) { strlcpy(mqttTopics.tempOutdoors, doc["mqtt"]["tempOutdoors"], sizeof(mqttTopics.tempOutdoors)); topicsChanged = true; }
    if (doc["mqtt"].containsKey("absHumRoofMeasured")) { strlcpy(mqttTopics.absHumRoofMeasured, doc["mqtt"]["absHumRoofMeasured"], sizeof(mqttTopics.absHumRoofMeasured)); topicsChanged = true; }
    if (doc["mqtt"].containsKey("absHumDomeMeasured")) { strlcpy(mqttTopics.absHumDomeMeasured, doc["mqtt"]["absHumDomeMeasured"], sizeof(mqttTopics.absHumDomeMeasured)); topicsChanged = true; }

    if (saveConfig()) {
      if (topicsChanged && mqttClient.connected()) {
        resubscribeMqtt();
      }
      request->send(200, "application/json", "{\"status\":\"saved\"}");
    } else {
      request->send(500, "application/json", "{\"error\":\"save_failed\"}");
    } });

  server.on("/favicon.ico", HTTP_GET, [](AsyncWebServerRequest *request)
            {
    request->send(204); });
  server.begin();

  flashBootIndicator();
}

// ====== LOOP ======
void loop()
{
  ensureWiFiConnected();

  if (WiFi.status() == WL_CONNECTED)
  {
    ArduinoOTA.handle();
    
    // Debug: Show OTA listener is active (every 30 seconds)
    static unsigned long lastOtaDebugMs = 0;
    if (millis() - lastOtaDebugMs > 30000)
    {
      lastOtaDebugMs = millis();
      Serial.printf("[OTA LISTENER ACTIVE] RSSI=%d dBm | IP=%s | Port=8266\n", 
                    WiFi.RSSI(), WiFi.localIP().toString().c_str());
    }
    
    // OTA stall detection: monitor for no progress beyond timeout
    if (otaUpdateInProgress)
    {
      unsigned long elapsedMs = millis() - otaProgressLastMs;
      if (elapsedMs > otaProgressTimeoutMs)
      {
        Serial.printf("WARNING: OTA stalled for %lu ms - no progress detected\n", elapsedMs);
        Serial.println("Device will continue waiting. If this persists, restart device and retry.");
        // We don't force abort here to match ArduinoOTA behavior
      }
    }
  }

  if (otaUpdateInProgress)
  {
    // During OTA: minimize other activity, give max CPU to WiFi stack
    yield();
    return;
  }

  if (WiFi.status() == WL_CONNECTED && !mqttClient.connected())
  {
    reconnectMQTT();
  }
  if (WiFi.status() == WL_CONNECTED)
  {
    mqttClient.loop();
  }
  syncPwmOverrideState();

  static unsigned long lastUpdate = 0;
  static unsigned long lastPwmLogMs = 0;
  const unsigned long climateControlIntervalMs = 2000;
  const unsigned long pwmLogIntervalMs = 2000;
  unsigned long now = millis();

  if (useInternalPwm && !isPwmOverrideActiveNow() && (now - lastClimateControlMs >= climateControlIntervalMs))
  {
    if (climateInputsReady())
    {
      fanSpeedPercent = calculateSmartPwmPercent();
      applyPwmControl();
    }
    lastClimateControlMs = now;
  }

  if (now - lastUpdate >= 1000)
  { // Every second
    for (int i = 0; i < 8; i++)
    {
      // Raw pulse count diagnostics (uncomment to debug sensor issues)
      // Serial.printf("Fan %d raw pulseCount: %lu (before RPM calc)\n", i + 1, pulseCount[i]);
      rpm[i] = (pulseCount[i] * 60) / 2; // 2 pulses per revolution
      pulseCount[i] = 0;
    }

    // Diagnostic: Enable serial debug for all RPM values
    for (int i = 0; i < 8; i++)
    {
      Serial.printf("Fan %d: %u RPM (pulses/sec * 30)\n", i + 1, rpm[i]);
    }

    // Publish RPM values to MQTT
    for (int i = 0; i < 8; i++)
    {
      String topic = "sternwarte/luefter/fan" + String(i + 1);
      mqttClient.publish(topic.c_str(), String(rpm[i]).c_str());
    }

    lastUpdate = now;

    if (climateInputsReady())
    {
      mqttClient.publish("sternwarte/climate/dew_point_dome_c", String(dewPointDomeC, 2).c_str());
      mqttClient.publish("sternwarte/climate/dew_point_outdoors_c", String(dewPointOutdoorsC, 2).c_str());
      mqttClient.publish("sternwarte/climate/abs_humidity_dome_gm3", String(absHumidityDome, 2).c_str());
      mqttClient.publish("sternwarte/climate/abs_humidity_outdoors_gm3", String(absHumidityOutdoors, 2).c_str());
      mqttClient.publish("sternwarte/luefter/smart_pwm_percent", String(fanSpeedPercent).c_str());
    }

    lastUpdate = now;
  }

  if (now - lastPwmLogMs >= pwmLogIntervalMs)
  {
    const uint16_t duty = useInternalPwm ? percentToInternalPwmDuty(fanSpeedPercent) : 0;
    const int gpio16Level = digitalRead(pwmSourceSelectPin);

    Serial.print("PWM GPIO15 invertedDuty=");
    Serial.print(duty);
    Serial.print("/");
    Serial.print(pwmRange);
    Serial.print(" (");
    Serial.print(fanSpeedPercent);
    Serial.print("%), GPIO16=");
    Serial.println(gpio16Level == HIGH ? "HIGH" : "LOW");

    lastPwmLogMs = now;
  }
}