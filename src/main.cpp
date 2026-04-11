#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <ESPAsyncWebServer.h>
#include <math.h>
#include "local_secrets.h"

// ====== CONFIGURATION ======
// Secrets are provided by include/local_secrets.h (gitignored).

// GPIO pins for 8 fans
const int fanPins[8] = {0, 13, 12, 14, 2, 3, 4, 5};

// PWM source control
const int pwmOutputPin = 15; // Internal PWM output
const int pwmSourceSelectPin = 16; // LOW: internal GPIO15 source, HIGH: external analog source
const uint16_t pwmRange = 1023;
const uint16_t pwmFrequencyHz = 25000;
const uint8_t autoPwmStartupThresholdPercent = 20;

bool useInternalPwm = true;
uint8_t fanSpeedPercent = 0;
bool pwmOverrideActive = false;
unsigned long pwmOverrideUntilMs = 0;
const unsigned long pwmOverrideDurationMs = 5UL * 60UL * 1000UL;

// KNX climate input topics from ioBroker publish mapping
const char *topicKnxTempDome = "knx.0.Sensoren.Raumtemperaturen.Raumtemperatur_Sternwarte_Kuppel";
const char *topicKnxRelHumDome = "knx.0.Sensoren.Relative_Luftfeuchtigkeit.Relative_Luftfeuchte_Kuppel";
const char *topicKnxRelHumOutdoors = "knx.0.Sensoren.Relative_Luftfeuchtigkeit.Relative_Luftfeuchte_Dach";
const char *topicKnxPressureOutdoors = "knx.0.Sensoren.Wetterstation_Universal.Luftdruck";
const char *topicKnxTempOutdoors = "knx.0.Sensoren.Wetterstation_Universal.Temperatur";
const char *topicKnxAbsHumRoofMeasured = "knx.0.Sensoren.Absolute_Luftfeuchtigkeit.Absolute_Luftfeuchte_Dach";
const char *topicKnxAbsHumDomeMeasured = "knx.0.Sensoren.Absolute_Luftfeuchtigkeit.Absolute_Luftfeuchte_Kuppel";

// Latest climate readings
float relHumDome = NAN;
float relHumOutdoors = NAN;
float tempDomeC = NAN;
float tempOutdoorsC = NAN;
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
            <div class="climate-item climate-spacer" aria-hidden="true"></div>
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

    let chart = null;
    let historyChart = null;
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

      chart = Highcharts.chart('rpmChart', {
        chart: { type: 'column' },
        title: { text: 'Live Fan Speeds' },
        xAxis: { categories: fanLabels },
        yAxis: {
          min: 0,
          max: maxRpm,
          title: { text: 'RPM' }
        },
        legend: { enabled: false },
        series: [{
          name: 'RPM',
          data: toChartPoints([0, 0, 0, 0, 0, 0, 0, 0])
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
  </script>
</body>
</html>
)rawliteral";

// ====== INTERRUPT HANDLERS ======
void IRAM_ATTR tachISR0() { pulseCount[0]++; }
void IRAM_ATTR tachISR1() { pulseCount[1]++; }
void IRAM_ATTR tachISR2() { pulseCount[2]++; }
void IRAM_ATTR tachISR3() { pulseCount[3]++; }
void IRAM_ATTR tachISR4() { pulseCount[4]++; }
void IRAM_ATTR tachISR5() { pulseCount[5]++; }
void IRAM_ATTR tachISR6() { pulseCount[6]++; }
void IRAM_ATTR tachISR7() { pulseCount[7]++; }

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
  if (!climateInputsReady())
  {
    return fanSpeedPercent;
  }

  const float dewMarginC = tempDomeC - dewPointDomeC;
  const float humidityGap = absHumidityDome - absHumidityOutdoors;
  const float relHumidityExcess = relHumDome - 60.0f;

  float score = 18.0f;
  score += clampFloat((4.0f - dewMarginC) * 16.0f, 0.0f, 62.0f);
  score += clampFloat(humidityGap * 3.0f, 0.0f, 24.0f);
  score += clampFloat(relHumidityExcess * 0.45f, 0.0f, 16.0f);

  // Do not ventilate if outside air is more humid than inside.
  if (humidityGap < 0.0f)
  {
    score -= 50.0f;
  }

  // Slightly higher base ventilation at lower pressure to keep airflow stable.
  score += clampFloat((1013.25f - pressureOutdoorsHpa) * 0.03f, -4.0f, 4.0f);

  const uint8_t calculatedPercent = clampPercentInt(static_cast<int>(roundf(clampFloat(score, 0.0f, 100.0f))));
  if (calculatedPercent < autoPwmStartupThresholdPercent)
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

  const bool isRelHumDome = topicMatchesCanonical(topicCanonical, topicKnxRelHumDome);
  const bool isRelHumOutdoors = topicMatchesCanonical(topicCanonical, topicKnxRelHumOutdoors);
  const bool isTempDome = topicMatchesCanonical(topicCanonical, topicKnxTempDome);
  const bool isTempOutdoors = topicMatchesCanonical(topicCanonical, topicKnxTempOutdoors);
  const bool isPressureOutdoors = topicMatchesCanonical(topicCanonical, topicKnxPressureOutdoors);
  const bool isAbsHumDomeMeasured = topicMatchesCanonical(topicCanonical, topicKnxAbsHumDomeMeasured);
  const bool isAbsHumRoofMeasured = topicMatchesCanonical(topicCanonical, topicKnxAbsHumRoofMeasured);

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
  mqttClient.subscribe(topicKnxTempDome);
  mqttClient.subscribe(topicKnxRelHumDome);
  mqttClient.subscribe(topicKnxRelHumOutdoors);
  mqttClient.subscribe(topicKnxPressureOutdoors);
  mqttClient.subscribe(topicKnxTempOutdoors);
  mqttClient.subscribe(topicKnxAbsHumRoofMeasured);
  mqttClient.subscribe(topicKnxAbsHumDomeMeasured);

  // ioBroker MQTT adapters often expose object IDs with slash separators.
  mqttClient.subscribe("knx/0/Sensoren/Raumtemperaturen/Raumtemperatur_Sternwarte_Kuppel");
  mqttClient.subscribe("knx/0/Sensoren/Relative_Luftfeuchtigkeit/Relative_Luftfeuchte_Kuppel");
  mqttClient.subscribe("knx/0/Sensoren/Relative_Luftfeuchtigkeit/Relative_Luftfeuchte_Dach");
  mqttClient.subscribe("knx/0/Sensoren/Wetterstation_Universal/Luftdruck");
  mqttClient.subscribe("knx/0/Sensoren/Wetterstation_Universal/Temperatur");
  mqttClient.subscribe("knx/0/Sensoren/Absolute_Luftfeuchtigkeit/Absolute_Luftfeuchte_Dach");
  mqttClient.subscribe("knx/0/Sensoren/Absolute_Luftfeuchtigkeit/Absolute_Luftfeuchte_Kuppel");

  mqttClient.subscribe("/knx/0/Sensoren/Raumtemperaturen/Raumtemperatur_Sternwarte_Kuppel");
  mqttClient.subscribe("/knx/0/Sensoren/Relative_Luftfeuchtigkeit/Relative_Luftfeuchte_Kuppel");
  mqttClient.subscribe("/knx/0/Sensoren/Relative_Luftfeuchtigkeit/Relative_Luftfeuchte_Dach");
  mqttClient.subscribe("/knx/0/Sensoren/Wetterstation_Universal/Luftdruck");
  mqttClient.subscribe("/knx/0/Sensoren/Wetterstation_Universal/Temperatur");
  mqttClient.subscribe("/knx/0/Sensoren/Absolute_Luftfeuchtigkeit/Absolute_Luftfeuchte_Dach");
  mqttClient.subscribe("/knx/0/Sensoren/Absolute_Luftfeuchtigkeit/Absolute_Luftfeuchte_Kuppel");
}

// ====== WIFI & MQTT ======
void setupWiFi()
{
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.print(".");
  }

  String connectedMac = WiFi.macAddress();
  String expectedMac = String(mac_address);
  connectedMac.toUpperCase();
  expectedMac.toUpperCase();

  if (connectedMac != expectedMac)
  {
    Serial.println("\nERROR: Connected MAC does not match configured mac_address");
    Serial.println("Expected: " + expectedMac);
    Serial.println("Actual:   " + connectedMac);
    while (true)
    {
      delay(1000);
    }
  }

  Serial.println("\nWiFi connected, IP: " + WiFi.localIP().toString());
  Serial.println("WiFi MAC verified: " + connectedMac);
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

// ====== SETUP ======
void setup()
{
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("Booting fan monitor firmware...");

  pinMode(pwmSourceSelectPin, OUTPUT);
  digitalWrite(pwmSourceSelectPin, LOW);
  pinMode(pwmOutputPin, OUTPUT);
  analogWriteRange(pwmRange);
  analogWriteFreq(pwmFrequencyHz);
  applyPwmControl();

  setupWiFi();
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
    AsyncWebServerResponse *response = request->beginResponse_P(200, "text/html", htmlTemplate);
    request->send(response); });

  server.on("/data", HTTP_GET, [](AsyncWebServerRequest *request)
            {
    syncPwmOverrideState();
    String json = "{\"rpm\":[";
    for (int i = 0; i < 8; i++) {
      if (i > 0) {
        json += ",";
      }
      json += String(rpm[i]);
    }
    json += "],\"pwm_internal\":";
    json += useInternalPwm ? "true" : "false";
    json += ",\"fan_speed_percent\":";
    json += String(fanSpeedPercent);
    json += ",\"pwm_override_active\":";
    json += isPwmOverrideActiveNow() ? "true" : "false";
    json += ",\"pwm_override_remaining_sec\":";
    json += isPwmOverrideActiveNow() ? String(getPwmOverrideRemainingMs() / 1000) : "0";
    json += ",\"mqtt_connected\":";
    json += mqttClient.connected() ? "true" : "false";
    json += ",\"mqtt_last_receive_sec\":";
    json += (lastMqttReceiveMs == 0) ? "null" : String((millis() - lastMqttReceiveMs) / 1000);
    json += ",\"mqtt_any_last_receive_sec\":";
    json += (lastAnyMqttReceiveMs == 0) ? "null" : String((millis() - lastAnyMqttReceiveMs) / 1000);
    json += ",\"mqtt_rx_count\":";
    json += String(mqttRxCount);
    json += ",\"mqtt_last_topic\":";
    json += lastMqttTopic.length() > 0 ? ("\"" + jsonEscapeString(lastMqttTopic) + "\"") : "null";
    json += ",\"climate\":{";
    json += "\"rh_dome\":";
    json += isFiniteClimateValue(relHumDome) ? String(relHumDome, 2) : "null";
    json += ",\"rh_outdoors\":";
    json += isFiniteClimateValue(relHumOutdoors) ? String(relHumOutdoors, 2) : "null";
    json += ",\"temp_dome_c\":";
    json += isFiniteClimateValue(tempDomeC) ? String(tempDomeC, 2) : "null";
    json += ",\"temp_outdoors_c\":";
    json += isFiniteClimateValue(tempOutdoorsC) ? String(tempOutdoorsC, 2) : "null";
    json += ",\"pressure_outdoors_hpa\":";
    json += isFiniteClimateValue(pressureOutdoorsHpa) ? String(pressureOutdoorsHpa, 2) : "null";
    json += ",\"dew_point_dome_c\":";
    json += isFiniteClimateValue(dewPointDomeC) ? String(dewPointDomeC, 2) : "null";
    json += ",\"dew_point_outdoors_c\":";
    json += isFiniteClimateValue(dewPointOutdoorsC) ? String(dewPointOutdoorsC, 2) : "null";
    json += ",\"abs_humidity_dome_gm3\":";
    json += isFiniteClimateValue(absHumidityDome) ? String(absHumidityDome, 2) : "null";
    json += ",\"abs_humidity_outdoors_gm3\":";
    json += isFiniteClimateValue(absHumidityOutdoors) ? String(absHumidityOutdoors, 2) : "null";
    json += ",\"abs_humidity_dome_measured_gm3\":";
    json += isFiniteClimateValue(absHumidityDomeMeasured) ? String(absHumidityDomeMeasured, 2) : "null";
    json += ",\"abs_humidity_roof_measured_gm3\":";
    json += isFiniteClimateValue(absHumidityRoofMeasured) ? String(absHumidityRoofMeasured, 2) : "null";
    json += "}";
    json += "}";
    request->send(200, "application/json", json); });

  server.on("/set_pwm", HTTP_GET, [](AsyncWebServerRequest *request)
            {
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
      pwmOverrideUntilMs = millis() + pwmOverrideDurationMs;
    }

    if (!isPwmOverrideActiveNow() && useInternalPwm && climateInputsReady()) {
      fanSpeedPercent = calculateSmartPwmPercent();
    }

    applyPwmControl();

    String json = "{\"pwm_internal\":";
    json += useInternalPwm ? "true" : "false";
    json += ",\"fan_speed_percent\":";
    json += String(fanSpeedPercent);
    json += ",\"pwm_override_active\":";
    json += isPwmOverrideActiveNow() ? "true" : "false";
    json += ",\"pwm_override_remaining_sec\":";
    json += isPwmOverrideActiveNow() ? String(getPwmOverrideRemainingMs() / 1000) : "0";
    json += "}";
    request->send(200, "application/json", json); });

  server.on("/favicon.ico", HTTP_GET, [](AsyncWebServerRequest *request)
            {
    request->send(204); });
  server.begin();

  flashBootIndicator();
}

// ====== LOOP ======
void loop()
{
  if (!mqttClient.connected())
  {
    reconnectMQTT();
  }
  mqttClient.loop();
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
      rpm[i] = (pulseCount[i] * 60) / 2; // 2 pulses per revolution
      pulseCount[i] = 0;
    }

    // Publish RPM values to MQTT (debug serial output disabled)
    for (int i = 0; i < 8; i++)
    {
      // Serial.printf("Fan %d: %u RPM\n", i + 1, rpm[i]);
      String topic = "sternwarte/luefter/fan" + String(i + 1);
      mqttClient.publish(topic.c_str(), String(rpm[i]).c_str());
    }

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