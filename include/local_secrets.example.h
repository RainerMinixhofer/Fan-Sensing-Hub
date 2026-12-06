#pragma once

// Copy this file to include/local_secrets.h and fill in your values.
static const char *ssid = "YOUR_WIFI_SSID";
static const char *password = "YOUR_WIFI_PASSWORD";

// Optional: expected station MAC for environment lock-in.
static const char *mac_address = "AA:BB:CC:DD:EE:FF";

static const char *mqtt_server = "192.168.1.100";
static const int mqtt_port = 1883;
static const char *mqtt_user = "YOUR_MQTT_USER";
static const char *mqtt_pass = "YOUR_MQTT_PASSWORD";

// Protect the /set_pwm endpoint with HTTP basic auth.
static const char *web_user = "admin";
static const char *web_pass = "CHANGE_ME_WEB_PASSWORD";

// ArduinoOTA identity and password.
static const char *ota_hostname = "fan-sensing-hub";
static const char *ota_password = "CHANGE_ME_OTA_PASSWORD";
