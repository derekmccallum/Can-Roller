// Copy this file to wifi_secrets.h (same folder), then uncomment and edit the lines you need.
// wifi_secrets.h is listed in .gitignore and must never be committed.
// Every line below is commented out on purpose: copying this file unedited changes nothing (the sketch
// falls back to its public placeholder AP password and prints a warning on Serial, and it does not try to
// join any home network). The sketch detects wifi_secrets.h with __has_include, so it also builds without it.
#pragma once

// Password of the SoftAP "CanRoller" (WPA2, 8 to 63 characters). Uncomment and set your own.
// If this is not defined, or still has the example text below, the sketch prints a warning on Serial.
// #define WIFI_AP_PASSWORD "change-me-please"

// Home Wi-Fi (station mode). Uncomment and set both lines to join your home network: the ESP32 tries for
// 10 s at boot and falls back to the SoftAP if that fails. Leave them commented to always use the SoftAP.
// #define WIFI_STA_SSID "your-home-network"
// #define WIFI_STA_PASSWORD "your-home-password"

// Firmware update over Wi-Fi (ElegantOTA at /update, HTTP basic auth). Both lines are required: without them
// OTA is disabled entirely (no routes are registered). The password must be at least 8 characters.
// Basic auth over plain HTTP is not encrypted: use it only on the SoftAP or a trusted network.
// OTA also requires your own WIFI_AP_PASSWORD above (the build fails without it).
// #define OTA_USERNAME "admin"
// #define OTA_PASSWORD "change-me-ota"
