#pragma once
// Copy this file to secrets.h and fill in your own values.
// secrets.h is listed in .gitignore, so your passwords stay off GitHub.
// Without secrets.h the station builds without WiFi.

// Your WiFi network. Leave WIFI_SSID empty ("") to always use the
// station's own access point instead.
#define WIFI_SSID      "your-network"
#define WIFI_PASSWORD  "your-wifi-password"

// Name on the network: http://st801.local, also the access point name
#define HOSTNAME       "st801"

// Password of the station's own access point (used when it cannot join
// WIFI_SSID within 20 s after power-up). At least 8 characters.
// The example passwords below are public, so the sketch refuses to compile
// until you change both of them.
#define AP_PASSWORD    "change-me-ap"

// Login for the web interface (asked by the browser). It is sent unencrypted
// over your network: use a password you use nowhere else.
#define WEB_USER       "admin"
#define WEB_PASSWORD   "change-me"
