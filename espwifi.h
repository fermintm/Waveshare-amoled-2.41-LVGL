#ifndef ESPWIFI_H
#define ESPWIFI_H

#include <Arduino.h>
#include <WiFi.h>

// Preferences
bool wifi_has_credentials();
void wifi_load_credentials(String &ssid, String &pass);
void wifi_save_credentials(const String &ssid, const String &pass);

// WiFi control
void wifi_start_sta();
void wifi_connect(const String &ssid, const String &pass);
void wifi_connect_saved();
void wifi_disconnect_off();

bool wifi_is_connected();
String wifi_ip_string();
String wifi_ssid();

// Scan (async)
void wifi_scan_start_async(bool show_hidden = true);
int  wifi_scan_complete();     // -1 running, -2 not started, >=0 count
void wifi_scan_delete();

String wifi_scan_ssid(int i);
int    wifi_scan_rssi(int i);
wifi_auth_mode_t wifi_scan_auth(int i);

#endif