#include "espwifi.h"
#include <Preferences.h>

static void wifi_prefs_load(String &ssid, String &pass) {
  Preferences p;
  p.begin("wifi", true);
  ssid = p.getString("ssid", "");
  pass = p.getString("pass", "");
  p.end();
}

static void wifi_prefs_save(const String &ssid, const String &pass) {
  Preferences p;
  p.begin("wifi", false);
  p.putString("ssid", ssid);
  p.putString("pass", pass);
  p.end();
}

bool wifi_has_credentials() {
  String s, p;
  wifi_prefs_load(s, p);
  return s.length() > 0;
}

void wifi_load_credentials(String &ssid, String &pass) {
  wifi_prefs_load(ssid, pass);
}

void wifi_save_credentials(const String &ssid, const String &pass) {
  wifi_prefs_save(ssid, pass);
}

void wifi_start_sta() {
  WiFi.mode(WIFI_STA);
}

void wifi_connect(const String &ssid, const String &pass) {
  wifi_start_sta();
  WiFi.begin(ssid.c_str(), pass.c_str());
}

void wifi_connect_saved() {
  String ssid, pass;
  wifi_prefs_load(ssid, pass);
  if (ssid.length() == 0) return;
  wifi_connect(ssid, pass);
}

void wifi_disconnect_off() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
}

bool wifi_is_connected() {
  return WiFi.isConnected();
}

String wifi_ip_string() {
  if (!wifi_is_connected()) return "";
  return WiFi.localIP().toString();
}

String wifi_ssid() {
  if (!wifi_is_connected()) return "";
  return WiFi.SSID();
}

void wifi_scan_start_async(bool show_hidden) {
  wifi_start_sta();
  WiFi.scanDelete();
  WiFi.scanNetworks(true, show_hidden); // async
}

int wifi_scan_complete() {
  return WiFi.scanComplete();
}

void wifi_scan_delete() {
  WiFi.scanDelete();
}

String wifi_scan_ssid(int i) { return WiFi.SSID(i); }
int wifi_scan_rssi(int i) { return WiFi.RSSI(i); }

wifi_auth_mode_t wifi_scan_auth(int i) {
  return (wifi_auth_mode_t)WiFi.encryptionType(i);
}