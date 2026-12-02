#pragma once

#include <esp_wifi_types.h>

// One-word auth mode name (Improv scan list, `wifi scan`); NO = open
inline const char *wifiAuthName(wifi_auth_mode_t a) {
    switch (a) {
        case WIFI_AUTH_OPEN: return "NO";
        case WIFI_AUTH_OWE: return "OWE";
        case WIFI_AUTH_WEP: return "WEP";
        case WIFI_AUTH_WPA_PSK: return "WPA";
        case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/WPA2";
        case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-EAP";
        case WIFI_AUTH_WPA3_PSK: return "WPA3";
        case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/WPA3";
        case WIFI_AUTH_WAPI_PSK: return "WAPI";
        default: return "WPA2";
    }
}
