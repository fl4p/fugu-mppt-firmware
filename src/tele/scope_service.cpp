#include "scope_service.h"

#include <WiFi.h>

#include "telemetry.h"   // getHostname

// The global `scope` pointer (declared in scope.h) lives with the service that owns the scope
// object. Was previously aliased from main.cpp, which was a layering inversion.
Scope *scope = &scopeService.scopeObj;
static uint8_t s_mdns;

bool ScopeService::onStart() {
    if (!WiFi.isConnected()) return false;
    scopeObj.hostname = getHostname();
    scopeObj.end();
    if (!scopeObj.begin(24)) {
        ESP_LOGE("scope", "scope setup failed");
        return false;
    }
    mdnsKeepService(s_mdns, "_scope", 24);
    ESP_LOGI("scope", "Scope server listening on port 24");
    return true;
}

void ScopeService::onStop() {
    scopeObj.end();
    mdnsDropService(s_mdns, "_scope");
}

void ScopeService::onTick() {
    mdnsKeepService(s_mdns, "_scope", 24);
    scopeObj.update();
    if (scopeObj.connected) scopeObj.netLoop(); // blocks ~1 tick
}
