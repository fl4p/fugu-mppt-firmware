#include "telnet_service.h"

#include <Arduino.h> // String, Serial
#include <WiFi.h>
#include <ESPmDNS.h>
#include <mdns.h>
#include <lwip/sockets.h>

#include "console/logging.h"   // set_logging_telnet
#include "sys/version.h"
#include "console/console.h"
#include "conf/conf.h"
#include "tele/telemetry.h"    // getHostname

extern time_us lastTimeOutUs;

static bool s_trusted; // telnet.conf trusted=1: all commands, else read-only

void TelnetService::closeConnection() {
    if (telnet.isConnected()) {
        telnet.flush();
        telnet.disconnectClient();
    }
}

void TelnetService::beginClose() {
    if (!telnet.isConnected()) return;
    telnet.flush();
    // Half-close: send our FIN now but keep the socket readable so closePending() can watch the peer
    // close in response. A full disconnectClient() here would shut the fd and abort that observation.
    shutdown(telnet.getClient().fd(), SHUT_WR);
}

bool TelnetService::onStart() {
    if (!WiFi.isConnected()) return false;
    s_trusted = ConfFile{"/littlefs/conf/telnet.conf", true}.getByte("trusted", 0);
    return setupTelnet();
}

void TelnetService::onStop() {
    // Must drop the log sink before the server dies, or logging.cpp keeps writing to a stopped
    // ESPTelnet (telnet doubles as a log sink, see onConnect / set_logging_telnet).
    set_logging_telnet(nullptr);
    closeConnection();
    telnet.stop(true);
    mdns_service_remove("_telnet", "_tcp"); // else a restart hits "Service already exists" on re-add
}

void TelnetService::onTick() { telnet.loop(); }

bool TelnetService::setupTelnet() {
    telnet.onConnect(onConnect);
    telnet.onDisconnect(onDisconnect);
    telnet.onInputReceived([](String str) {
        // Captureless lambda (function-pointer callback) -> reach the server via the global service.
        auto &t = telnetService.telnet;
        if (str == "ping") {
            t.println("> pong");
            Serial.println("- Telnet: pong");
        } else if (str == "exit") {
            t.println("goodbye!");
            t.flush();
            t.disconnectClient();
        } else {
            consoleDispatchAsync(str.c_str(), str.length(), s_trusted ? nullptr : "telnet.conf trusted=0");
        }
    });

    Serial.print("- Telnet: ");
    telnet.stop();
    if (telnet.begin(23)) {
        if (mdnsOn()) MDNS.addService("telnet", "tcp", 23);
        ESP_LOGI("telnet", "Telnet server running.");
        return true;
    }
    ESP_LOGE("telnet", "Telnet server start error");
    return false;
}

void TelnetService::onConnect(String ip) {
    auto &t = telnetService.telnet;
    // ESPTelnet sets TCP_NODELAY: each log line becomes its own segment, and its pbufs and Wi-Fi TX buffers
    // stay allocated until acked (a log burst took DMA heap below 400 B). Nagle coalesces them.
    t.getClient().setNoDelay(false);
    ESP_LOGI("telnet", "Client %s connected", ip.c_str());
    t.println("\nWelcome to " + String(getHostname().c_str()) + " (" +
              WiFi.localIP().toString().c_str() + ")");
    t.println(format_version());
    if (!s_trusted) t.println("Read-only console (telnet.conf trusted=0).");
    t.println("(Use ^] + q  to disconnect.)");

    set_logging_telnet(&t);
    lastTimeOutUs = 0; // trigger output
}

void TelnetService::onDisconnect(String ip) {
    set_logging_telnet(nullptr);
    ESP_LOGI("telnet", "Client %s disconnected", ip.c_str());
}
