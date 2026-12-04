#pragma once

// HaBmsService: subscribes a template over the Home Assistant WebSocket API (ha.conf) and hands each new
// entity report (cell max, current, charge, pack voltage, capacity, cell spread, temperatures) to the
// charger when charger.conf bms_source=ha. Runs its own task on core 0; ws:// only.

#include <string>

#include "../service.h"
#include "ha_bms_fmt.h"

class HaBmsService : public Service {
public:
    HaBmsService() : Service("ha", "/littlefs/conf/ha.conf", /*requiresNetwork*/ true, /*enabledDefault*/ false) {}

    [[nodiscard]] std::string statusDetail() const override;

    // `ha` console: link state and the last value of each role
    void printStatus() const;

    // charger.conf bms_source=ha: the charger expects BMS values for the roles ha.conf names, also while
    // the service is off or not connected (stale fallback)
    void bindCharger();

    enum Phase : uint8_t { PhIdle, PhWifi, PhConnect, PhAuth, PhLive, PhAuthFail, PhBackoff };

protected:
    bool onStart() override;

    void onStop() override;

    ServiceState liveState() const override;

private:
    static void taskMain(void *arg);

    void run();

    int session(char *buf, size_t cap);

    void onRender(const char *res, size_t len);

    void setErr(const char *e);

    std::string _host, _path, _token, _sub;
    uint16_t _port = 0, _maxAge = 60, _roles = 0, _badUnit = 0;
    volatile bool _stop = false;
    volatile void *_task = nullptr;
    volatile Phase _phase = PhIdle;
    char _err[48] = "";
    char _haVer[16] = "";
    uint32_t _renders = 0, _sessions = 0, _lastRenderMs = 0, _stackFree = 0;
    float _val[HrN];
    HaGate _gate;
};

extern HaBmsService haBmsService;

// `ha scan [filter ...]`: sensors a role could use, from Home Assistant at the ha.conf url with its token (POST
// /api/template), read on a task of its own and printed as they arrive. nullptr, or why it did not start.
const char *haScanStart(const char *const *filters, uint8_t n, const char *line);
void haScanTick(); // once the task is done: the summary and the line's OK/ERR marker
void haScanCancel(); // silently
