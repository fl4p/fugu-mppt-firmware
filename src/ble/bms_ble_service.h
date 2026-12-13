#pragma once

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

// BmsBleService: the BLE BMS client (bms_ble.h) as service `bms`, conf bms.conf. Needs the stack of the ble service.

#ifdef CONFIG_FUGU_WITH_BLE_BMS

#include "bms_ble.h"
#include "console_ble.h"
#include "service.h"
#include "sys/qemu.h"
#include "util.h"

class BmsBleService : public Service {
public:
    BmsBleService() : Service("bms", "/littlefs/conf/bms.conf", /*requiresNetwork*/ false, /*enabledDefault*/ false) {}

    std::string statusDetail() const override { return bmsBleState(); }

protected:
    ServiceState liveState() const override {
        return bleConsoleReleased() ? ServiceState::Stopped : Service::liveState();
    }

    bool onStart() override { return !runningInQemu() && bmsBleStart(); }
    void onStop() override { bmsBleStop(); }
    void onTick() override { bmsBleTick(wallClockMs()); }
};

inline BmsBleService bmsBleService;

#endif // CONFIG_FUGU_WITH_BLE_BMS
