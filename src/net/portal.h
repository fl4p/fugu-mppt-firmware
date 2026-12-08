#pragma once

// PortalService: setup Wi-Fi AP (WPA2, password "fugu" + setup code) with a captive DNS and the setup
// wizard on its address (HttpPortal routes). The AP opens with no network stored, after portal.conf
// ap_after seconds without a station link, after a restart that ended a wizard session, or on
// `wifi ap on`; it closes once the station is connected and nobody used the page for 2 min, on
// `wifi ap off`, or with Wi-Fi off.

#include "../service.h"

class PortalService : public Service {
public:
    PortalService() : Service("portal", "/littlefs/conf/portal.conf") {}

    [[nodiscard]] std::string statusDetail() const override;

protected:
    bool onStart() override;

    void onStop() override;

    void onTick() override;

private:
    uint32_t _apAfterMs = 0;
};

inline PortalService portalService;

// false while the page is in use (a connection, or a command in the last 30 s) and no station join was
// requested: a join scan or attempt takes the radio off the AP channel and blocks the network task for
// seconds
bool portalAllowsConnect();

// `wifi add`: allow one station join attempt now
void portalJoinRequested();

// `wifi ap [on|off]`: nullptr on success, else the reason
const char *portalApCmd(const char *verb);
