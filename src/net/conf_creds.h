#pragma once

// Credentials for the config-partition file servers: NVS ftp_user/ftp_pass, else ftp.conf. False when
// either is unset (no default: a chip-ID password is derivable from the hostname).

#include <string>

#include <esp_log.h>

#include "conf/conf.h"
#include "conf/key-value.h"

extern KeyValueStorage nvs;

inline bool confCreds(std::string &user, std::string &pass) {
    nvs.open();
    user = nvs.readString("ftp_user", "");
    pass = nvs.readString("ftp_pass", "");
    nvs.close();
    if (user.empty() || pass.empty()) {
        ConfFile c{"/littlefs/conf/ftp.conf", true};
        if (user.empty()) user = c.getString("ftp_user", user);
        if (pass.empty()) pass = c.getString("ftp_pass", pass);
    }
    if (!user.empty() && !pass.empty()) return true;
    ESP_LOGE("creds", "no login set: set-config ftp.conf ftp_user <user>, then ftp_pass <password>");
    return false;
}
