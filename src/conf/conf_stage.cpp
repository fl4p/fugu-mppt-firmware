#include "conf_stage.h"

#include <cerrno>
#include <cstdio>
#include <memory>
#include <unistd.h>

#include "console/cli.h"
#include "console/logging.h"
#include "usb/conf_drive.h"
#include "conf/small_buf.h"

bool confRequired(const std::string &name) {
    for (auto *r: CONF_REQUIRED) if (name == r) return true;
    return false;
}

struct FileCloser {
    void operator()(FILE *f) const { fclose(f); }
};

bool confReadFile(const std::string &path, std::string &out, size_t budget) {
    std::unique_ptr<FILE, FileCloser> f(smallBuf(fopen(path.c_str(), "rb")));
    if (!f) return false;
    char buf[256];
    size_t n;
    while ((n = fread(buf, 1, sizeof buf, f.get())) > 0) {
        if (n > budget) return false;
        budget -= n;
        out.append(buf, n);
    }
    return !ferror(f.get());
}

bool confWriteFile(const std::string &path, const std::string &data) {
    FILE *f = smallBuf(fopen(path.c_str(), "wb"));
    if (!f) return false;
    bool ok = fwrite(data.data(), 1, data.size(), f) == data.size() && fflush(f) == 0 && fsync(fileno(f)) == 0;
    ok = fclose(f) == 0 && ok;
    if (!ok) unlink(path.c_str());
    return ok;
}

bool confStageValidate(const char *tag, const std::vector<std::string> &names, const char *sfx, bool checkLive) {
    std::string charger, limits, mqtt, err;
    for (auto &n: names) {
        std::string p = CONF_DIR + n + sfx, t;
        if (!confReadFile(p, t, 32768)) err = "cannot read or too large";
        else confdrive::validConfText(t, err);
        if (!err.empty()) {
            UART_LOG("%s: %s %s, nothing applied", tag, n.c_str(), err.c_str());
            return false;
        }
        if (n == "charger.conf") charger = p;
        if (n == "limits.conf") limits = p;
        if (n == "mqtt.conf") mqtt = p;
    }
    if (checkLive) {
        if (charger.empty()) charger = std::string(CONF_DIR) + "charger.conf";
        if (limits.empty()) limits = std::string(CONF_DIR) + "limits.conf";
        if (mqtt.empty()) mqtt = std::string(CONF_DIR) + "mqtt.conf";
    }
    auto opt = [](const std::string &s) { return s.empty() ? nullptr : s.c_str(); };
    if (!confCheck(opt(charger), opt(limits), opt(mqtt))) {
        UART_LOG("%s: conf rejected, nothing applied", tag);
        return false;
    }
    return true;
}

bool confStageApply(const char *tag, const std::vector<std::string> &names, const char *sfx,
                    const std::vector<std::string> &removed) {
    char t[96], s[104]; // names are <= 64 chars (validName)
    auto path = [&](const std::string &n) {
        snprintf(t, sizeof t, "%s%s", CONF_DIR, n.c_str());
        snprintf(s, sizeof s, "%s%s", t, sfx);
    };
    size_t done = 0, total = names.size() + removed.size();
    for (size_t i = 0; i < names.size() && done == i; ++i) {
        path(names[i]);
        if (rename(s, t) == 0) ++done;
        UART_LOG("%s: %s %s", tag, done > i ? "updated" : "FAILED to update", t);
    }
    for (size_t i = done; i < names.size(); ++i) {
        path(names[i]);
        unlink(s);
    }
    for (size_t i = 0; i < removed.size() && done == names.size() + i; ++i) {
        path(removed[i]);
        if (unlink(t) == 0 || errno == ENOENT) ++done; // ENOENT: retry after a partial commit
        UART_LOG("%s: %s %s", tag, done > names.size() + i ? "deleted" : "FAILED to delete", t);
    }
    if (done == total) return true;
    UART_LOG("%s: PARTIALLY applied (%u of %u), check the conf files", tag, (unsigned) done, (unsigned) total);
    return false;
}
