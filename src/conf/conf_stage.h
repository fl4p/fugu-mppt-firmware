#pragma once

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

#include <string>
#include <vector>

// ConfFile stages a rewrite as <name>.cft and renames it over <name>; the USB drive stages as .new,
// the console transaction (conf-stage) as .stage. confDropStaging() removes all three at boot.
constexpr const char *CONF_FILE_STAGE_SUFFIX = ".cft";
constexpr const char *USB_DRIVE_STAGE_SUFFIX = ".new";
constexpr const char *CONSOLE_STAGE_SUFFIX = ".stage";
constexpr const char *CONF_DIR = "/littlefs/conf/";

// conf files setup() needs: not deletable from the USB drive, conf-check fails without them
inline constexpr const char *CONF_REQUIRED[] = {"board.conf", "sensor.conf", "limits.conf", "coil.conf",
                                                "converter.conf", "charger.conf"};

bool confRequired(const std::string &name);

// Appends at most `budget` bytes; false on error or if the file is larger. ENOENT leaves errno set.
bool confReadFile(const std::string &path, std::string &out, size_t budget);

// Writes and fsyncs path.
bool confWriteFile(const std::string &path, const std::string &data);

// Checks the staged copies CONF_DIR<name><sfx>: strict key=value text, then the charger/limits loaders on the
// staged charger.conf/limits.conf (on the live files when not staged and checkLive). Logs the reason with
// "<tag>: " and returns false on the first rejection.
bool confStageValidate(const char *tag, const std::vector<std::string> &names, const char *sfx, bool checkLive);

// Renames each staged copy over its file, then unlinks `removed` (names in CONF_DIR). Stops at the first
// failure and unlinks the copies not renamed. Logs each step with "<tag>: "; false on a partial apply.
bool confStageApply(const char *tag, const std::vector<std::string> &names, const char *sfx,
                    const std::vector<std::string> &removed);

#ifdef CONFIG_FUGU_WITH_USB_MSC
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

// Held by a ConfFile rewrite, the USB-drive commit and the console stage/commit: one replaces conf files at
// a time. Recursive, so a holder can rewrite a ConfFile.
struct ConfWriteLock {
    ConfWriteLock() { xSemaphoreTakeRecursive(mtx(), portMAX_DELAY); }
    ~ConfWriteLock() { xSemaphoreGiveRecursive(mtx()); }
    ConfWriteLock(const ConfWriteLock &) = delete;
    ConfWriteLock &operator=(const ConfWriteLock &) = delete;

private:
    static SemaphoreHandle_t mtx() {
        static StaticSemaphore_t buf;
        static SemaphoreHandle_t m = xSemaphoreCreateRecursiveMutexStatic(&buf);
        return m;
    }
};
#else
struct ConfWriteLock {
    ConfWriteLock() {}
};
#endif
