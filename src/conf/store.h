#pragma once

//#include "LittleFS.h"
//LittleFS fs;

/*
 * To implement an energy counter that survives power loss, we can use the flash memory.
 * ESP32 WROOM flash chips contain flash chips from different manufacturers.
 * All their specs seem to be similar:
 * - 100k program-erase cycles
 * - 20y data retention
 * - 256 bytes programmable pages
 * - 4KB sectors (16 pages)
 * - 32/64K erasure blocks
 *
 * Since we can only write a flash page 100k times before it is worn out, we need to distribute writes accross multiple
 * sectors or blocks (wear leveling). SPIFFS implements wear leveling and one update consumes 2 pages (payload and meta data).
 * A problem with SPIFFS is that it erases whole 64k, which can take 0.25s (GD25Q32C). It is also out-dated. FAT has problems
 * with power loss. Choose LittleFS, which has the same latency issue as SPIFFS, since it clears whole blocks.
 * If we carefully inspect values and choose the right moments (impending power loss), we can reduce writes to a minimum
 * and achieve >30y estimated life span.
 * Below is a low-latency DIY Proposal, which I have not tested nor implemented.
 *
 * DIY Approach
 * Once any data bit changes, a whole page needs to be programmed. This means the ideal payload is 256 bytes (64 floats,ints).
 * For a flash wear estimate lets assume a write-interval of 1 minute and a payload of up to 255 bytes.
 * To prevent data loss due to power loss, we need at least 2 sectors. (COW)
 * Allocating two 4KB sectors means that every 32min ( 2*256b/4kb / 1/min ) a page need to be erased, which wear out the flash after 6 years.
 * Allocating 8 sectors increases life-time to 24 years.
 * Because ESP32-WROOM has plenty of flash storage, using the LittleFS approach.
 *
 *
 * https://www.esp32.com/viewtopic.php?t=386#p1776
 *
 * GD25Q32C (https://github.com/espressif/esp-idf/blob/d2471b11e78fb0af612dfa045255ac7fe497bea8/components/spi_flash/spi_flash_chip_gd.c#L30)
 * - Minimum 100,000 Program/Erase Cycles
 * - 20-year data retention typical
* - 256 Bytes per programmable page
 * - Uniform Sector of 4K-Byte
 * - Uniform Block of 32/64K-Byte
 * - Page Program time: 0.6ms typical
 * - Sector Erase time: 50ms typical
 * - Block Erase time: 0.15/0.25s typical
 *
 *
 * W25Q128JV
 * - 256bytes page
 * - 4KB sector erase
 * - Uniform Sector/Block Erase (4K/32K/64K-Byte)
 *  Min. 100K Program-Erase cycles per sector – More than 20-year data retention
 *
 *
 *
 * little fs
 * https://github.com/littlefs-project/littlefs
 *
 */

#include "conf.h"
#include <unistd.h> // fsync
#include <sys/stat.h>
#include <cstdio>
#include <functional>
#include <esp32-hal.h>
#include "esp_littlefs.h"
#include "LittleFS.h"
#include "conf/small_buf.h"

#define TAG "store" // see undef below

inline bool mountLFS(const char *part_label = "littlefs", bool format = false) {

    if (format) {
        ESP_LOGI("store", "Formatting partition %s", part_label);
        if (strstr(part_label, "test") == nullptr) {
            ESP_LOGI("store", "wait 5s for confirmation");
            delay(5000);
        }
        if (esp_littlefs_format(part_label) != ESP_OK) {
            ESP_LOGE("store", "formatting %s failed!", part_label);
            return false;
        } else {
            ESP_LOGI("store", "Formatting done!");
        }
    }


    // mount the requested partition at /<part_label> (default "littlefs" -> "/littlefs",
    // matching the hardcoded conf paths). Earlier this ignored part_label and always
    // mounted "littlefs", so a formatted test partition was never the one actually used.
    // arduino-esp32's FSImpl::mountpoint() stores the basePath *pointer*, not a copy, so it must
    // outlive the mount. A local buffer would dangle once this function returns, corrupting every
    // later LittleFS.open() (empty dirs / "file not found") while raw POSIX on /littlefs still works.
    char tmp[24];
    snprintf(tmp, sizeof(tmp), "/%s", part_label);
    const char *basePath = strdup(tmp);
    assert(LittleFS.begin(true, basePath, 10, part_label));

    /*
    esp_vfs_littlefs_conf_t conf = {
            .base_path = "/littlefs",
            .partition_label = part_label,
            .format_if_mount_failed = true,
            .dont_mount = false,
    };

    esp_err_t ret = esp_vfs_littlefs_register(&conf);

    if (ret != ESP_OK) {
        if (ret == ESP_FAIL) {
            ESP_LOGE(TAG, "Failed to mount or format filesystem");
        } else if (ret == ESP_ERR_NOT_FOUND) {
            ESP_LOGE(TAG, "Failed to find LittleFS partition '%s'", conf.partition_label);
        } else {
            ESP_LOGE(TAG, "Failed to initialize LittleFS (%s)", esp_err_to_name(ret));
        }
        return false;
    }
     */

    return true;
}

/**
 * Power-loss proof value storage
 *
 * @tparam T
 */
template<typename T>
class FlashValueFile {
public:
    const char *const fn;

    FlashValueFile(const char *fn) : fn(fn) {}


    bool load(T &value, bool checkFileSize = false) {
        if (checkFileSize) {
            struct stat st;
            if (stat(fn, &st) != 0) {
                ESP_LOGI("store", "File %s doesn't exists (unable to stat)", fn);
                return false;
            }
            if (st.st_size != sizeof(T)) {
                ESP_LOGW("store", "File-size %d != sizeof(T) %d", (int) st.st_size, (int) sizeof(T));
                return false;
            }
        }
        FILE *f = smallBuf(fopen(fn, "r"));
        if (!f)
            return false;
        size_t r = fread(&value, sizeof(T), 1, f);
        fclose(f);
        if (r != 1) {
            ESP_LOGW("store", "Unexpected read size %u", r);
        }
        return r == 1;
    }


    bool update(const T &val) {

        // a power-loss safe way of updating a file
        // can't use fopen(..."a"), see https://stackoverflow.com/questions/5532371/does-fseek-move-the-file-pointer-to-the-beginning-of-the-file-if-it-was-opened/5532426#5532426
        FILE *f = smallBuf(fopen(fn, "r+"));

        if (f == nullptr) {
            f = smallBuf(fopen(fn, "w"));
            if (f == nullptr)
                return false;
        }
        if (fwrite(&val, sizeof(T), 1, f) != 1 || fflush(f) != 0) {
            fclose(f);
            return false;
        }
        if (ftruncate(fileno(f), sizeof(T)) != 0) {
            fclose(f);
            return false;
        }

#ifndef CONFIG_LITTLEFS_FLUSH_FILE_EVERY_WRITE
        if (fsync(fileno(f)) != 0) {
            fclose(f);
            return false;
        }
#endif

        if (fclose(f) != 0) return false;

        ESP_LOGI("store", "Wrote %s (size %i)", fn, (int) sizeof(T));

        return true;
    }

    /*
    void ensure_file() {
        //struct stat st;
        if (stat(fn, &st) != 0) {
            FILE *f = fopen(fn, "w");
            assert(f != NULL);
            fclose(f);
        }
    }
     */
};


/**
 * Flash value file with similarity check to reduce number of writes
 * @tparam T
 */
template<typename T>
class FlashValueStore {
    typedef bool SimilarFunc(const T &a, const T &b);

    T valueFlash;

    FlashValueFile<T> file;

    std::function<bool(const T &a, const T &b)> similar;

    unsigned long _lastWrite = 0;
    unsigned long _minWriteIntervalMs;

    //static std::function<SimilarFunc> neverSimilar = [](const T &a, const T &b) { return false; };

public:
    FlashValueStore(const char *fn,
                    std::function<bool(const T &a, const T &b)> similar = [](const T &a, const T &b) { return false; },
                    unsigned long minWriteIntervalMs = 0)
            : file(fn), similar(similar), _minWriteIntervalMs(minWriteIntervalMs) {}


    bool load(bool checkFileSize = false) {
        return file.load(valueFlash, checkFileSize);
    }

    const T &getFlashValue() { return valueFlash; }

    // force: skip the write-interval and similarity gates (e.g. right before a reboot)
    bool update(const T &val, bool force = false) {
        auto now = millis();
        if (!force && _lastWrite && (now - _lastWrite < _minWriteIntervalMs)) {
            return false;
        }

        if (!force && similar(val, valueFlash))
            return false;

        if (file.update(val)) {
            ESP_LOGI("flash", "Wrote flash value %s", file.fn);
            valueFlash = val;
            _lastWrite = now;
        } else {
            ESP_LOGW("flash", "Error storing %s", file.fn);
            return false;
        }

        return true;
    }
};


#undef TAG