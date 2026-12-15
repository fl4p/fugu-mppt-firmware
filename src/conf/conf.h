#pragma once


#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <dirent.h>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <utility> // std::pair
#include <numeric>
#include <functional>
#include <vector>
#include <limits>
#include <cmath> // std::isfinite (getFloat warnIfNan branch)
#include <cstring>
#include <algorithm> // std::transform / std::remove_if
#include <esp_log.h>

#include "console/console.h"
#include "conf_stage.h"


#define TAG "conf"

inline std::string trim(const std::string &s) {
    // removes whitespace characters from beginnig and end of string s
    const int l = (int) s.length();
    int a = 0, b = l - 1;
    char c;
    while (a < l && ((c = s[a]) == ' ' || c == '\t' || c == '\n' || c == '\v' || c == '\f' || c == '\r' || c == '\0'))
        a++;
    while (b > a && ((c = s[b]) == ' ' || c == '\t' || c == '\n' || c == '\v' || c == '\f' || c == '\r' || c == '\0'))
        b--;
    return s.substr(a, 1 + b - a);
}

// Conf files are tiny (~10-20 keys), so a flat vector with linear lookup beats a hashtable on both
// size (no unordered_map/unordered_set template + node allocator pulled into the image) and memory.
class ConfFile {
    using KV = std::pair<std::string, std::string>;
    using KVList = std::initializer_list<KV>;

    std::vector<KV> _map;
    const char *path;
    mutable std::vector<std::string> _accessed; // keys any getX/getString/c asked for

    std::string *find_(const std::string &k) {
        for (auto &p: _map) if (p.first == k) return &p.second;
        return nullptr;
    }

    const std::string *find_(const std::string &k) const {
        for (auto &p: _map) if (p.first == k) return &p.second;
        return nullptr;
    }

    void set_(const std::string &k, const std::string &v) {
        if (auto *e = find_(k)) *e = v; else _map.emplace_back(k, v);
    }

    void markAccessed_(const std::string &k) const {
        for (auto &a: _accessed) if (a == k) return;
        _accessed.push_back(k);
    }

    bool wasAccessed_(const std::string &k) const {
        for (auto &a: _accessed) if (a == k) return true;
        return false;
    }

public:
    // In-memory ConfFile, primarily for tests. Skips the file read.
    explicit ConfFile() : path("") {}
    explicit ConfFile(KVList map) : _map(map), path("<in-mem>") {}

    // Set/overwrite a key in memory (does not persist). Handy for tests building a conf incrementally.
    void set(const std::string &k, const std::string &v) { set_(k, v); }

    void erase(const std::string &key) {
        _map.erase(std::remove_if(_map.begin(), _map.end(), [&](const KV &p) { return p.first == key; }), _map.end());
    }

    explicit ConfFile(const char *path, bool no_warn_if_not_open = false);

    // Apply a complete set of edits in one atomic rewrite. An empty value deletes its key.
    bool patch(const std::vector<KV> &edits) {
        return !edits.empty() && rewrite_(edits.data(), edits.data()+edits.size(), true, nullptr, true);
    }


    // Update keys in place and rewrite the whole file, so repeated writes never grow it with
    // duplicate lines. Existing keys keep their position; their inline comment (`# ...` after the
    // value) is preserved. Comment-only lines and blank lines are kept verbatim. Pre-existing
    // duplicate lines of a key being written are collapsed to one. Genuinely new keys are appended.
    // The new file replaces the old one atomically (see writeLines_). Returns false, with the file
    // and the in-memory view unchanged, on any I/O failure instead of aborting — a failed config
    // write must never panic-reboot the device.
    bool add(KVList values, bool overwrite = false) { return rewrite_(values.begin(), values.end(), overwrite, nullptr); }

    // add() for runtime C strings, in one rewrite; drop: a key whose lines are removed (nullptr: none).
    bool update(std::initializer_list<std::pair<const char *, const char *>> values, const char *drop = nullptr);

private:
    // The file's lines without line ends; false if it exists but cannot be read completely or holds a NUL.
    bool readLines_(std::vector<std::string> &lines) const;

    // Writes <path>.cft and renames it over path (atomic on littlefs), so a reset leaves either file
    // complete. A stale .cft is never read; confDropStaging() removes it at boot.
    bool writeLines_(const std::vector<std::string> &lines) const;

    // Rewrites the file with keys [vb, ve) set and key `drop` removed. False, with the file and the
    // in-memory view unchanged, on an I/O failure or when only dropping a key that is absent.
    bool rewrite_(const KV *vb, const KV *ve, bool overwrite, const char *drop, bool deleteEmpty = false);

public:
    // Remove a key by rewriting the file without its line(s). The whole line is dropped, including
    // any trailing inline comment. Comment-only and blank lines are kept verbatim. Returns true if
    // the key was present and the file was rewritten; false if absent or on any I/O failure.
    bool remove(const std::string &key) { return rewrite_(nullptr, nullptr, true, key.c_str()); }

    // Append-only insert: just tacks `key=val` onto the end without reading/rewriting the file.
    // Faster than add() (one open + sequential write, no parse), but it does NOT update existing
    // keys in place, so re-writing the same key GROWS the file with duplicate lines (last one wins
    // on read). Use only for one-shot writes / append-heavy paths where file growth is acceptable;
    // prefer add() for keys that get rewritten repeatedly (e.g. service enabled/log_level).
    // Returns false on any I/O failure instead of aborting (see add()).
    bool addFast(KVList values, bool overwrite = false);

    template<typename T>
    // # (const char *, char **)
    T getX(const std::string &key, T def, const std::function<T(const char *, char **)> &strto_,
           bool noDef = false) const;

    // Presence test; does not count as an access for warnUnknownKeys().
    bool has(const std::string &key) const { return find_(key) != nullptr; }

    // `key`, or its deprecated alias `old` when only that is set (warns, naming `key`). Both set: throws, or with
    // `lenient` logs an error and returns `key`.
    const char *aliasKey(const char *key, const char *old, bool lenient = false) const;

    std::vector<std::string> keys() const;

    //inline static long strtol_10(const char *s, char **endptr) { return strtol(s, endptr, 10); }

    inline static long strtol_2_8_10_16(const char *s, char **endptr) {
        int off = 0, base = 10;
        auto len = strlen(s);

        if (len > 2 and strncmp(s, "0b", 2) == 0) {
            base = 2;
            off = 2;
        } else if (len > 2 and strncmp(s, "0x", 2) == 0) {
            base = 16;
            off = 2;
        } else if (len > 1 && s[0] == '0' && strchr(s, '.') == nullptr && strchr(s, 'e') == nullptr) {
            // valid floats (not octal): 0.1, 01e1
            off = 1;
            base = 8;
        }
        return strtol(s + off, endptr, base);
    }

    long getLong(const std::string &key, long def = std::numeric_limits<long>::max()) const {
        return getX<long>(key, def, strtol_2_8_10_16);
    }

    uint8_t getByte(const std::string &key) const {
        return getX<long>(key, 255, strtol_2_8_10_16, true);
    }

    uint8_t getByte(const std::string &key, uint8_t def) const {
        return getX<long>(key, def, strtol_2_8_10_16);
    }

    long getLong(const std::string &key, int base, long def) {
        auto fn = [base](const char *s, char **endptr) { return std::strtol(s, endptr, base); };
        return getX<long>(key, def, fn);
    }

    float getFloat(const std::string &key, float def = std::numeric_limits<float>::max(),
                   bool warnIfNan = false) const;

    float f(const std::string &key, float def = std::numeric_limits<float>::max()) { return getFloat(key, def); }

    const std::string &getString(const std::string &key) const;

    [[nodiscard]] const std::string &getString(const std::string &key, const std::string &def) const {
        markAccessed_(key);
        if (auto *vp = find_(key))
            return *vp;
        return def;
        //ESP_LOGE(TAG, "key '%s' not found", key.c_str());
        //assert(false);
    }

    const char *c(const std::string &key, const char *def = nullptr) {
        markAccessed_(key);
        if (auto *vp = find_(key))
            return vp->c_str();
        return def;
    }

    // Warn for each key present in the file that no getX/getString/c call ever requested — i.e.
    // typo'd or obsolete keys silently ignored at boot. Best-effort: only meaningful for confs whose
    // keys are all read unconditionally by a single instance (parameter confs), not service confs
    // (enabled/log_level read on a separate instance) or confs with hardware-conditional reads.
    void warnUnknownKeys() const;

    explicit operator bool() const { return !_map.empty(); }
};

extern template long ConfFile::getX<long>(const std::string &, long, const std::function<long(const char *, char **)> &, bool) const;
extern template float ConfFile::getX<float>(const std::string &, float, const std::function<float(const char *, char **)> &, bool) const;

#undef TAG

// Boot, before anything reads or hashes dir: removes the stages a reset left during a ConfFile write
// or a USB-drive commit, and an uncommitted console transaction (conf-stage). False if one cannot be removed.
bool confDropStaging(const char *dir);
