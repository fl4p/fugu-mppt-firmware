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

    explicit ConfFile(const char *path, bool no_warn_if_not_open = false) : path(path) {
        FILE *f = fopen(path, "r");
        if (!f) {
            if (!no_warn_if_not_open) {
                ESP_LOGW(TAG, "cannot read ConfFile %s", path);
            }
            return;
        }
        char buf[256];
        while (fgets(buf, sizeof(buf), f)) {
            std::string line(buf);
            auto ic = line.find_first_of('#');
            if (ic != std::string::npos)
                line = line.substr(0, ic);
            line = trim(line);
            if (line.length() == 0)
                continue;
            auto ie = line.find_first_of('=');
            if (ie == std::string::npos) {
                // tolerate a malformed line: skip it and keep the rest of the file usable, rather
                // than throwing (an uncaught throw here at boot would reboot → re-read → boot loop)
                ESP_LOGW(TAG, "skipping malformed line in %s: '=' not found in '%s'", path, line.c_str());
                continue;
            }
            auto k = trim(line.substr(0, ie));
            if (find_(k)) {
                ESP_LOGW(TAG, "duplicate key %s in file '%s'", k.c_str(), path);
            }
            set_(k, trim(line.substr(ie + 1)));
        }
        fclose(f);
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
    bool update(std::initializer_list<std::pair<const char *, const char *>> values, const char *drop = nullptr) {
        std::vector<KV> v;
        v.reserve(values.size());
        for (auto &p: values) v.emplace_back(p.first, p.second);
        return rewrite_(v.data(), v.data() + v.size(), true, drop);
    }

private:
    // The file's lines without line ends; false if it exists but cannot be read completely or holds a NUL.
    bool readLines_(std::vector<std::string> &lines) const {
        errno = 0;
        FILE *f = fopen(path, "r");
        if (!f) return errno == ENOENT;
        std::string all;
        char buf[256];
        for (size_t n; (n = fread(buf, 1, sizeof(buf), f)) > 0;) all.append(buf, n);
        bool ok = !ferror(f);
        if (fclose(f) != 0) ok = false;
        if (ok && all.find('\0') != std::string::npos) {
            errno = EINVAL;
            ok = false;
        }
        for (size_t i = 0; ok && i < all.size();) {
            size_t e = all.find('\n', i);
            if (e == std::string::npos) e = all.size();
            size_t l = e;
            while (l > i && all[l - 1] == '\r') --l;
            lines.emplace_back(all, i, l - i);
            i = e + 1;
        }
        return ok;
    }

    // Writes <path>.cft and renames it over path (atomic on littlefs), so a reset leaves either file
    // complete. A stale .cft is never read; confDropStaging() removes it at boot.
    bool writeLines_(const std::vector<std::string> &lines) const {
        const std::string tmp = std::string(path) + CONF_FILE_STAGE_SUFFIX;
        FILE *f = fopen(tmp.c_str(), "w");
        bool ok = f != nullptr;
        for (size_t i = 0; ok && i < lines.size(); ++i)
            ok = fputs(lines[i].c_str(), f) >= 0 && fputc('\n', f) != EOF;
        ok = ok && fflush(f) == 0 && fsync(fileno(f)) == 0;
        if (f && fclose(f) != 0) ok = false;
        ok = ok && rename(tmp.c_str(), path) == 0;
        if (!ok) {
            ESP_LOGE("store", "cannot write %s (errno %d)", path, errno);
            if (f) unlink(tmp.c_str());
        }
        return ok;
    }

    // Rewrites the file with keys [vb, ve) set and key `drop` removed. False, with the file and the
    // in-memory view unchanged, on an I/O failure or when only dropping a key that is absent.
    bool rewrite_(const KV *vb, const KV *ve, bool overwrite, const char *drop) {
        ConfWriteLock lock;
        std::vector<std::string> lines;
        if (!readLines_(lines)) {
            ESP_LOGE("store", "cannot read %s (errno %d)", path, errno);
            return false;
        }

        std::vector<std::string> writtenKeys;
        auto isWritten = [&](const std::string &k) {
            for (auto &w: writtenKeys) if (w == k) return true;
            return false;
        };
        auto findVal = [&](const std::string &k) -> const std::string * {
            for (auto *p = vb; p != ve; ++p) if (p->first == k) return &p->second;
            return nullptr;
        };

        std::vector<std::string> out;
        out.reserve(lines.size() + (ve - vb));
        bool dropped = false;

        for (auto &line: lines) {
            auto ic = line.find_first_of('#');
            std::string code = (ic == std::string::npos) ? line : line.substr(0, ic);
            std::string comment = (ic == std::string::npos) ? std::string{} : line.substr(ic);

            auto ie = code.find_first_of('=');
            if (ie == std::string::npos) {
                out.push_back(line); // comment-only or blank line
                continue;
            }

            auto key = trim(code.substr(0, ie));
            if (drop && key == drop) {
                dropped = true;
                continue;
            }
            auto *vp = findVal(key);
            if (!vp) {
                out.push_back(line); // a key we're not touching
                continue;
            }

            if (!overwrite)
                throw std::runtime_error("duplicate key: " + key);

            if (isWritten(key)) {
                ESP_LOGW(TAG, "collapsing duplicate key %s in %s", key.c_str(), path);
                continue; // drop redundant duplicate line
            }

            std::string nl = key + "=" + *vp;
            if (!comment.empty()) nl += "  " + comment; // keep the inline comment
            out.push_back(nl);
            writtenKeys.push_back(key);
        }

        for (auto *p = vb; p != ve; ++p)
            if (!isWritten(p->first)) out.push_back(p->first + "=" + p->second);

        if (vb == ve && !dropped) return false;
        if (!writeLines_(out)) return false;

        for (auto *p = vb; p != ve; ++p) set_(p->first, p->second); // keep in-memory view consistent
        if (drop) _map.erase(std::remove_if(_map.begin(), _map.end(), [&](const KV &p) { return p.first == drop; }),
                             _map.end());
        return true;
    }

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
    bool addFast(KVList values, bool overwrite = false) {
        FILE *f = fopen(path, "a");
        if (f == nullptr) {
            f = fopen(path, "w");
            if (f == nullptr) {
                ESP_LOGE("store", "Cannot write %s", path);
                return false;
            }
        }

        for (auto &[key, val]: values) {
            if (find_(key)) {
                if (!overwrite) {
                    fclose(f);
                    throw std::runtime_error("duplicate key: " + key);
                }
                ESP_LOGW(TAG, "addFast duplicate key %s (file grows)", key.c_str());
            }
            fputc('\n', f);
            if (fwrite(key.c_str(), key.length(), 1, f) != 1
                || fwrite("=", 1, 1, f) != 1
                || fwrite(val.c_str(), val.length(), 1, f) != 1) {
                ESP_LOGE("store", "short write to %s", path);
                fclose(f);
                return false;
            }
        }

#ifndef CONFIG_LITTLEFS_FLUSH_FILE_EVERY_WRITE
        if (fsync(fileno(f)) != 0) {
            ESP_LOGE("store", "fsync failed for %s", path);
            fclose(f);
            return false;
        }
#endif

        fclose(f);

        for (auto &[key, val]: values) set_(key, val); // keep in-memory view consistent
        return true;
    }

    template<typename T>
    // # (const char *, char **)
    T getX(const std::string &key, T def, const std::function<T(const char *, char **)> &strto_,
           bool noDef = false) const {
        // strto_ error handling https://stackoverflow.com/questions/26080829/detecting-strtol-failure
        markAccessed_(key);
        if (auto *vp = find_(key)) {
            // `key=` with nothing after it: strtoX("") returns 0 with endptr==str and no errno, so
            // both checks below wave it through and the caller silently gets a deliberate-looking
            // 0 instead of its default. A present-but-empty key means "unset", not "zero".
            if (vp->empty()) {
                ESP_LOGE(TAG, "%s:%s has an empty value", path, key.c_str());
                throw std::runtime_error("empty value for key: " + key);
            }
            char *endptr = nullptr;
            errno = 0; // reset
            T l = strto_(vp->c_str(), &endptr);
            if (errno != 0) {
                ESP_LOGE(TAG, "%s:%s: strto_(\"%s\") failed: ret=%f, errno=%i", path, key.c_str(), vp->c_str(),
                         (float) l, errno);
                throw std::runtime_error("strto_ error " + *vp);
            }
            if (*endptr != 0) {
                ESP_LOGE(TAG, "%s:%s additional chars after strtol(%s): '%s'", path, key.c_str(), vp->c_str(),
                         endptr);
                //assert(false);
                throw std::runtime_error("additional chars " + *vp);
            }
            return l;
        }

        if (!noDef && def == std::numeric_limits<T>::max()) {
            auto v = keys();
            std::string s = std::accumulate(v.begin(), v.end(), std::string{});
            ESP_LOGE(TAG, "key '%s' not found in %s (%s)", key.c_str(), s.c_str(), path);
            //assert(false);
            throw std::runtime_error("key not found: " + key);
        }

        return def;
    }

    // Presence test; does not count as an access for warnUnknownKeys().
    bool has(const std::string &key) const { return find_(key) != nullptr; }

    std::vector<std::string> keys() const {
        std::vector<std::string> keys{_map.size()};
        std::transform(_map.begin(), _map.end(), keys.begin(),
                       [](const KV &p) { return p.first; });
        return keys;
    }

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
                   bool warnIfNan = false) const {
        auto v = getX<float>(key, def, std::strtof);
        if (warnIfNan and !std::isfinite(v))
            LOG_VALUE_NOT_FINITE("conf", key.c_str(), path);
        return v;
    }

    float f(const std::string &key, float def = std::numeric_limits<float>::max()) { return getFloat(key, def); }

    const std::string &getString(const std::string &key) const {
        markAccessed_(key);
        if (auto *vp = find_(key))
            return *vp;
        throw std::runtime_error("key not found: " + key);
    }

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
    void warnUnknownKeys() const {
        for (auto &kv: _map)
            if (!wasAccessed_(kv.first))
                ESP_LOGW(TAG, "%s: unknown key '%s' (ignored)", path, kv.first.c_str());
    }

    explicit operator bool() const { return !_map.empty(); }
};

#undef TAG

// Boot, before anything reads or hashes dir: removes the stages a reset left during a ConfFile write
// or a USB-drive commit. False if one cannot be removed.
inline bool confDropStaging(const char *dir) {
    DIR *d = opendir(dir);
    if (!d) return true;
    std::vector<std::string> stale;
    for (dirent *e; (e = readdir(d));) {
        const size_t n = strlen(e->d_name);
        for (const char *sfx: {CONF_FILE_STAGE_SUFFIX, USB_DRIVE_STAGE_SUFFIX}) {
            const size_t sl = strlen(sfx);
            if (n > sl && !strcmp(e->d_name + n - sl, sfx)) stale.push_back(std::string(dir) + "/" + e->d_name);
        }
    }
    closedir(d);
    bool ok = true;
    for (auto &f: stale) {
        if (unlink(f.c_str()) == 0) {
            ESP_LOGW("conf", "removed stale %s", f.c_str());
        } else {
            ESP_LOGE("conf", "cannot remove stale %s (errno %d)", f.c_str(), errno);
            ok = false;
        }
    }
    return ok;
}
