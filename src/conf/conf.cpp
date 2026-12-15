#include "conf/conf.h"
#include "conf/small_buf.h"

#define TAG "conf"

ConfFile::ConfFile(const char *path, bool no_warn_if_not_open) : path(path) {
    FILE *f = smallBuf(fopen(path, "r"));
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

bool ConfFile::update(std::initializer_list<std::pair<const char *, const char *>> values, const char *drop) {
    std::vector<KV> v;
    v.reserve(values.size());
    for (auto &p: values) v.emplace_back(p.first, p.second);
    return rewrite_(v.data(), v.data() + v.size(), true, drop);
}

bool ConfFile::readLines_(std::vector<std::string> &lines) const {
    errno = 0;
    FILE *f = smallBuf(fopen(path, "r"));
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

bool ConfFile::writeLines_(const std::vector<std::string> &lines) const {
    const std::string tmp = std::string(path) + CONF_FILE_STAGE_SUFFIX;
    FILE *f = smallBuf(fopen(tmp.c_str(), "w"));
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

bool ConfFile::rewrite_(const KV *vb, const KV *ve, bool overwrite, const char *drop, bool deleteEmpty) {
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

        if (deleteEmpty && vp->empty()) continue;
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
        if (!(deleteEmpty && p->second.empty()) && !isWritten(p->first)) out.push_back(p->first + "=" + p->second);

    if (vb == ve && !dropped) return false;
    if (!writeLines_(out)) return false;

    for (auto *p = vb; p != ve; ++p) {
        if (deleteEmpty && p->second.empty()) erase(p->first);
        else set_(p->first, p->second);
    }
    if (drop) erase(drop);
    return true;
}

bool ConfFile::addFast(KVList values, bool overwrite) {
    FILE *f = smallBuf(fopen(path, "a"));
    if (f == nullptr) {
        f = smallBuf(fopen(path, "w"));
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
T ConfFile::getX(const std::string &key, T def, const std::function<T(const char *, char **)> &strto_,
       bool noDef) const {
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

std::vector<std::string> ConfFile::keys() const {
    std::vector<std::string> keys{_map.size()};
    std::transform(_map.begin(), _map.end(), keys.begin(),
                   [](const KV &p) { return p.first; });
    return keys;
}

float ConfFile::getFloat(const std::string &key, float def, bool warnIfNan) const {
    auto v = getX<float>(key, def, std::strtof);
    if (warnIfNan and !std::isfinite(v))
        LOG_VALUE_NOT_FINITE("conf", key.c_str(), path);
    return v;
}

const std::string &ConfFile::getString(const std::string &key) const {
    markAccessed_(key);
    if (auto *vp = find_(key))
        return *vp;
    throw std::runtime_error("key not found: " + key);
}

const char *ConfFile::aliasKey(const char *key, const char *old, bool lenient) const {
    if (!has(old)) return key;
    if (has(key)) {
        auto msg = std::string(path) + ": " + key + " and its old name " + old + " are both set";
        if (!lenient) throw std::runtime_error(msg);
        ESP_LOGE(TAG, "%s, reading %s", msg.c_str(), key);
        return key;
    }
    ESP_LOGW(TAG, "%s: %s is deprecated, rename it to %s", path, old, key);
    return old;
}

void ConfFile::warnUnknownKeys() const {
    for (auto &kv: _map)
        if (!wasAccessed_(kv.first))
            ESP_LOGW(TAG, "%s: unknown key '%s' (ignored)", path, kv.first.c_str());
}

template long ConfFile::getX<long>(const std::string &, long, const std::function<long(const char *, char **)> &, bool) const;
template float ConfFile::getX<float>(const std::string &, float, const std::function<float(const char *, char **)> &, bool) const;

#undef TAG

bool confDropStaging(const char *dir) {
    DIR *d = opendir(dir);
    if (!d) return true;
    std::vector<std::string> stale;
    for (dirent *e; (e = readdir(d));) {
        const size_t n = strlen(e->d_name);
        for (const char *sfx: {CONF_FILE_STAGE_SUFFIX, USB_DRIVE_STAGE_SUFFIX, CONSOLE_STAGE_SUFFIX}) {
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
