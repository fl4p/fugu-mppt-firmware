#pragma once

// Minimal non-blocking HTTP/1.1 file server for one flat directory, polled from tick() (no task).
// GET /conf/ lists "name<TAB>size" lines, GET/PUT/DELETE /conf/<name> serve, replace (via a temp
// file renamed on full receipt) and delete files. HTTP Basic auth, Connection: close, CORS *.
// With portal() set and no root it serves the setup portal instead (see HttpPortal).

#include <cstdint>
#include <cstddef>
#include <string>
#include <dirent.h>

// Setup-portal routes, without auth (bind the server to the AP address, set peerMask): GET / sends page
// (gzip), POST /cmd with an X-Fugu header hands its body (one console line) to cmd, GET /log?from=N
// streams log bytes from the absolute offset N (no `from` = now; the start is sent as X-Log-Offset). A
// GET with a Host other than home's, or to any other path, is redirected to home; no CORS headers.
// read() first clamps off (UINT32_MAX = now) to what is kept, then copies up to max bytes from there
// and advances off; with dst null it only clamps.
struct HttpPortal {
    const uint8_t *page;
    uint32_t pageLen;
    const char *home;
    void (*cmd)(const char *line, size_t n);
    size_t (*read)(uint32_t &off, char *dst, size_t max);
};

class HttpConfServer {
public:
    static constexpr int MAX_CONN = 3;
    static constexpr size_t BUF_SIZE = 1024;
    static constexpr uint32_t MAX_BODY = 16384;
    static constexpr size_t MAX_NAME = 32;

    uint32_t timeoutMs = 10000;
    uint8_t maxConn = 2;
    uint32_t peerMask = 0; // network order: accept only peers in bindAddr's subnet (0 = any peer)

    // root and auth are kept by pointer; auth is base64("user:pass") (see basicToken()).
    // bindAddr: IPv4 in network order, 0 = any.
    bool begin(uint16_t port, const char *root, const char *auth, uint32_t bindAddr = 0);

    void portal(const HttpPortal *p) { _portal = p; }

    void end();

    void tick();

    int clients() const;

    static std::string basicToken(const std::string &user, const std::string &pass);

private:
    enum : uint8_t { RecvHdr = 1, RecvBody, RecvCmd, Send, Stream, Drain };

    struct Conn {
        int fd = -1, file = -1;
        DIR *dir = nullptr;
        char *buf = nullptr;
        const uint8_t *mem = nullptr; // page bytes still to send
        uint16_t len = 0, off = 0;
        uint32_t left = 0, deadline = 0; // Stream: left is the log offset
        uint8_t state = 0;
        bool created = false, stream = false;
        char name[MAX_NAME + 1] = {};
    };

    int _lfd = -1;
    uint32_t _now = 0, _bind = 0;
    const char *_root = nullptr, *_auth = nullptr;
    const HttpPortal *_portal = nullptr;
    Conn _c[MAX_CONN];

    void accept_();
    void step(Conn &c);
    void handle(Conn &c, char *body);
    void route(Conn &c, const char *m, char *target, char *body, size_t extra, long clen, bool expect,
               const char *host, bool xf);
    void cmdBody(Conn &c);
    void writeBody(Conn &c, const char *p, size_t n);
    void finishPut(Conn &c);
    void refill(Conn &c);
    void reply(Conn &c, int code, const char *hdr = "", long clen = 0);
    void drop(Conn &c);
    bool authOk(const char *h) const;
    void path(char *out, size_t sz, const char *name, bool tmp) const;
};
