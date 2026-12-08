// Host e2e test for HttpConfServer: real loopback TCP against a temp-dir root.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>
#include <poll.h>

#include <atomic>
#include <mutex>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>

#include "http_conf.h"
#include "dns_captive.h"

static constexpr uint16_t PORT = 18087, PPORT = 18088;
static std::string root, auth;
static int pass = 0, failed = 0;

#define CHECK(cond) do { if (cond) ++pass; else { ++failed; fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)

static void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

static int dial(uint16_t port = PORT) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(fd, (sockaddr *) &a, sizeof a)) { perror("connect"); return -1; }
    return fd;
}

static void sendAll(int fd, const std::string &s) {
    size_t o = 0;
    while (o < s.size()) {
        ssize_t n = send(fd, s.data() + o, s.size() - o, 0);
        if (n <= 0) return;
        o += n;
    }
}

// Reads until EOF or timeout; returns what arrived. *eof tells whether the server closed.
static std::string readAll(int fd, int timeoutMs = 3000, bool *eof = nullptr) {
    std::string r;
    char b[2048];
    auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    if (eof) *eof = false;
    while (std::chrono::steady_clock::now() < end) {
        pollfd p = {fd, POLLIN, 0};
        if (poll(&p, 1, 20) <= 0) continue;
        ssize_t n = recv(fd, b, sizeof b, 0);
        if (n <= 0) { if (eof) *eof = true; break; }
        r.append(b, n);
    }
    return r;
}

static int status(const std::string &r) { return r.size() > 12 ? atoi(r.c_str() + 9) : -1; }

static std::string body(const std::string &r) {
    auto p = r.find("\r\n\r\n");
    return p == std::string::npos ? "" : r.substr(p + 4);
}

static std::string req(const std::string &raw) {
    int fd = dial();
    sendAll(fd, raw);
    auto r = readAll(fd);
    close(fd);
    return r;
}

static std::string rq(const char *method, const std::string &target, const std::string &b = "",
                      bool withLen = true, const std::string &a = auth, const std::string &extra = "") {
    std::string s = std::string(method) + " " + target + " HTTP/1.1\r\nHost: x\r\n";
    if (!a.empty()) s += "Authorization: Basic " + a + "\r\n";
    if (withLen && (!b.empty() || !strcmp(method, "PUT"))) s += "Content-Length: " + std::to_string(b.size()) + "\r\n";
    return req(s + extra + "\r\n" + b);
}

static std::string preq(const std::string &raw, int ms = 1000) {
    int fd = dial(PPORT);
    sendAll(fd, raw);
    auto r = readAll(fd, ms);
    close(fd);
    return r;
}

static std::string header(const std::string &r, const std::string &k) {
    auto p = r.find("\r\n" + k + ": ");
    if (p == std::string::npos) return "<none>";
    p += k.size() + 4;
    return r.substr(p, r.find("\r\n", p) - p);
}

// portal hooks: a 64-byte "ring" over a growing string, offsets absolute
static std::mutex logMx;
static std::string logAll, lastCmd;
static size_t fakeRead(uint32_t &off, char *dst, size_t max) {
    std::lock_guard<std::mutex> g(logMx);
    uint32_t h = logAll.size();
    if (off == UINT32_MAX || (int32_t) (off - h) > 0) off = h;
    if (h - off > 64) off = h - 64;
    size_t n = h - off < max ? h - off : max;
    if (dst) memcpy(dst, logAll.data() + off, n);
    else n = 0;
    off += n;
    return n;
}
static void logAdd(const std::string &s) {
    std::lock_guard<std::mutex> g(logMx);
    logAll += s;
}

// query for name (dotted) of qtype into b at 12, returns its length
static int dnsQuery(uint8_t *b, const std::string &name, uint16_t qtype) {
    static const uint8_t h[] = {0x12, 0x34, 0x01, 0x00, 0, 1, 0, 0, 0, 0, 0, 0};
    memcpy(b, h, 12);
    int p = 12;
    for (size_t i = 0, j; i <= name.size(); i = j + 1) {
        j = name.find('.', i);
        if (j == std::string::npos) j = name.size();
        b[p++] = (uint8_t) (j - i);
        memcpy(b + p, name.data() + i, j - i);
        p += j - i;
    }
    b[p++] = 0;
    b[p++] = qtype >> 8, b[p++] = qtype & 255, b[p++] = 0, b[p++] = 1;
    return p;
}

static void testDns() {
    uint8_t b[600];
    const uint32_t ip = htonl(0xc0a80401);
    int n = dnsQuery(b, "connectivitycheck.gstatic.com", 1);
    int r = dnsCaptiveReply(b, n, 512, ip);
    CHECK(r == n + 16 && b[0] == 0x12 && b[2] == 0x85 && b[7] == 1 && !memcmp(b + n + 12, &ip, 4));
    n = dnsQuery(b, "example.com", 28); // AAAA: no answer
    r = dnsCaptiveReply(b, n, 512, ip);
    CHECK(r == n && b[7] == 0);
    // a 512-byte query whose name ends at 507: the answer would not fit (was a stack overflow)
    std::string big;
    while (big.size() < 490) big += std::string(60, 'a') + ".";
    big.resize(494); // + 18 = 512 bytes, the zero byte at 507
    n = dnsQuery(b, big, 1);
    CHECK(n == 512);
    memset(b + 512, 0xee, 88);
    CHECK(dnsCaptiveReply(b, n, 512, ip) == 0 && b[512] == 0xee);
    n = dnsQuery(b, "a.b", 1);
    b[12] = 0xc0; // a compression pointer in a query
    CHECK(dnsCaptiveReply(b, n, 512, ip) == 0);
    n = dnsQuery(b, "abc", 1);
    CHECK(dnsCaptiveReply(b, 14, 512, ip) == 0); // name cut off
    b[2] |= 0x80; // a response
    CHECK(dnsCaptiveReply(b, n, 512, ip) == 0);
}

static void testPortal() {
    std::string page(3000, 0);
    for (size_t i = 0; i < page.size(); ++i) page[i] = (char) (i * 7);
    static HttpPortal hp;
    hp = {(const uint8_t *) page.data(), (uint32_t) page.size(), "http://192.168.4.1/",
          [](const char *l, size_t n) { lastCmd.assign(l, n); }, fakeRead};
    HttpConfServer ps;
    ps.timeoutMs = 1000;
    ps.maxConn = 3;
    ps.portal(&hp);
    CHECK(ps.begin(PPORT, nullptr, nullptr, htonl(INADDR_LOOPBACK)));
    std::atomic<bool> run{true};
    std::thread t([&] { while (run) { ps.tick(); sleepMs(1); } });

    auto r = preq("GET / HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n");
    CHECK(status(r) == 200);
    CHECK(header(r, "Content-Encoding") == "gzip");
    CHECK(body(r) == page);
    r = preq("GET /generate_204 HTTP/1.1\r\nHost: connectivitycheck.gstatic.com\r\n\r\n");
    CHECK(status(r) == 302 && header(r, "Location") == "http://192.168.4.1/");
    CHECK(header(r, "Access-Control-Allow-Origin") == "<none>"); // no CORS on the portal
    r = preq("GET / HTTP/1.1\r\nHost: evil.example\r\n\r\n"); // DNS rebinding: other names never get the page
    CHECK(status(r) == 302 && header(r, "Location") == "http://192.168.4.1/");
    CHECK(status(preq("GET /log HTTP/1.1\r\nHost: evil.example\r\n\r\n")) == 302);
    r = preq("POST /cmd HTTP/1.1\r\nHost: 192.168.4.1\r\nX-Fugu: 1\r\nContent-Length: 8\r\n\r\nstatus\r\n");
    CHECK(status(r) == 204 && lastCmd == "status");
    lastCmd.clear(); // a cross-site form post has no X-Fugu; a rebound name has another Host
    CHECK(status(preq("POST /cmd HTTP/1.1\r\nHost: 192.168.4.1\r\nContent-Length: 6\r\n\r\nstatus")) == 403);
    CHECK(status(preq("POST /cmd HTTP/1.1\r\nHost: evil.example\r\nX-Fugu: 1\r\nContent-Length: 6\r\n\r\nstatus")) == 403);
    CHECK(status(preq("POST /cmd HTTP/1.1\r\nHost: 192.168.4.1:80\r\nX-Fugu: 1\r\nContent-Length: 2\r\n\r\nip")) == 204);
    CHECK(lastCmd == "ip");
    CHECK(status(preq("GET /\r\n\r\nX Y")) == 400); // request line without a version, a space in the body
    { // body in a second segment
        int fd = dial(PPORT);
        sendAll(fd, "POST /cmd HTTP/1.1\r\nHost: 192.168.4.1\r\nX-Fugu: 1\r\nContent-Length: 12\r\n\r\nwifi ");
        sleepMs(50);
        sendAll(fd, "add a:b");
        r = readAll(fd);
        close(fd);
        CHECK(status(r) == 204 && lastCmd == "wifi add a:b");
    }
    CHECK(status(preq("POST /cmd HTTP/1.1\r\nHost: 192.168.4.1\r\nX-Fugu: 1\r\n\r\n")) == 411);
    CHECK(status(preq("POST /cmd HTTP/1.1\r\nHost: 192.168.4.1\r\nX-Fugu: 1\r\nContent-Length: 0\r\n\r\n")) == 400);
    CHECK(status(preq("POST /cmd HTTP/1.1\r\nHost: 192.168.4.1\r\nX-Fugu: 1\r\nContent-Length: 4000\r\n\r\n")) == 413);
    CHECK(status(preq("PUT /cmd HTTP/1.1\r\nContent-Length: 1\r\n\r\nx")) == 405);
    CHECK(status(preq("GET /conf/a.conf HTTP/1.1\r\n\r\n")) == 302); // no conf routes on the portal

    logAdd("old line\n");
    { // stream from now: only new lines, kept open past timeoutMs
        int fd = dial(PPORT);
        sendAll(fd, "GET /log HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n");
        r = readAll(fd, 200);
        CHECK(status(r) == 200 && header(r, "X-Log-Offset") == "9" && body(r).empty());
        sleepMs(1300);
        logAdd("OK: status\n");
        bool eof = false;
        r += readAll(fd, 300, &eof);
        CHECK(!eof && body(r) == "OK: status\n");
        // a second reader replaces the first; resume from an offset
        int fd2 = dial(PPORT);
        sendAll(fd2, "GET /log?from=9 HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n");
        auto r2 = readAll(fd2, 300);
        CHECK(header(r2, "X-Log-Offset") == "9" && body(r2) == "OK: status\n");
        readAll(fd, 300, &eof);
        CHECK(eof);
        close(fd);
        close(fd2);
    }
    logAdd(std::string(100, 'x'));
    r = preq("GET /log?from=0 HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n", 300); // older than kept: clamped
    CHECK(header(r, "X-Log-Offset") == std::to_string(logAll.size() - 64) && body(r) == std::string(64, 'x'));
    sleepMs(50);
    CHECK(ps.clients() == 0);

    run = false;
    t.join();
    ps.end();

    // peerMask: a peer outside the bound address's subnet is closed at once (here: bound to any = 0.0.0.0/32)
    ps.peerMask = 0xffffffff;
    CHECK(ps.begin(PPORT, nullptr, nullptr, 0));
    run = true;
    std::thread t2([&] { while (run) { ps.tick(); sleepMs(1); } });
    CHECK(preq("GET / HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n", 300).empty());
    run = false;
    t2.join();
    ps.end();
}

static std::string slurp(const std::string &name) {
    std::ifstream f(root + "/" + name, std::ios::binary);
    if (!f) return "<missing>";
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

static void put(const std::string &name, const std::string &data) {
    std::ofstream(root + "/" + name, std::ios::binary) << data;
}

static bool exists(const std::string &name) {
    struct stat st;
    return !stat((root + "/" + name).c_str(), &st);
}

int main() {
    signal(SIGPIPE, SIG_IGN);
    char tmpl[] = "/tmp/httpconfXXXXXX";
    root = mkdtemp(tmpl);
    put("a.conf", "hello");
    put(".hidden", "x");
    mkdir((root + "/sub").c_str(), 0755);

    CHECK(HttpConfServer::basicToken("user", "pass") == "dXNlcjpwYXNz");
    CHECK(HttpConfServer::basicToken("u", "p1") == "dTpwMQ==");
    CHECK(HttpConfServer::basicToken("ab", "c") == "YWI6Yw==");
    CHECK(HttpConfServer::basicToken("ab", "cd") == "YWI6Y2Q=");
    auth = HttpConfServer::basicToken("admin", "s3cret");

    HttpConfServer srv;
    srv.timeoutMs = 1500;
    if (!srv.begin(PORT, root.c_str(), auth.c_str())) { fprintf(stderr, "begin failed\n"); return 1; }
    std::atomic<bool> run{true};
    std::thread t([&] { while (run) { srv.tick(); sleepMs(1); } });

    // auth
    auto r = rq("GET", "/conf/", "", true, "");
    CHECK(status(r) == 401);
    CHECK(r.find("WWW-Authenticate: Basic") != std::string::npos);
    r = rq("GET", "/conf/", "", true, HttpConfServer::basicToken("admin", "wrong"));
    CHECK(status(r) == 401);
    r = rq("GET", "/conf/", "", true, auth + "x");
    CHECK(status(r) == 401);
    CHECK(status(req("GET /\r\n\r\nX Y")) == 400); // no version: a space in the body must not be taken for it
    r = req("GET /conf/a.conf HTTP/1.1\r\nauthorization: basic " + auth + "  \r\n\r\n");
    CHECK(status(r) == 200);

    // list + get
    r = rq("GET", "/conf/");
    CHECK(status(r) == 200);
    CHECK(body(r) == "a.conf\t5\n");
    CHECK(r.find("Access-Control-Allow-Origin: *") != std::string::npos);
    r = rq("GET", "/conf");
    CHECK(status(r) == 200 && body(r) == "a.conf\t5\n");
    r = rq("GET", "/conf/a.conf?t=1");
    CHECK(status(r) == 200 && body(r) == "hello");
    CHECK(r.find("Content-Length: 5\r\n") != std::string::npos);
    CHECK(status(rq("GET", "/conf/nope.conf")) == 404);
    CHECK(status(rq("GET", "/other")) == 404);
    CHECK(status(rq("GET", "/conference")) == 404);

    // put new, overwrite, large (chunked through the 1 KB buffer)
    r = rq("PUT", "/conf/b.conf", "k=v\n");
    CHECK(status(r) == 201 && slurp("b.conf") == "k=v\n");
    r = rq("PUT", "/conf/a.conf", "world!");
    CHECK(status(r) == 204 && slurp("a.conf") == "world!");
    std::string big;
    for (int i = 0; i < 12000; ++i) big += char('a' + i % 26);
    r = rq("PUT", "/conf/big.conf", big);
    CHECK(status(r) == 201 && slurp("big.conf") == big);
    r = rq("GET", "/conf/big.conf");
    CHECK(status(r) == 200 && body(r) == big);
    r = rq("PUT", "/conf/empty.conf", "");
    CHECK(status(r) == 201 && slurp("empty.conf").empty());
    {
        int fd = dial();
        sendAll(fd, "PUT /conf/e.conf HTTP/1.1\r\nAuthorization: Basic " + auth +
                    "\r\nContent-Length: 3\r\nExpect: 100-continue\r\n\r\n");
        CHECK(readAll(fd, 300) == "HTTP/1.1 100 Continue\r\n\r\n");
        sendAll(fd, "abc");
        CHECK(status(readAll(fd)) == 201 && slurp("e.conf") == "abc");
        close(fd);
    }

    // aborted upload: peer closes mid-body
    {
        int fd = dial();
        sendAll(fd, "PUT /conf/a.conf HTTP/1.1\r\nAuthorization: Basic " + auth +
                    "\r\nContent-Length: 100\r\n\r\npartial");
        sleepMs(50);
        CHECK(exists(".a.conf"));
        close(fd);
        sleepMs(100);
        CHECK(slurp("a.conf") == "world!");
        CHECK(!exists(".a.conf"));
    }
    // aborted upload: peer stalls mid-body until the timeout
    {
        int fd = dial();
        sendAll(fd, "PUT /conf/a.conf HTTP/1.1\r\nAuthorization: Basic " + auth +
                    "\r\nContent-Length: 100\r\n\r\nstall");
        bool eof;
        readAll(fd, 2500, &eof);
        CHECK(eof);
        close(fd);
        CHECK(slurp("a.conf") == "world!" && !exists(".a.conf"));
    }

    // delete
    CHECK(status(rq("DELETE", "/conf/b.conf")) == 204 && !exists("b.conf"));
    CHECK(status(rq("DELETE", "/conf/b.conf")) == 404);

    // names
    for (const char *bad: {"/conf/../x", "/conf/..", "/conf/.hidden", "/conf/a%2fb", "/conf/sub/x",
                           "/conf/0123456789012345678901234567890123"}) {
        r = rq("GET", bad);
        CHECK(status(r) == 400);
        if (status(r) != 400) fprintf(stderr, "  name %s -> %d\n", bad, status(r));
    }
    CHECK(status(rq("PUT", "/conf/../evil", "x")) == 400 && !exists("../evil"));
    CHECK(status(rq("GET", "/conf/01234567890123456789012345678901")) == 404); // 32 chars ok

    // limits
    r = rq("PUT", "/conf/huge.conf", std::string(16385, 'x'));
    CHECK(status(r) == 413 && !exists("huge.conf") && !exists(".huge.conf"));
    r = rq("PUT", "/conf/max.conf", std::string(16384, 'y'));
    CHECK(status(r) == 201 && slurp("max.conf").size() == 16384);
    CHECK(status(rq("PUT", "/conf/c.conf", "", false)) == 411);
    CHECK(status(rq("PUT", "/conf/c.conf", "", false, auth, "Transfer-Encoding: chunked\r\n")) == 411);
    CHECK(status(rq("PUT", "/conf/c.conf", "", false, auth, "Content-Length: -1\r\n")) == 400);
    CHECK(status(rq("PUT", "/conf/c.conf", "", false, auth, "Content-Length: 12x\r\n")) == 400);
    CHECK(status(req("GET /" + std::string(1100, 'a') + " HTTP/1.1\r\n\r\n")) == 414);
    CHECK(status(req("GET / HTTP/1.1\r\nX-Pad: " + std::string(1100, 'a') + "\r\n\r\n")) == 431);
    CHECK(status(req("GARBAGE\r\n\r\n")) == 400);

    // methods
    CHECK(status(rq("POST", "/conf/a.conf", "x")) == 405);
    CHECK(status(rq("DELETE", "/conf/")) == 405);
    r = req("OPTIONS /conf/a.conf HTTP/1.1\r\nOrigin: http://x\r\nAccess-Control-Request-Method: PUT\r\n\r\n");
    CHECK(status(r) == 204);
    CHECK(r.find("Access-Control-Allow-Methods: GET, PUT, DELETE") != std::string::npos);
    CHECK(r.find("Access-Control-Allow-Headers: Authorization, Content-Type") != std::string::npos);
    CHECK(r.find("Access-Control-Allow-Origin: *") != std::string::npos);

    // 2 concurrent + 3rd queued until a slot frees
    {
        std::string get = "GET /conf/a.conf HTTP/1.1\r\nAuthorization: Basic " + auth + "\r\n";
        int c1 = dial(), c2 = dial();
        sendAll(c1, get);
        sendAll(c2, get);
        sleepMs(50);
        CHECK(srv.clients() == 2);
        int c3 = dial();
        CHECK(c3 >= 0);
        sendAll(c3, get + "\r\n");
        auto r3 = readAll(c3, 300);
        CHECK(r3.empty());
        sendAll(c1, "\r\n");
        auto r1 = readAll(c1);
        CHECK(status(r1) == 200 && body(r1) == "world!");
        r3 += readAll(c3);
        CHECK(status(r3) == 200 && body(r3) == "world!");
        sendAll(c2, "\r\n");
        CHECK(status(readAll(c2)) == 200);
        close(c1);
        close(c2);
        close(c3);
    }

    // slow loris: header dribbled, server closes after timeoutMs
    {
        int fd = dial();
        auto t0 = std::chrono::steady_clock::now();
        bool eof = false;
        for (int i = 0; i < 40 && !eof; ++i) {
            sendAll(fd, "G");
            readAll(fd, 100, &eof);
        }
        auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
        CHECK(eof);
        CHECK(ms >= 1400 && ms < 2500);
        close(fd);
    }
    sleepMs(50);
    CHECK(srv.clients() == 0);

    run = false;
    t.join();
    srv.end();
    testDns();
    testPortal();
    std::string cmd = "rm -rf " + root;
    system(cmd.c_str());
    printf("%d passed, %d failed\n", pass, failed);
    return failed != 0;
}
