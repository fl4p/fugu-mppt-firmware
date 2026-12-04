// Host tests for src/net/ha_bms_fmt.h: the Home Assistant BMS template, JSON scanning and result parsing.
//   clang++ -std=gnu++20 -I src -o /tmp/ha-bms-test test/host-stub/ha-bms-test.cpp && /tmp/ha-bms-test

#include <cstdio>
#include <string>

#include "net/ha_bms_fmt.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)
#define NEAR(a, b) CHECK(fabsf((a) - (b)) < 1e-4f)

// an event as HA 2026.11 sent it for the lab pack (temperatures unavailable)
static const char kEvent[] =
    R"({"id":1,"type":"event","event":{"result":"c=3.317|V|1796322192.5;i=-7.8|A|1796322209;q=206.73|Ah|1796322192.5;)"
    R"(v=26.5|V|1796322209;k=245.0|Ah|1796321911;0=unavailable|°C|1796314665.25;1=unavailable|°C|1796314665.25;)"
    R"(x=unknown|None|;z=1796322211.089762","listeners":{"all":false,)"
    R"("entities":["sensor.bat_caravan_charge"],"domains":[],"time":false}}})";

int main() {
    // entity ids
    CHECK(haEntityOk("sensor.bat_caravan_cell_voltages_max"));
    CHECK(!haEntityOk("sensor"));
    CHECK(!haEntityOk(".x"));
    CHECK(!haEntityOk("sensor."));
    CHECK(!haEntityOk("Sensor.x"));
    CHECK(!haEntityOk("sensor.x')}}{{states"));
    CHECK(!haEntityOk("sensor.a\"b"));
    CHECK(!haEntityOk("sensor.a.b"));
    CHECK(!haEntityOk(std::string("sensor.").append(90, 'a').c_str()));

    // template
    const char *e[HrN] = {"sensor.c", "sensor.i", nullptr, "", nullptr, nullptr, "sensor.t1", nullptr, nullptr, nullptr};
    char t[512];
    const size_t n = haBuildTemplate(t, sizeof t, e);
    CHECK(n == strlen(t));
    CHECK(!strchr(t, '"') && !strchr(t, '\\'));
    CHECK(strstr(t, "{%macro r(k,e)%}") == t);
    CHECK(strstr(t, "{%endmacro%}{{r('c','sensor.c')}}{{r('i','sensor.i')}}{{r('0','sensor.t1')}}z={{now().timestamp()}}"));
    CHECK(!strstr(t, "'q'") && !strstr(t, "'v'") && !strstr(t, "'k'"));
    char small[100];
    CHECK(haBuildTemplate(small, sizeof small, e) == 0);
    CHECK(haBuildTemplate(t, n + 1, e) == n);
    CHECK(haBuildTemplate(t, n, e) == 0);
    const char *none[HrN] = {};
    CHECK(haBuildTemplate(t, sizeof t, none) == 0);

    // JSON strings
    char s[256];
    CHECK(haJsonStr(kEvent, sizeof kEvent - 1, "type", s, sizeof s) && !strcmp(s, "event"));
    CHECK(haJsonStr(kEvent, sizeof kEvent - 1, "result", s, sizeof s));
    CHECK(strstr(s, "0=unavailable|\xC2\xB0" "C|1796314665.25;1=unavailable|\xC2\xB0" "C|1796314665.25;"));
    CHECK(!haJsonStr(kEvent, sizeof kEvent - 1, "result", s, 40)); // too long
    CHECK(!haJsonStr(kEvent, sizeof kEvent - 1, "nothere", s, sizeof s));
    CHECK(!haJsonStr(kEvent, sizeof kEvent - 1, "id", s, sizeof s)); // a number
    const char sp[] = R"({"a" : "x\"y\\z\né€", "b":1})";
    CHECK(haJsonStr(sp, sizeof sp - 1, "a", s, sizeof s) && !strcmp(s, "x\"y\\z\n\xC3\xA9\xE2\x82\xAC"));
    const char cut[] = R"({"a":"abc)";
    CHECK(!haJsonStr(cut, sizeof cut - 1, "a", s, sizeof s));
    const char badu[] = R"({"a":"\u12g4"})";
    CHECK(!haJsonStr(badu, sizeof badu - 1, "a", s, sizeof s));
    const char keyval[] = R"({"x":"result","result":"c=1|V;z=5"})"; // "result" as a value comes first
    CHECK(haJsonStr(keyval, sizeof keyval - 1, "result", s, sizeof s) && !strcmp(s, "c=1|V;z=5"));

    // success flag: HA sends no spaces, other encoders do
    const char ok1[] = R"({"id":1,"type":"result","success":true,"result":null})";
    const char ok2[] = R"({"id": 1, "type": "result", "success" : true, "result": null})";
    const char no1[] = R"({"id":1,"type":"result","success":false,"error":{"message":"success: true"}})";
    const char no2[] = R"({"id":1,"type":"result","success":"true"})";
    CHECK(haJsonTrue(ok1, sizeof ok1 - 1, "success") && haJsonTrue(ok2, sizeof ok2 - 1, "success"));
    CHECK(!haJsonTrue(no1, sizeof no1 - 1, "success") && !haJsonTrue(no2, sizeof no2 - 1, "success"));
    const char cutT[] = R"({"success":tr)";
    CHECK(!haJsonTrue(cutT, sizeof cutT - 1, "success"));

    // result parsing
    HaSample o{};
    CHECK(haJsonStr(kEvent, sizeof kEvent - 1, "result", s, sizeof s));
    CHECK(haParseResult(s, strlen(s), o));
    NEAR(o.v[HrCell], 3.317f);
    NEAR(o.v[HrIbat], -7.8f);
    NEAR(o.v[HrCharge], 206.73f);
    NEAR(o.v[HrVpack], 26.5f);
    NEAR(o.v[HrCap], 245.f);
    CHECK(std::isnan(o.v[HrTemp0]) && std::isnan(o.v[HrTemp0 + 1]) && std::isnan(o.v[HrTemp0 + 2]));
    CHECK(std::isnan(o.v[HrDelta]));
    CHECK(o.badUnit == 0);
    CHECK(o.rep[HrCell] == 1796322192.5 && o.rep[HrIbat] == 1796322209 && o.rep[HrTemp0] == 1796314665.25);
    CHECK(o.rep[HrDelta] == 0 && o.rep[HrTemp0 + 2] == 0);
    CHECK(fabs(o.now - 1796322211.089762) < 1e-3);

    const char mu[] = "d=12|mV|1;c=3317|mV|1;i=-1500|mA|;q=200500|mAh|-3;0=68|\xC2\xB0" "F|1;1=293.15|K|1;2=21|C|1;v=26.5|kV|1;z=10";
    CHECK(haParseResult(mu, sizeof mu - 1, o));
    NEAR(o.v[HrCell], 3.317f);
    NEAR(o.v[HrDelta], 0.012f);
    NEAR(o.v[HrIbat], -1.5f);
    NEAR(o.v[HrCharge], 200.5f);
    NEAR(o.v[HrTemp0], 20.f);
    NEAR(o.v[HrTemp0 + 1], 20.f);
    NEAR(o.v[HrTemp0 + 2], 21.f);
    CHECK(std::isnan(o.v[HrVpack]) && o.badUnit == 1u << HrVpack);
    CHECK(o.rep[HrIbat] == 0 && o.rep[HrCharge] == 0 && o.rep[HrCell] == 1);

    const char bad[] = "c=3.3|None|1;i=|A|1;q=12abc|Ah|1;v=nan|V|1;k=inf|Ah|1;d=1e300|V|1;z=0";
    CHECK(haParseResult(bad, sizeof bad - 1, o));
    CHECK(o.badUnit == 1u << HrCell);
    for (float x: o.v) CHECK(std::isnan(x));
    CHECK(o.now == 0);

    const char noz[] = "c=3.3|V|1;i=1|A|1";
    CHECK(!haParseResult(noz, sizeof noz - 1, o));
    const char junk[] = "hello";
    CHECK(!haParseResult(junk, sizeof junk - 1, o));
    const char unknownKey[] = "x=1|V|1;c=3.3|V|1;z=1";
    CHECK(haParseResult(unknownKey, sizeof unknownKey - 1, o));
    NEAR(o.v[HrCell], 3.3f);
    const char twoBar[] = "c=3.3|V;z=1"; // no age field: value not taken
    CHECK(haParseResult(twoBar, sizeof twoBar - 1, o) && std::isnan(o.v[HrCell]));
    const char longz[] = "c=3.3|V|1;z=1234567890123456789012345";
    CHECK(!haParseResult(longz, sizeof longz - 1, o));

    // delivery gate
    {
        const uint16_t roles = 1u << HrCell | 1u << HrIbat | 1u << HrCap;
        HaGate g{};
        auto smp = [](double now, double repC, double repI, double repK, float c = 3.3f) {
            HaSample x{};
            for (float &v: x.v) v = NAN;
            x.v[HrCell] = c, x.v[HrIbat] = -5.f, x.v[HrCap] = 245.f;
            x.rep[HrCell] = repC, x.rep[HrIbat] = repI, x.rep[HrCap] = repK, x.now = now;
            return x;
        };
        // first render: everything goes, although the cell and capacity reports are old (steady values)
        CHECK(haDeliver(smp(1000, 400, 998, 10), roles, g, 50000, 60, 10000) == roles);
        // 2 s later only the current reported: the cell is not repeated yet
        CHECK(haDeliver(smp(1002, 400, 1001, 10), roles, g, 52000, 60, 10000) == 1u << HrIbat);
        // same reports again, 10 s after the last delivery: steady values repeat while the source is alive
        CHECK(haDeliver(smp(1010, 400, 1001, 10), roles, g, 59999, 60, 10000) == 0);
        CHECK(haDeliver(smp(1010, 400, 1001, 10), roles, g, 60001, 60, 10000) == (1u << HrCell | 1u << HrCap));
        CHECK(haDeliver(smp(1011, 400, 1001, 10), roles, g, 61000, 60, 10000) == 0);
        CHECK(haDeliver(smp(1012, 400, 1001, 10), roles, g, 62001, 60, 10000) == 1u << HrIbat);
        // the newest report is 70 s old: dead source, only capacity still goes out (on its repeat)
        CHECK(haDeliver(smp(1071, 400, 1001, 10), roles, g, 121000, 60, 10000) == 1u << HrCap);
        // alive again: the cell is new, the steady current repeats (one live entity keeps the source alive)
        CHECK(haDeliver(smp(1072, 1072, 1001, 10), roles, g, 122000, 60, 10000) == (1u << HrCell | 1u << HrIbat));
        // unavailable state: not sent, even with a new report
        CHECK(!(haDeliver(smp(1080, 1080, 1079, 10, NAN), roles, g, 130000, 60, 10000) & 1u << HrCell));
        // no HA clock: not alive
        CHECK(haDeliver(smp(0, 2000, 2000, 10), roles, g, 200000, 60, 10000) == 1u << HrCap);
        // unconfigured roles never go out
        HaSample x = smp(3000, 3000, 3000, 3000);
        x.v[HrVpack] = 26.f, x.rep[HrVpack] = 3000;
        CHECK(!(haDeliver(x, roles, g, 300000, 60, 10000) & 1u << HrVpack));
    }

    // url and token
    {
        std::string h, p;
        uint16_t port = 0;
        CHECK(!haUrlParse("ws://ha.local:8123/api/websocket", h, port, p) && h == "ha.local" && port == 8123 && p == "/api/websocket");
        CHECK(!haUrlParse("http://192.168.1.200", h, port, p) && h == "192.168.1.200" && port == 80 && p == "/api/websocket");
        CHECK(!haUrlParse("http://h:8123/base/", h, port, p) && p == "/base/api/websocket");
        CHECK(!haUrlParse("ws://h/custom", h, port, p) && p == "/custom");
        CHECK(!haUrlParse("ws://h", h, port, p) && p == "/api/websocket");
        CHECK(haUrlParse("https://h", h, port, p) && haUrlParse("wss://h", h, port, p));
        CHECK(haUrlParse("h:8123", h, port, p));
        CHECK(haUrlParse("ws://h:0", h, port, p) && haUrlParse("ws://h:65536", h, port, p) && haUrlParse("ws://h:8x", h, port, p));
        CHECK(haUrlParse("ws://:80/x", h, port, p));
        CHECK(haTokenOk("eyJhbGciOiJIUzI1NiJ9.eyJpc3Mi.Xy-z_09"));
        CHECK(!haTokenOk("short") && !haTokenOk("eyJhbGciOiJIUzI1NiJ9.eyJpc3Mi\"x") && !haTokenOk(std::string(513, 'a')));
    }

    // scan request and lines
    {
        CHECK(haFilterOk("bat_caravan") && haFilterOk("sensor.jk") && !haFilterOk("") && !haFilterOk("Bat") &&
              !haFilterOk("a'b") && !haFilterOk(std::string(49, 'a').c_str()));
        char b[640];
        size_t n = haScanBody(b, sizeof b, nullptr, 0);
        CHECK(n && n == strlen(b) && b[n - 1] == '}');
        CHECK(!strchr(b + 13, '"') || strchr(b + 13, '"') == b + n - 2); // no quote inside the template string
        CHECK(strstr(b, "\\n{%endfor%}") && !strstr(b, " in s.entity_id"));
        const char *f[] = {"bat_caravan", "jk"};
        n = haScanBody(b, sizeof b, f, 2);
        CHECK(n && strstr(b, " and ('bat_caravan' in s.entity_id or 'jk' in s.entity_id)%}"));
        CHECK(!haScanBody(b, 300, f, 2));
        char o[160];
        const char *l = "sensor.bat_caravan_cell_voltages_max=3.155|V";
        CHECK(haScanLine(o, sizeof o, l, strlen(l)) && !strcmp(o, "sensor.bat_caravan_cell_voltages_max = 3.155 V"));
        l = "sensor.t=21.5|\xC2\xB0" "C";
        CHECK(haScanLine(o, sizeof o, l, strlen(l)) && !strcmp(o, "sensor.t = 21.5 \xC2\xB0" "C"));
        for (const char *bad: {"sensor.t=|V", "sensor.t=1|", "sensor.t 1|V", "Sensor.t=1|V", "sensor.t=1 2|V", "sensor.t=1|Vabcdefgh",
                               "sensor.t=1234567890123456789012345|V", "OK: x", ""})
            CHECK(!haScanLine(o, sizeof o, bad, strlen(bad)));
        CHECK(!haScanLine(o, 12, "sensor.t=1|V", 12));
    }

    if (fails) printf("%d failure(s)\n", fails);
    else printf("ha-bms-test: all passed\n");
    return fails != 0;
}
