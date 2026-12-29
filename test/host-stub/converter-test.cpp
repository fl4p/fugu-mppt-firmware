// Host test for SynchronousConverter's ripple current and CCM/DCM decision (buck, 60 V -> 30 V, 50 uH, 39 kHz).
//   clang++ -std=gnu++20 -fexceptions -DMOCK=1 -I test/host-stub -I src \
//       -o /tmp/converter-test test/host-stub/converter-test.cpp && /tmp/converter-test
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "esp_log.h"

#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#define unlikely(x) (x)
#define OUTPUT 1
inline void pinMode(uint8_t, int) {}
static int levels[256];
inline void digitalWrite(uint8_t pin, int level) { levels[pin] = level; }

#include "../../src/converter/buck.h"
#include "pwm/backflow.h"
#include "console/board_pins.h"

void assertPinState(uint8_t, bool, const char *, bool) {}
void UART_LOG(const char *, ...) {}

static int g_fail = 0;
#define CHECK(c) do { if (!(c)) { ++g_fail; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

int main() {
    ConfFile conv{}; conv.set("topo", "buck");
    ConfFile board{}; board.set("pwm_freq", "39000"); board.set("pwm_driver_logic", "HiLi");
    board.set("pwm_hi", "21"); board.set("pwm_li", "14"); board.set("pwm_sd", "47"); board.set("skip_assert", "1");
    ConfFile coil{}; coil.set("L0", "50e-6");
    SynchronousConverter c{};
    c.init(conv, board, coil);

    CHECK(levels[47] == 1); // legacy DIS
    for (bool high : {false,true}) {
        ConfFile pair = board;
        pair.erase("pwm_sd");
        pair.set("pwm_enable_pin", "0"); pair.set("pwm_enable_level", high ? "high" : "low");
        pair.set("bflow_enable_pin", "8"); pair.set("bflow_enable_level", high ? "high" : "low");
        checkEnablePinRoles(pair);
        SynchronousConverter test{};
        test.init(conv,pair,coil);
        CHECK(levels[0] == !high);
        test.pwmPerturb(1); CHECK(levels[0] == high);
        test.disable(); CHECK(levels[0] == !high);
        test.clampLs(true); CHECK(levels[0] == high);
        test.clampLs(false); CHECK(levels[0] == !high);
        CHECK(test.lsPulse(2)); CHECK(levels[0] == high);
        test.disable(); CHECK(levels[0] == !high);
        test.shortLs(); CHECK(levels[0] == high);

        BackflowDriver bf;
        bf.init(pair); CHECK(bf && levels[8] == !high);
        bf.enable(true); CHECK(levels[8] == high);
        bf.lockOff = BackflowDriver::LockSelftest; bf.enable(true); CHECK(levels[8] == !high);
    }
    for (const char *old : {"bflow_sd", "bflow_en"}) {
        ConfFile legacy{{old,"8"}};
        BackflowDriver bf; bf.init(legacy);
        CHECK(levels[8] == (std::string(old)=="bflow_sd"));
        bf.enable(true); CHECK(levels[8] == (std::string(old)=="bflow_en"));
    }
    auto rejected = [](ConfFile bad) {
        try { checkEnablePinRoles(bad); return false; } catch (const std::runtime_error &) { return true; }
    };
    ConfFile valid{{"pwm_driver_logic","HiLi"},{"pwm_enable_pin","8"},{"pwm_enable_level","low"}};
    for (auto v : {"", "auto", "HIGH"}) { auto b=valid; b.set("pwm_enable_level",v); CHECK(rejected(b)); }
    for (auto v : {"-1","255","256","10000000000","bad"}) { auto b=valid; b.set("pwm_enable_pin",v); CHECK(rejected(b)); }
    for (auto k : {"pwm_li","pwm_fault_pin","bflow_sd","bflow_enable_pin"}) {
        auto b=valid; b.set(k,"8"); if (std::string(k)=="bflow_enable_pin") b.set("bflow_enable_level","high");
        CHECK(rejected(b));
    }
    auto wrapped=valid; wrapped.set("pwm_hi","264"); CHECK(rejected(wrapped));
    for (auto k : {"pwm_enable_pin","pwm_enable_level"}) { auto b=valid; b.erase(k); CHECK(rejected(b)); }
    auto mixed=valid; mixed.set("pwm_sd","47"); CHECK(rejected(mixed));
    auto inen=valid; inen.set("pwm_driver_logic","InEn"); CHECK(rejected(inen));

    // Exercise the same parser, final-state check and file replacement as board-pins.
    char boardPath[] = "/tmp/fugu-board-pins-XXXXXX";
    int boardFd = mkstemp(boardPath);
    CHECK(boardFd >= 0);
    if (boardFd < 0) return 1;
    close(boardFd);
    ConfFile persisted(boardPath);
    CHECK(persisted.add({{"pwm_driver_logic","HiLi"},{"pwm_enable_pin","47"},
                         {"pwm_enable_level","high"},{"fan_pwm","40"}}, true));
    auto apply = [&](std::initializer_list<const char *> args, const ConfFile &ext) {
        ConfFile candidate(boardPath);
        BoardPinEdits edits;
        try {
            for (auto arg : args) applyBoardPinEdit(candidate, edits, arg);
            saveBoardPins(candidate, edits, ext);
            return true;
        } catch (const std::runtime_error &) { return false; }
    };
    ConfFile ext{{"mode","vedirect"},{"enabled","1"},{"tx_pin","40"}};
    CHECK(!apply({"gate=40","fan=47"}, ext));
    CHECK(!apply({"gate=40"}, ConfFile{}));
    CHECK(ConfFile(boardPath).getLong("pwm_enable_pin")==47 && ConfFile(boardPath).getLong("fan_pwm")==40);
    ext.set("enabled","0");
    CHECK(apply({"gate=40","fan=47"}, ext));
    CHECK(ConfFile(boardPath).getLong("pwm_enable_pin")==40 && ConfFile(boardPath).getLong("fan_pwm")==47);
    CHECK(!apply({"@-,-,47"}, ConfFile{}));
    CHECK(apply({"@-,-,-,-,-,-,47,-,-,-,-,-,-,-,-,-,40,-,-,-,-,-,-,-"}, ConfFile{})); // compact encoding of the reverse swap
    const auto livePins = EnableGpios::fromBoard(ConfFile(boardPath));
    CHECK(apply({"gate=39"}, ConfFile{})); // file edits take effect on reboot
    CHECK(!apply({"fan=39"}, ConfFile{})); // stale client proposes the newly occupied gate
    CHECK(ConfFile(boardPath).getLong("fan_pwm")==40);
    for (bool tx : {false,true}) {
        bool refused=false;
        try { livePins.checkUart(tx ? 47 : 4, tx ? -1 : 47); }
        catch (const std::runtime_error &) { refused=true; }
        CHECK(refused);
    }
    livePins.checkUart(39, 4);
    unlink(boardPath);
    for (bool high : {false,true}) {
        const char *legacy = high ? "bflow_en" : "bflow_sd";
        ConfFile migrated{{high ? "panel_en" : "panel_sd","40"},{legacy,"40"}};
        BackflowDriver bf;
        bf.init(migrated); bf.enable(true); CHECK(levels[40]==high);
        migrated.erase(legacy);
        CHECK(rejected(migrated));
        migrated.set("bflow_enable_pin","40");
        migrated.set("bflow_enable_level",high ? "high" : "low");
        checkEnablePinRoles(migrated);
        bf.init(migrated); CHECK(levels[40]!=high);
        bf.enable(true); CHECK(levels[40]==high);
    }

    // dI = Vout/(f L) (1 - Vout/Vin), L = 0.95 L0
    const float ir = c.rippleCurrent(60, 30);
    printf("ripple %.2f A p-p\n", ir);
    CHECK(std::fabs(ir - 30.f / (39000 * 50e-6f * 0.95f) * 0.5f) < 0.01f);

    // DCM below ripple/2 (enter), CCM above ripple/1.8 (exit)
    CHECK(c.computeDCM(60, 30, 1));
    CHECK(c.computeDCM(60, 30, 4));
    CHECK(!c.computeDCM(60, 30, 5));
    CHECK(!c.computeDCM(60, 30, 10));
    CHECK(!c.computeDCM(60, 30, 4.3f)); // hysteresis: stays CCM between 4.05 and 4.5 A
    CHECK(c.computeDCM(60, 30, 3.9f));
    CHECK(c.computeDCM(60, 30, 4.3f)); // and DCM there coming from below
    CHECK(c.computeDCM(60, 30, 0.05f));

    for (float iout = 0.1f; iout < 30; iout *= 1.1f) c.updateSyncRectMaxDuty(60, 30, iout);
    CHECK(!c.inDCM());

    // board PWM geometry the converter cannot run with fails init (pwm_deadtime_ns is checked on the MCPWM path only)
    auto initThrows = [&](const char *k, const char *v) {
        ConfFile b = board;
        b.set(k, v);
        SynchronousConverter x{};
        try { x.init(conv, b, coil); } catch (const std::exception &) { return true; }
        return false;
    };
    for (const char *v : {"nan", "-1", "2e6", "30000"}) CHECK(initThrows("boot_refresh_ns", v)); // 30 us > the period
    CHECK(initThrows("bf_pump", "nan"));
    CHECK(!initThrows("boot_refresh_ns", "2000"));

    printf(g_fail ? "%d FAILED\n" : "all passed\n", g_fail);
    return g_fail != 0;
}
