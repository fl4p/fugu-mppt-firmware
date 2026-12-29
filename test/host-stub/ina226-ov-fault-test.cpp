// ADC_INA226 bus-OV mode under I2C faults: a failed MASK_EN poll or lost config forces the gates off,
// trips and holds the start inhibit; re-arming on a dead bus fails without asserting; a recovered bus
// re-arms with the full config, verified by readback.
#include "arduino_gpio.h"
#include "adc/ina226.h"
#include "../../../components/INA226_WE/INA226_WE/src/INA226_WE.cpp"

void (*volatile g_hwOvIsrHook)() = nullptr;
void (*volatile g_hwOvArmHook)(bool) = nullptr;
uint8_t g_isrCore[2]{};

static int fails = 0, hooks = 0, armed = -1;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

int main() {
    g_hwOvIsrHook = [] { ++hooks; };
    g_hwOvArmHook = [](bool a) { armed = a; };
    ConfFile sc, bc;
    sc.set("ina226_resistor", "0.001");
    sc.set("ina226_conv_time_us", "588");
    bc.set("ina226_alert", "5");
    ADC_INA226 adc(sc);
    CHECK(!adc.init(bc)); // sets CAL, then stops at the missing device ID
    const uint16_t conf = 0x4000 | CONV_TIME_588 << 6 | CONV_TIME_588 << 3 | CONTINUOUS, cal = 2048;
    auto configured = [&] {
        return g_ina.reg[0] == conf && g_ina.reg[5] == cal && g_ina.reg[6] == 0x2001 && g_ina.reg[7] == 24000;
    };
    auto poll = [&] { g_simUs += 5000; return adc.hasData(); };

    g_ina.reset();
    adc.setBusOvLimit(30.f);
    CHECK(adc.ovArmed() && armed == 1 && configured());
    g_hwOvTrip = false;

    g_ina.reg[6] |= 0x08; // conversion ready
    CHECK(poll());
    CHECK(!g_hwOvTrip && hooks == 0);

    // bus dies: the poll trips, forces the gates off, inhibits starts
    g_ina.failReads = -1;
    CHECK(!poll());
    CHECK(g_hwOvTrip && !adc.ovArmed() && hooks == 1 && armed == 0);

    // re-arms on the dead bus: no assert, stays tripped, gated and inhibited
    for (int i = 0; i < 5; ++i) {
        g_hwOvTrip = false;
        CHECK(!poll());
        CHECK(g_hwOvTrip && !adc.ovArmed() && armed == 0);
    }
    CHECK(hooks == 6);

    // chip reset meanwhile, bus back: the re-arm restores the whole config
    g_ina.failReads = 0;
    g_ina.reset();
    poll();
    CHECK(adc.ovArmed() && armed == 1 && configured());

    // config lost (MASK_EN reset): trip, gates off, inhibit
    g_hwOvTrip = false, hooks = 0;
    g_ina.reset();
    CHECK(!poll());
    CHECK(g_hwOvTrip && hooks == 1 && armed == 0 && !adc.ovArmed());

    // CONF write not taken (reads back the reset value): the arm fails
    g_ina.confStuck = true;
    poll();
    CHECK(!adc.ovArmed() && armed == 0 && g_ina.reg[0] == 0x4127);
    g_ina.confStuck = false;

    // CONF readback fails on both tries: the arm fails
    g_ina.failReads = 2;
    poll();
    CHECK(!adc.ovArmed() && armed == 0);

    poll();
    CHECK(adc.ovArmed() && armed == 1 && configured());

    printf("%s (%d failures)\n", fails ? "FAIL" : "PASS", fails);
    return fails != 0;
}
