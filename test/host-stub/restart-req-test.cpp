// Host test for src/etc/restart_req.h: the RT core's restart request, the network task's teardown
// deadline and the RT core's fallback reset.
//
//   clang++ -std=gnu++20 -I src -o /tmp/restart-req-test test/host-stub/restart-req-test.cpp && /tmp/restart-req-test
#include <cassert>
#include <initializer_list>
#include <cstdio>

#include "etc/restart_req.h"

int main() {
    // RT core asks repeatedly (the 60 s ADC-stall path calls every iteration): one deferred teardown
    for (uint32_t t0: {1000u, 0xFFFFF000u}) { // also across the 32-bit ms wrap
        RestartReq r;
        assert(!r.overdue(t0));
        assert(r.request(t0));
        for (uint32_t t = t0; t != t0 + 100; ++t) assert(!r.request(t));
        assert(!r.overdue(t0 + RestartReq::kQueueMs - 1));
        // the network task never ran the teardown: the RT core resets on its own
        assert(r.overdue(t0 + RestartReq::kQueueMs + 1));

        // the network task started the teardown at +3 s: no fallback until it had its time
        RestartReq q;
        assert(q.request(t0));
        q.teardown(t0 + 3000);
        assert(!q.overdue(t0 + 3000 + RestartReq::kTeardownMs - 1));
        assert(q.overdue(t0 + 3000 + RestartReq::kTeardownMs + 1));
        assert(!q.request(t0 + 4000));

        // refused on the network task (bootloader region not verified): no fallback, a later request re-arms
        RestartReq c;
        assert(c.request(t0));
        c.cancel();
        assert(!c.overdue(t0 + 60000));
        assert(c.request(t0 + 60000));
    }
    // a deadline that lands exactly on 0 still counts as pending
    RestartReq z;
    assert(z.request(0u - RestartReq::kQueueMs));
    assert(z.deadlineMs.load() != 0);
    std::printf("restart-req-test: all passed\n");
    return 0;
}
