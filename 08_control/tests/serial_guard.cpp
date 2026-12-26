#include "serial_guard.h"
#include <c10b/protocol.hpp>
#include <cstdio>
#include <cstdlib>

namespace {
#define CHECK(condition) do { if (!(condition)) { \
    std::fprintf(stderr,"guard check failed at %d: %s\n",__LINE__,#condition); \
    std::exit(1); } } while (0)

const auto zero = c10b::encode({});
const auto drive = c10b::encode({.080, -.300});

bool receive(serial_guard &g, const c10b::Command &f) {
    return serial_guard_receive(&g, f.data(), f.size());
}

void reset_switch(serial_guard &g) {
    for (int t=0; t<10; ++t) CHECK(!serial_guard_tick(&g, true, true));
    CHECK(!receive(g, drive));
    CHECK(!serial_guard_tick(&g, false, false));
}

void enable(serial_guard &g) {
    reset_switch(g);
    for (int i=0; i<3; ++i) {
        CHECK(!receive(g, zero));
        for (int t=0; t<10; ++t) CHECK(!serial_guard_tick(&g, false, false));
    }
    CHECK(receive(g, drive));
}

void locked(serial_guard &g) {
    for (int i=0; i<6; ++i) {
        CHECK(!receive(g, i<4 ? zero : drive));
        for (int t=0; t<10; ++t) CHECK(!serial_guard_tick(&g, false, false));
    }
}

void test() {
    serial_guard g{};
    locked(g); // cold start with switch already ON
    for (int t=0; t<9; ++t) CHECK(!serial_guard_tick(&g, true, true));
    locked(g); // a brief OFF glitch must not clear the latch
    reset_switch(g);
    for (int i=0; i<30; ++i) CHECK(!receive(g, zero)); // one burst
    CHECK(!receive(g, drive));
    reset_switch(g);
    CHECK(!receive(g, zero));
    for (int t=0; t<36; ++t) CHECK(!serial_guard_tick(&g, false, false));
    for (int i=0; i<2; ++i) {
        CHECK(!receive(g, zero));
        for (int t=0; t<10; ++t) CHECK(!serial_guard_tick(&g, false, false));
    }
    CHECK(!receive(g, drive)); // stale zero does not count
    enable(g);
    for (int i=0; i<200; ++i) {
        for (int j=0; j<10; ++j) CHECK(serial_guard_tick(&g, false, false));
        CHECK(receive(g, c10b::encode({-.080, .300})));
    }
    CHECK(receive(g, zero)); // ordinary zero reference reaches the speed loop
    CHECK(receive(g, drive));
    for (int t=1; t<36; ++t) {
        auto bad = drive;
        bad[t%bad.size()] ^= 1;
        CHECK(!receive(g, bad));
        CHECK(!serial_guard_receive(&g, drive.data(), t%drive.size()));
        CHECK(serial_guard_tick(&g, false, false));
    }
    CHECK(!serial_guard_tick(&g, false, false));
    locked(g);
    for (int i=0; i<70000; ++i) CHECK(!serial_guard_tick(&g, false, false));
    locked(g);
    enable(g);
    CHECK(!serial_guard_tick(&g, false, true)); // original low-voltage inhibit
    locked(g);
    enable(g);
    CHECK(!serial_guard_tick(&g, true, false)); // physical OFF wins
    CHECK(!receive(g, drive));
    CHECK(!serial_guard_tick(&g, false, false));
    CHECK(!receive(g, drive));
    for (auto f : {c10b::encode({.081,0}), c10b::encode({-.081,0}),
                   c10b::encode({.08,.301}), c10b::encode({.08,-.301}),
                   c10b::encode({-32.768,0}), c10b::encode({0,-32.768})}) {
        enable(g);
        CHECK(!receive(g, f));
        locked(g);
    }
    for (int i : {1,2,5,6}) {
        auto bad = zero;
        bad[i] = 1;
        bad[9] ^= 1;
        enable(g);
        CHECK(!receive(g, bad));
        locked(g);
    }
}
}
int main() {
    test();
    std::puts("PASS serial_guard");
}
