#include "serial_guard.h"

enum state { LOCKED = 0, OFF_SEEN, WAIT_ZERO, READY, ACTIVE };

static void reset(serial_guard *g, enum state next) {
    g->state = (uint8_t)next;
    g->age = 0;
    g->zeros = 0;
}

static int32_t signed_be(const uint8_t *p) {
    int32_t n = (int32_t)p[0] * 256 + p[1];
    return n >= 32768 ? n - 65536 : n;
}

bool serial_guard_receive(serial_guard *g, const uint8_t *p, size_t size) {
    if (g->state != WAIT_ZERO && g->state != READY && g->state != ACTIVE) return false;
    if (!p || size != 11 || p[0] != 0x7b || p[10] != 0x7d) return false;
    uint8_t checksum = 0;
    for (size_t i = 0; i < 9; ++i) checksum ^= p[i];
    if (checksum != p[9]) return false;

    const int32_t v = signed_be(p+3), w = signed_be(p+7);
    if (p[1] || p[2] || p[5] || p[6] || v < -80 || v > 80 || w < -300 || w > 300) {
        reset(g, LOCKED);
        return false;
    }
    if (g->state == WAIT_ZERO) {
        if (v || w) {
            g->zeros = 0;
        } else if (!g->zeros || g->age >= GUARD_ZERO_SPACING) {
            g->age = 0;
            if (++g->zeros == GUARD_ZERO_COUNT) g->state = READY;
        }
        return false;
    }
    g->age = 0;
    if (g->state == READY && !v && !w) return false;
    g->state = ACTIVE;
    return true;
}

bool serial_guard_tick(serial_guard *g, bool switch_off, bool hardware_inhibit) {
    if (switch_off) {
        if (g->state != OFF_SEEN) reset(g, OFF_SEEN);
        if (g->age < GUARD_OFF_COUNT) ++g->age;
    } else if (hardware_inhibit) {
        reset(g, LOCKED);
    } else if (g->state == OFF_SEEN) {
        reset(g, g->age == GUARD_OFF_COUNT ? WAIT_ZERO : LOCKED);
    } else if (g->state == WAIT_ZERO) {
        if (g->zeros && ++g->age >= GUARD_EXPIRY) reset(g, WAIT_ZERO);
    } else if (g->state == ACTIVE || g->state == READY) {
        if (++g->age >= GUARD_EXPIRY) reset(g, LOCKED);
    }
    return g->state == ACTIVE;
}
