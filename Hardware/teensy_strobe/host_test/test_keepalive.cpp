// Host test for keepalive.h (no Arduino needed); outside the sketch folder for
// the same reason as test_seq_schedule.cpp. From the repo root:
//     g++ -std=c++11 -Wall -Wextra -o /tmp/tkeep Hardware/teensy_strobe/host_test/test_keepalive.cpp && /tmp/tkeep
// Prints ALL OK, or the first failing check and exits 1.

#include <cstdio>
#include <cstdlib>

#include "../keepalive.h"

static int g_checks = 0;

#define CHECK(cond)                                                         \
    do {                                                                    \
        ++g_checks;                                                         \
        if (!(cond)) {                                                      \
            std::printf("FAIL line %d: %s\n", __LINE__, #cond);             \
            std::exit(1);                                                   \
        }                                                                   \
    } while (0)

static void off_never_expires() {
    Keepalive k;
    keepalive_set(k, 0, 0);
    CHECK(!keepalive_expired(k, 0));
    CHECK(!keepalive_expired(k, 4000000000u));
}

static void expired_after_window() {
    Keepalive k;
    keepalive_set(k, 2000, 0);
    CHECK(!keepalive_expired(k, 1999));
    CHECK(!keepalive_expired(k, 2000));
    CHECK(keepalive_expired(k, 2001));
}

static void feed_restarts_window() {
    Keepalive k;
    keepalive_set(k, 2000, 0);
    keepalive_feed(k, 1500);
    CHECK(!keepalive_expired(k, 3000));
    CHECK(keepalive_expired(k, 3501));
}

static void wraps_at_2_pow_32() {
    Keepalive k;
    keepalive_set(k, 2000, 0xFFFFFF00u);
    keepalive_feed(k, 0xFFFFFF80u);
    CHECK(!keepalive_expired(k, 0x00000100u));                 // 0x180 ms after the feed
    CHECK(keepalive_expired(k, 0xFFFFFF80u + 2001u));          // wraps past zero
}

static void max_ms_zero_needs_keepalive() {
    Keepalive off, on;
    keepalive_set(off, 0, 0);
    keepalive_set(on, 2000, 0);
    CHECK(!run_max_allowed(0, off, 600000));
    CHECK(run_max_allowed(0, on, 600000));
    CHECK(!run_max_allowed(600001, on, 600000));
    CHECK(run_max_allowed(60000, off, 600000));
    CHECK(run_max_allowed(600000, off, 600000));
}

int main() {
    off_never_expires();
    expired_after_window();
    feed_restarts_window();
    wraps_at_2_pow_32();
    max_ms_zero_needs_keepalive();
    std::printf("ALL OK (%d checks)\n", g_checks);
    return 0;
}
