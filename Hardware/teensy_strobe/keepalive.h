// Host keepalive for the continuous runs (firmware v0.5, live shots design
// 2026-11-30). A run started with max_ms 0 has no cap of its own; it stops when
// the host has not fed the keepalive (`K`) within window_ms, so a dead host
// never leaves the LEDs running. Pure, no Arduino headers: host-tested in
// host_test/test_keepalive.cpp. Times are millis(); all comparisons are
// differences, so they survive the 49.7-day wrap.
#ifndef TEENSY_STROBE_KEEPALIVE_H
#define TEENSY_STROBE_KEEPALIVE_H

#include <stdint.h>

struct Keepalive {
    uint32_t window_ms = 0;   // 0 = off
    uint32_t last_ms = 0;     // last set or feed
};

inline void keepalive_set(Keepalive& k, uint32_t window_ms, uint32_t now_ms) {
    k.window_ms = window_ms;
    k.last_ms = now_ms;
}

inline void keepalive_feed(Keepalive& k, uint32_t now_ms) {
    k.last_ms = now_ms;
}

inline bool keepalive_expired(const Keepalive& k, uint32_t now_ms) {
    return k.window_ms != 0 && (uint32_t)(now_ms - k.last_ms) > k.window_ms;
}

// The keepalive guards the uncapped runs only: a capped run (a recording that
// brings its own max_ms) is never stopped by a keepalive a dead host left on.
inline bool keepalive_stops_run(const Keepalive& k, bool uncapped, uint32_t now_ms) {
    return uncapped && keepalive_expired(k, now_ms);
}

// max_ms 0 (no cap) only while the keepalive is on; otherwise 1..cap_ms.
inline bool run_max_allowed(uint32_t max_ms, const Keepalive& k, uint32_t cap_ms) {
    if (max_ms == 0) return k.window_ms != 0;
    return max_ms <= cap_ms;
}

#endif
