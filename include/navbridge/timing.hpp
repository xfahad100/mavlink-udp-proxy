#pragma once
#include <cstdint>

namespace navbridge {
constexpr uint64_t clock_tolerance_ns = 2000000ULL;
inline bool timestamp_recent(uint64_t now, uint64_t capture, uint64_t max_age) {
    return capture && capture <= now && now - capture < max_age;
}
// A small SDK clock-mapping lead is held until its physical capture time.
// It is never relabelled as a fresh measurement at arrival time.
inline bool timestamp_pending(uint64_t now, uint64_t capture) {
    return capture > now && capture - now <= clock_tolerance_ns;
}
// Stream-presence status can acknowledge a bounded SDK clock lead. The
// corresponding physical measurement must still wait before publication.
inline bool timestamp_recent_or_pending(uint64_t now, uint64_t capture, uint64_t max_age) {
    return timestamp_recent(now, capture, max_age) || timestamp_pending(now, capture);
}
inline bool elapsed_since(uint64_t now, uint64_t then, uint64_t interval) {
    return now >= then && now - then > interval;
}
} // namespace navbridge
