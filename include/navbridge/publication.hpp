#pragma once
#include "telemetry.hpp"

namespace navbridge {
// Keep each existing publication condition explicit, so a stopped stream can
// be attributed to a particular gate without relaxing that gate.
inline std::string publication_blocker(const Telemetry &fc, uint64_t now, bool indoor,
                                       int quality, bool extrinsics, bool baseline, bool latency) {
    if (!extrinsics) return "extrinsics verification required";
    if (!indoor && !baseline) return "GPS baseline verification required";
    if (!latency) return "latency verification required";
    if (indoor && !fc.origin.valid()) return "indoor origin unavailable";
    if (!fc.live(now)) return "autopilot heartbeat stale";
    if (!fc.firmware_ok) return "autopilot firmware unverified";
    if (!fc.params_ok()) return "autopilot parameter verification failed";
    if (!fc.clock.ready(now)) return "autopilot TIMESYNC unavailable/stale";
    if (!fc.rc_ns || now < fc.rc_ns || now - fc.rc_ns >= 700000000ULL)
        return "RC7 telemetry unavailable/stale";
    if (quality < fc.parameters.at("VISO_QUAL_MIN")) return "quality below VISO_QUAL_MIN";
    return {};
}
} // namespace navbridge
