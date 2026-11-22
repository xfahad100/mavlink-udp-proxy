#pragma once
#include "telemetry.hpp"
#include <functional>

namespace navbridge {
enum class StartupMode { GPS, Auto, Indoor };
inline StartupMode startup_mode(const std::string &name) {
    if (name == "gps") return StartupMode::GPS;
    if (name == "auto") return StartupMode::Auto;
    if (name == "indoor") return StartupMode::Indoor;
    throw std::runtime_error("startup_mode must be gps, auto or indoor");
}
inline const char *frame_name(AlignmentFrame frame) {
    return frame == AlignmentFrame::Indoor ? "indoor" : frame == AlignmentFrame::GPS ? "gps" : "none";
}
class Startup {
    uint64_t no_gps_since = 0, next_cache_attempt = 0, last_restore = 0;
    GeographicOrigin observed_origin;
    bool indoor_latched = false;
  public:
    StartupMode mode = StartupMode::GPS;
    uint64_t no_gps_wait_ns = 5000000000ULL;
    double indoor_heading = 0;
    std::string cache_path;
    OriginRecord cached;
    bool cached_valid = false, indoor_requested = false;
    std::string origin_status = "waiting for EKF origin";
    std::string cache_error;
    void load_cache() {
        std::string why;
        cached_valid = load_origin(cache_path, cached, why);
        if (!cached_valid) { origin_status = why; cache_error = why; }
    }
    void tick(Telemetry &fc, Navigation &nav, uint64_t now,
              const std::function<void(const mavlink_message_t &)> &send) {
        if (nav.aligned) indoor_latched = nav.frame == AlignmentFrame::Indoor;
        if (fc.any_3d_fix(now)) no_gps_since = 0;
        else if (!no_gps_since) no_gps_since = now;
        const bool absent = no_gps_since && now - no_gps_since >= no_gps_wait_ns;
        const bool rc_middle = fc.rc_ns && now >= fc.rc_ns &&
            now - fc.rc_ns < 700000000ULL && fc.rc == 1;
        indoor_requested = mode != StartupMode::GPS && rc_middle && !fc.armed &&
            (mode == StartupMode::Indoor || indoor_latched || absent);

        if (fc.origin.valid()) {
            // ArduPilot may correct the origin's altitude while barometer
            // height is selected. That does not change our horizontal frame.
            if (observed_origin.valid() &&
                (observed_origin.latitude != fc.origin.latitude || observed_origin.longitude != fc.origin.longitude))
                nav.invalidate("EKF origin changed; reinitialization required");
            observed_origin = fc.origin;
            origin_status = "confirmed";
            if (!fc.armed && fc.live(now) && fc.firmware_ok && fc.identity.known() &&
                (!cached_valid || !cached.matches(fc.sysid, fc.identity) || !(cached.origin == fc.origin)) &&
                now >= next_cache_attempt) {
                next_cache_attempt = now + 5000000000ULL;
                OriginRecord latest;
                latest.sysid = fc.sysid; latest.identity = fc.identity; latest.origin = fc.origin;
                latest.saved_unix_s = uint64_t(std::time(nullptr));
                std::string why;
                if (save_origin(cache_path, latest, why)) {
                    cached = latest; cached_valid = true; cache_error.clear();
                } else cache_error = why;
            }
            return;
        }
        if (!indoor_requested || !fc.base_ready(now)) return;
        if (!cached_valid) { origin_status = "indoor origin unavailable: cache missing/invalid"; return; }
        if (!fc.identity.known()) { origin_status = "waiting for autopilot identity"; return; }
        if (!cached.matches(fc.sysid, fc.identity)) { origin_status = "origin cache belongs to another autopilot"; return; }
        origin_status = "waiting for cached origin confirmation";
        if (last_restore && now - last_restore < 1000000000ULL) return;
        last_restore = now;
        mavlink_message_t message;
        mavlink_msg_set_gps_global_origin_pack(fc.sysid, 191, &message, fc.sysid,
            cached.origin.latitude, cached.origin.longitude, cached.origin.altitude, 0);
        send(message);
    }
};
} // namespace navbridge
