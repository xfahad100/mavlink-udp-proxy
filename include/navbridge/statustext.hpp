#pragma once
// Pilot-visible VINS readiness: one MAVLink STATUSTEXT on every ready / not-ready change.
//
// Why this reaches the ground station (verified in ArduPilot Copter-4.7.2,
// libraries/GCS_MAVLink): STATUSTEXT has no target system/component, so
// MAVLink_routing::forward() treats it as a broadcast and re-sends it on every other MAVLink
// channel that has a learned route (the GCS telemetry link). The FC also logs it as a dataflash
// "MSG" line prefixed "SRC=<sysid>/<compid>:", so the text is in the log of the flight too.
// It is forwarded only if the proxy's serial port is not a private channel (the default).
//
// Text: STATUSTEXT.text is char[50]; we keep at most 49 printable ASCII characters. Examples:
//   "VINS ready"
//   "VINS not ready: vel 0.70>0.50 m/s"          (value > limit, only the failing checks)
//   "VINS not ready: vel 0.70>0.50 m/s, yaw 6.2>5.0 deg"   (extra failing checks are dropped
//                                                  with a trailing " +" when they do not fit)
//   "VINS not ready: pose jump, needs recalibration"
// Severity: WARNING when it becomes not ready, INFO when it becomes ready.
//
// Rate: at most one message per min_interval (default 2 s). If the state changes again inside
// that interval the pilot is told the state that is current when the interval ends, so the
// last message always matches reality and a flapping estimator cannot flood the link. Nothing
// is announced at start-up (the initial state is "not ready"); the first message is the first
// change. A message is only counted as sent when the autopilot heartbeat is live.
#include "navigation.hpp"
#include "telemetry.hpp"
#include <algorithm>
#include <cstdio>
#include <cstring>

namespace navbridge {
struct ReadinessAnnouncer {
    bool enabled = true;
    uint64_t min_interval_ns = 2000000000ULL;
    bool announced_ready = false;
    uint64_t last_sent_ns = 0, sent = 0;
    enum : size_t { kMaxText = 49 };   // an enum, not a static constexpr member: no ODR definition needed in C++14

    static std::string fit(const std::string &s) {
        std::string out;
        for (char c : s) {
            if (out.size() >= kMaxText)
                break;
            out += (c >= 32 && c < 127) ? c : '?';
        }
        return out;
    }
    static bool starts_with(const std::string &s, const std::string &prefix) {
        return s.size() >= prefix.size() && s.compare(0, prefix.size(), prefix) == 0;
    }
    // The part after "VINS not ready: ".
    static std::string short_reason(const Navigation &nav) {
        static const std::string handover = "GPS/VINS handover discrepancy";
        const std::string &r = nav.reason;
        if (starts_with(r, handover)) {
            const HandoverDetail &d = nav.handover;
            char part[3][40] = {};
            int n = 0;
            if (d.velocity_bad)
                std::snprintf(part[n++], sizeof(part[0]), "vel %.2f>%.2f m/s", d.velocity_mps, nav.limits.velocity_error);
            if (d.yaw_bad)
                std::snprintf(part[n++], sizeof(part[0]), "yaw %.1f>%.1f deg", d.yaw_deg, nav.limits.attitude_error * 180 / pi);
            if (d.position_bad)
                std::snprintf(part[n++], sizeof(part[0]), "pos %.2f>%.2f m", d.position_m, nav.limits.position_error);
            if (!n)
                return "handover check failed";
            const size_t room = kMaxText - std::strlen("VINS not ready: ");
            std::string out;
            for (int i = 0; i < n; ++i) {
                const std::string next = out.empty() ? std::string(part[i]) : out + ", " + part[i];
                if (next.size() + (i + 1 < n ? 2 : 0) > room) {
                    if (out.empty())
                        out = part[i];
                    out += " +";
                    break;
                }
                out = next;
            }
            return out;
        }
        static const struct {
            const char *from, *to;
        } table[] = {
            {"estimator generation changed", "VINS reset, needs recalibration"},
            {"unreported estimator discontinuity", "pose jump, needs recalibration"},
            {"waiting for timestamp-bracketed reference", "waiting for FC reference"},
            {"autopilot parameter verification failed", "FC parameter check failed"},
            {"autopilot TIMESYNC unavailable/stale", "no FC TIMESYNC"},
            {"GPS baseline verification required", "GPS baseline not verified"},
            {"reset counter not saved", "reset counter file not writable"},
            {"initialization cancelled", "calibration cancelled"},
            {"calibration waiting for stationary GPS reference", "calibration needs vehicle still"},
            {"calibration requires disarmed", "needs disarm + source 1 + GPS"},
            {"calibration requires GPS source 1", "needs source 1 + healthy GPS"},
            {"alignment accepted", "aligned, settling"},
            {"readiness dwell", "settling"},
        };
        for (const auto &e : table)
            if (starts_with(r, e.from))
                return e.to;
        if (r.empty() || r == "ready")
            return "reason unknown";
        return r;
    }
    static std::string text(bool ready, const Navigation &nav) {
        return ready ? "VINS ready" : fit("VINS not ready: " + short_reason(nav));
    }
    bool due(bool ready, uint64_t now) const {
        return enabled && ready != announced_ready &&
               (!last_sent_ns || now < last_sent_ns || now - last_sent_ns >= min_interval_ns);
    }
    void mark_sent(bool ready, uint64_t now) {
        announced_ready = ready;
        last_sent_ns = now ? now : 1;
        ++sent;
    }
    static mavlink_message_t pack(uint8_t sysid, bool ready, const std::string &text) {
        char buf[50] = {};
        std::memcpy(buf, text.data(), std::min(text.size(), size_t(kMaxText)));
        mavlink_message_t m;
        mavlink_msg_statustext_pack(sysid, 191, &m, ready ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING, buf, 0, 0);
        return m;
    }
};
} // namespace navbridge
