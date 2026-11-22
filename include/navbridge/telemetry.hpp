#pragma once
#include "mavlink/ardupilotmega/mavlink.h"
#include "navigation.hpp"
#include "origin.hpp"
#include <map>

namespace navbridge {
class FCClock {
    std::deque<int64_t> offsets;

  public:
    int64_t offset_ns = 0;
    uint64_t last_sync = 0;
    bool jumped = false;
    bool response(int64_t request, int64_t fc, uint64_t now) {
        if (request <= 0 || fc <= 0 || now < uint64_t(request) ||
            now - uint64_t(request) > 30000000)
            return false;
        const int64_t value = int64_t((uint64_t(request) + now) / 2) - fc;
        if (last_sync && std::abs(value - offset_ns) > 100000000) {
            jumped = true;
            offsets.clear();
            last_sync = 0;
            return false;
        }
        offsets.push_back(value);
        if (offsets.size() > 9)
            offsets.pop_front();
        std::vector<double> v;
        for (auto x : offsets)
            v.push_back(double(x));
        offset_ns = int64_t(median(v));
        last_sync = now;
        return true;
    }
    bool ready(uint64_t now) const {
        return offsets.size() >= 3 && now >= last_sync && now - last_sync < 5000000000ULL;
    }
    uint64_t host(uint32_t boot_ms) const {
        const int64_t t = int64_t(boot_ms) * 1000000 + offset_ns;
        return t > 0 ? uint64_t(t) : 0;
    }
};
struct AttitudeSample {
    uint64_t t;
    Quat q;
    Vec omega;
};
struct PositionSample {
    uint64_t t;
    Vec p, v;
};
struct GPSStatus {
    uint64_t received = 0, sensor_us = 0;
    uint8_t fix = 0;
    uint16_t yaw_cd = 0;
    double hacc = 0, sacc = 0;
};
class Telemetry {
    std::deque<AttitudeSample> attitudes;
    std::deque<PositionSample> positions;
    template <class T> static void append(std::deque<T> &q, const T &s) {
        if (!q.empty() && s.t <= q.back().t)
            return;
        q.push_back(s);
        while (q.size() > 300)
            q.pop_front();
    }

  public:
    FCClock clock;
    std::map<std::string, float> parameters;
    uint64_t heartbeat_ns = 0, rc_ns = 0, ekf_ns = 0, version_ns = 0;
    bool armed = true, firmware_ok = false, ekf_ok = false;
    uint32_t firmware_version = 0;
    int rc = -1;
    uint8_t sysid = 1;
    int gps_instance = 0;
    GPSStatus gps;
    std::array<GPSStatus, 2> receivers{};
    VehicleIdentity identity;
    GeographicOrigin origin;
    double gps_max_hacc = 1.5, gps_max_sacc = 0.3, max_heading_difference = 5 * pi / 180;
    int gps_min_fix = 3;
    double gps_yaw_offset = 0;
    std::map<std::string, float> required_params = {
        {"AHRS_EKF_TYPE", 3},  {"EK3_ENABLE", 1},     {"RC7_OPTION", 90},    {"EK3_SRC_OPTIONS", 0},
        {"EK3_SRC1_POSXY", 3}, {"EK3_SRC1_POSZ", 1},  {"EK3_SRC1_VELXY", 3}, {"EK3_SRC1_VELZ", 3},
        {"EK3_SRC1_YAW", 2},   {"EK3_SRC2_POSXY", 6}, {"EK3_SRC2_POSZ", 1},  {"EK3_SRC2_VELXY", 6},
        {"EK3_SRC2_VELZ", 0},  {"EK3_SRC2_YAW", 6},   {"EK3_SRC3_POSXY", 3}, {"EK3_SRC3_POSZ", 1},
        {"EK3_SRC3_VELXY", 3}, {"EK3_SRC3_VELZ", 3},  {"EK3_SRC3_YAW", 2},   {"VISO_TYPE", 1},
        {"VISO_ORIENT", 0},    {"VISO_POS_X", 0},     {"VISO_POS_Y", 0},     {"VISO_POS_Z", 0},
        {"VISO_SCALE", 1}};
    bool params_ok(std::string *report = nullptr) const {
        if (report)
            report->clear();
        bool ok = true;
        auto issue = [&](const std::string &name, const std::string &detail) {
            ok = false;
            if (report) {
                if (!report->empty())
                    *report += "; ";
                *report += name + ": " + detail;
            }
        };
        for (auto &expected : required_params) {
            auto i = parameters.find(expected.first);
            if (i == parameters.end())
                issue(expected.first, "missing");
            else if (std::abs(i->second - expected.second) > 1e-5)
                issue(expected.first, report ? "got=" + std::to_string(i->second) +
                                                   " expected=" + std::to_string(expected.second)
                                             : "");
        }
        for (const auto &floor : std::map<std::string, float>{
                 {"VISO_POS_M_NSE", 0.1f}, {"VISO_VEL_M_NSE", 0.05f}, {"VISO_YAW_M_NSE", 0.05f}}) {
            auto n = parameters.find(floor.first);
            if (n == parameters.end())
                issue(floor.first, "missing");
            else if (n->second < floor.second)
                issue(floor.first, "below minimum noise floor");
        }
        auto i = parameters.find("VISO_QUAL_MIN");
        if (i == parameters.end())
            issue("VISO_QUAL_MIN", "missing");
        else if (i->second < 1 || i->second > 100)
            issue("VISO_QUAL_MIN", "must be 1..100");
        return ok;
    }
    bool live(uint64_t now) const {
        return heartbeat_ns && now >= heartbeat_ns && now - heartbeat_ns < 1500000000ULL;
    }
    void consume(const mavlink_message_t &msg, uint64_t now) {
        if (msg.sysid != sysid || msg.compid != MAV_COMP_ID_AUTOPILOT1)
            return;
        switch (msg.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT: {
            mavlink_heartbeat_t m;
            mavlink_msg_heartbeat_decode(&msg, &m);
            if (m.autopilot != MAV_AUTOPILOT_ARDUPILOTMEGA)
                return;
            heartbeat_ns = now;
            armed = m.base_mode & MAV_MODE_FLAG_SAFETY_ARMED;
            break;
        }
        case MAVLINK_MSG_ID_AUTOPILOT_VERSION: {
            mavlink_autopilot_version_t m;
            mavlink_msg_autopilot_version_decode(&msg, &m);
            firmware_version = m.flight_sw_version;
            identity.uid = m.uid;
            std::copy(m.uid2, m.uid2 + identity.uid2.size(), identity.uid2.begin());
            // Generic MAV backend, ODOMETRY handler, timestamp mapper and source
            // alignment audited against both exact release tags.
            const auto version = m.flight_sw_version >> 8;
            firmware_ok = version == 0x040700 || version == 0x040702;
            version_ns = now;
            break;
        }
        case MAVLINK_MSG_ID_PARAM_VALUE: {
            mavlink_param_value_t m;
            mavlink_msg_param_value_decode(&msg, &m);
            std::string key(m.param_id, strnlen(m.param_id, 16));
            if (std::isfinite(m.param_value))
                parameters[key] = m.param_value;
            break;
        }
        case MAVLINK_MSG_ID_RC_CHANNELS: {
            mavlink_rc_channels_t m;
            mavlink_msg_rc_channels_decode(&msg, &m);
            rc_ns = now;
            // ArduPilot read_3pos_switch uses these thresholds (RC_Channel.cpp).
            rc = m.chan7_raw < 900 || m.chan7_raw > 2200
                     ? -1
                     : (m.chan7_raw < 1200 ? 0 : (m.chan7_raw > 1800 ? 2 : 1));
            break;
        }
        case MAVLINK_MSG_ID_ATTITUDE_QUATERNION: {
            mavlink_attitude_quaternion_t m;
            mavlink_msg_attitude_quaternion_decode(&msg, &m);
            Quat q{{m.q1, m.q2, m.q3, m.q4}};
            Vec w{{m.rollspeed, m.pitchspeed, m.yawspeed}};
            double qn = 0;
            for (double x : q)
                qn += x * x;
            if (clock.ready(now) && finite(q) && finite(w) && std::abs(qn - 1) < 0.02)
                append(attitudes, {clock.host(m.time_boot_ms), normalize(q), w});
            break;
        }
        case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
            mavlink_local_position_ned_t m;
            mavlink_msg_local_position_ned_decode(&msg, &m);
            Vec p{{m.x, m.y, m.z}}, v{{m.vx, m.vy, m.vz}};
            if (clock.ready(now) && finite(p) && finite(v))
                append(positions, {clock.host(m.time_boot_ms), p, v});
            break;
        }
        case MAVLINK_MSG_ID_GPS_RAW_INT: {
            mavlink_gps_raw_int_t m;
            mavlink_msg_gps_raw_int_decode(&msg, &m);
            // Receiver presence/fix reports and fresh heading measurements are
            // separate: a 3D fix with a zero/repeated timestamp is still not
            // "no GPS" for automatic indoor-mode selection.
            receivers[0] = {now, m.time_usec, m.fix_type, m.yaw, m.h_acc * 0.001, m.vel_acc * 0.001};
            if (gps_instance == 0 && m.time_usec > gps.sensor_us) gps = receivers[0];
            break;
        }
        case MAVLINK_MSG_ID_GPS2_RAW: {
            mavlink_gps2_raw_t m;
            mavlink_msg_gps2_raw_decode(&msg, &m);
            receivers[1] = {now, m.time_usec, m.fix_type, m.yaw, m.h_acc * 0.001, m.vel_acc * 0.001};
            if (gps_instance == 1 && m.time_usec > gps.sensor_us) gps = receivers[1];
            break;
        }
        case MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN: {
            mavlink_gps_global_origin_t m;
            mavlink_msg_gps_global_origin_decode(&msg, &m);
            const GeographicOrigin candidate{true, m.latitude, m.longitude, m.altitude};
            if (candidate.valid()) origin = candidate;
            break;
        }
        case MAVLINK_MSG_ID_EKF_STATUS_REPORT: {
            mavlink_ekf_status_report_t m;
            mavlink_msg_ekf_status_report_decode(&msg, &m);
            ekf_ns = now;
            const uint16_t flags = EKF_ATTITUDE | EKF_VELOCITY_HORIZ | EKF_POS_HORIZ_ABS;
            ekf_ok = (m.flags & flags) == flags &&
                     !(m.flags & (EKF_CONST_POS_MODE | EKF_UNINITIALIZED)) &&
                     std::isfinite(m.velocity_variance) && m.velocity_variance < 1 &&
                     std::isfinite(m.pos_horiz_variance) && m.pos_horiz_variance < 1 &&
                     std::isfinite(m.compass_variance) && m.compass_variance < 1;
            break;
        }
        default:
            break;
        }
    }
    bool gps_healthy(uint64_t now) const {
        // GPS_RAW(_2) in 4.7.0 emits hdg_acc=0 (TODO), so this checks heading
        // validity and agreement only, not a nonexistent live yaw-accuracy metric.
        return live(now) && gps.received && now - gps.received < 700000000ULL &&
               gps.fix >= gps_min_fix && gps.yaw_cd > 0 && gps.yaw_cd <= 36000 && gps.hacc > 0 &&
               gps.hacc <= gps_max_hacc && gps.sacc > 0 && gps.sacc <= gps_max_sacc && ekf_ns &&
               now - ekf_ns < 700000000ULL && ekf_ok;
    }
    bool any_3d_fix(uint64_t now) const {
        for (const auto &receiver : receivers)
            if (receiver.received && now >= receiver.received &&
                now - receiver.received < 700000000ULL && receiver.fix >= 3) return true;
        return false;
    }
    bool base_ready(uint64_t now) const {
        return live(now) && firmware_ok && params_ok() && clock.ready(now);
    }
    void clear_epoch() {
        attitudes.clear(); positions.clear();
        receivers = {}; gps = {}; origin = {};
        rc_ns = ekf_ns = 0; rc = -1; armed = true;
    }
    Reference reference(uint64_t capture, uint64_t now) const {
        Reference r;
        r.disarmed = !armed;
        r.source1 = rc_ns && now - rc_ns < 700000000ULL && (rc == 0 || rc == 2);
        r.source2 = rc_ns && now - rc_ns < 700000000ULL && rc == 1;
        r.origin_ready = origin.valid();
        if (!live(now) || !firmware_ok || !params_ok() || !clock.ready(now) || attitudes.empty() ||
            positions.empty())
            return r;
        bool aok = false, pok = false;
        for (size_t i = 1; i < attitudes.size(); ++i)
            if (attitudes[i - 1].t <= capture && capture <= attitudes[i].t &&
                attitudes[i].t - attitudes[i - 1].t <= 60000000) {
                auto a = attitudes[i - 1], b = attitudes[i];
                double u = double(capture - a.t) / double(b.t - a.t);
                r.q = slerp(a.q, b.q, u);
                r.omega = add(a.omega, scale(sub(b.omega, a.omega), u));
                aok = true;
                break;
            }
        for (size_t i = 1; i < positions.size(); ++i)
            if (positions[i - 1].t <= capture && capture <= positions[i].t &&
                positions[i].t - positions[i - 1].t <= 120000000) {
                auto a = positions[i - 1], b = positions[i];
                double u = double(capture - a.t) / double(b.t - a.t);
                r.p = add(a.p, scale(sub(b.p, a.p), u));
                r.v = add(a.v, scale(sub(b.v, a.v), u));
                pok = true;
                break;
            }
        r.valid = aok && pok;
        r.gps_ready = r.valid && gps_healthy(now) &&
                      std::abs(wrap(yaw(r.q) - (gps.yaw_cd * pi / 18000 + gps_yaw_offset))) <
                          max_heading_difference;
        return r;
    }
};
} // namespace navbridge
