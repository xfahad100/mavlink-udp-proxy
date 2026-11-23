// VNAV v2. Explicit little-endian fields, IEEE754 binary64, CRC32; no ABI
// structs. Identical vendored copy in the proxy, VINS and OAK repositories. See
// PROTOCOL.md.
//
// Features payload, compatible extension (the version stays 2 and every packet
// that was valid before is still valid and means the same): a feature with
// depth == 0 is a LEFT-ONLY corner. It has no right observation (all six
// `right` values are 0) and no stereo depth. Stats.stereo counts the features
// that DO carry a right observation. A receiver built before this extension
// rejects any packet that contains a left-only corner ("feature numeric"), so
// the tracker and VINS must be updated together.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace navbridge {
constexpr uint16_t wire_version = 2;
constexpr size_t header_bytes = 64, max_features = 120, max_datagram = 16384;
enum class Kind : uint16_t { Pose = 1, Imu = 2, Features = 3, TrackerStatus = 4 };
enum class State : uint8_t {
    Waiting = 0,
    Initializing = 1,
    Warming = 2,
    Healthy = 3,
    Degraded = 4,
    Failed = 5,
    Reinitializing = 6
};
enum Flag : uint32_t { CameraOK = 1, ImuOK = 2, ClockOK = 4, PoseValid = 8 };
struct Header {
    Kind kind = Kind::Pose;
    uint32_t generation = 0;
    uint64_t session = 0, sequence = 0, sensor_ns = 0, capture_ns = 0, sent_ns = 0;
    uint32_t flags = 0, resets = 0;
};
using Vec = std::array<double, 3>;
using Quat = std::array<double, 4>; // Hamilton w,x,y,z; maps body I to world W
using Cov = std::array<double, 9>;  // row-major 3x3
inline Cov unknown_cov() {
    Cov c;
    c.fill(std::numeric_limits<double>::quiet_NaN());
    return c;
}
struct Stats {
    uint32_t tracked = 0, stereo = 0, disparity = 0, dropped = 0;
    double survival = 0, latency_s = 0, image_hz = 0, imu_hz = 0, imu_gap_s = 0;
};
struct Pose {
    State state = State::Waiting;
    int8_t quality = 0;
    uint32_t faults = 0;
    Quat q{{1, 0, 0, 0}};
    Vec p{{0, 0, 0}}, v{{0, 0, 0}}, omega{{0, 0, 0}}; // v in W, omega in I
    Cov position_cov = unknown_cov(), attitude_cov = unknown_cov(), velocity_cov = unknown_cov();
    Stats stats;
};
struct Imu {
    Vec accel{{0, 0, 0}}, gyro{{0, 0, 0}};
    uint64_t gyro_before_ns = 0, gyro_after_ns = 0;
};
struct Feature {
    uint32_t id = 0;
    std::array<double, 6> left{}, right{}; // normalized x,y; pixel u,v; normalized dx/dt,dy/dt
    double depth = 0; // metres; diagnostic, not an extra VINS observation component.
                      // 0 = left-only corner: no right observation, `right` is all zero
};
inline bool has_right(const Feature &f) { return f.depth > 0; }
struct Features {
    Stats stats;
    std::vector<Feature> points;
};

class Writer {
  public:
    std::vector<uint8_t> b;
    void u8(uint8_t v) { b.push_back(v); }
    void u16(uint16_t v) {
        for (int i = 0; i < 2; ++i)
            u8(uint8_t(v >> (8 * i)));
    }
    void u32(uint32_t v) {
        for (int i = 0; i < 4; ++i)
            u8(uint8_t(v >> (8 * i)));
    }
    void u64(uint64_t v) {
        for (int i = 0; i < 8; ++i)
            u8(uint8_t(v >> (8 * i)));
    }
    void f64(double v) {
        static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559,
                      "IEEE754 required");
        uint64_t u;
        std::memcpy(&u, &v, 8);
        u64(u);
    }
    template <size_t N> void floats(const std::array<double, N> &a) {
        for (double x : a)
            f64(x);
    }
};
class Reader {
    const uint8_t *b;
    size_t n, p = 0;

  public:
    Reader(const uint8_t *data, size_t len) : b(data), n(len) {}
    uint8_t u8() {
        if (p >= n)
            throw std::runtime_error("truncated");
        return b[p++];
    }
    uint16_t u16() {
        uint16_t v = 0;
        for (int i = 0; i < 2; ++i)
            v |= uint16_t(u8()) << (8 * i);
        return v;
    }
    uint32_t u32() {
        uint32_t v = 0;
        for (int i = 0; i < 4; ++i)
            v |= uint32_t(u8()) << (8 * i);
        return v;
    }
    uint64_t u64() {
        uint64_t v = 0;
        for (int i = 0; i < 8; ++i)
            v |= uint64_t(u8()) << (8 * i);
        return v;
    }
    double f64() {
        uint64_t u = u64();
        double v;
        std::memcpy(&v, &u, 8);
        return v;
    }
    template <size_t N> void floats(std::array<double, N> &a) {
        for (double &x : a)
            x = f64();
    }
    bool done() const { return p == n; }
};
inline uint32_t crc32(const uint8_t *b, size_t n) {
    uint32_t c = 0xffffffffU;
    for (size_t i = 0; i < n; ++i) {
        c ^= b[i];
        for (int j = 0; j < 8; ++j)
            c = (c >> 1) ^ ((c & 1) ? 0xedb88320U : 0);
    }
    return c ^ 0xffffffffU;
}
inline void write_stats(Writer &w, const Stats &s) {
    w.u32(s.tracked);
    w.u32(s.stereo);
    w.u32(s.disparity);
    w.u32(s.dropped);
    w.f64(s.survival);
    w.f64(s.latency_s);
    w.f64(s.image_hz);
    w.f64(s.imu_hz);
    w.f64(s.imu_gap_s);
}
inline Stats read_stats(Reader &r) {
    Stats s;
    s.tracked = r.u32();
    s.stereo = r.u32();
    s.disparity = r.u32();
    s.dropped = r.u32();
    s.survival = r.f64();
    s.latency_s = r.f64();
    s.image_hz = r.f64();
    s.imu_hz = r.f64();
    s.imu_gap_s = r.f64();
    return s;
}
inline std::vector<uint8_t> envelope(const Header &h, const Writer &payload) {
    Writer w;
    w.u32(0x56414e56U); // bytes V N A V
    w.u16(wire_version);
    w.u16(uint16_t(h.kind));
    w.u32(uint32_t(payload.b.size()));
    w.u32(h.generation);
    w.u64(h.session);
    w.u64(h.sequence);
    w.u64(h.sensor_ns);
    w.u64(h.capture_ns);
    w.u64(h.sent_ns);
    w.u32(h.flags);
    w.u32(h.resets);
    w.b.insert(w.b.end(), payload.b.begin(), payload.b.end());
    w.u32(crc32(w.b.data(), w.b.size()));
    return w.b;
}
inline std::vector<uint8_t> encode(const Header &h, const Pose &p) {
    Writer w;
    w.u8(uint8_t(p.state));
    w.u8(uint8_t(p.quality));
    w.u16(0);
    w.u32(p.faults);
    w.floats(p.q);
    w.floats(p.p);
    w.floats(p.v);
    w.floats(p.omega);
    w.floats(p.position_cov);
    w.floats(p.attitude_cov);
    w.floats(p.velocity_cov);
    write_stats(w, p.stats);
    return envelope(h, w);
}
inline std::vector<uint8_t> encode(const Header &h, const Imu &s) {
    Writer w;
    w.floats(s.accel);
    w.floats(s.gyro);
    w.u64(s.gyro_before_ns);
    w.u64(s.gyro_after_ns);
    return envelope(h, w);
}
inline std::vector<uint8_t> encode(const Header &h, const Features &f) {
    if (f.points.size() > max_features)
        throw std::runtime_error("feature capacity");
    Writer w;
    write_stats(w, f.stats);
    w.u32(uint32_t(f.points.size()));
    for (const auto &p : f.points) {
        w.u32(p.id);
        w.floats(p.left);
        w.floats(p.right);
        w.f64(p.depth);
    }
    return envelope(h, w);
}
inline std::vector<uint8_t> encode(const Header &h, const Stats &s) {
    Writer w;
    write_stats(w, s);
    return envelope(h, w);
}
struct Packet {
    Header h;
    Pose pose;
    Imu imu;
    Features features;
    Stats stats;
};
template <size_t N> inline bool finite(const std::array<double, N> &a) {
    for (double x : a)
        if (!std::isfinite(x))
            return false;
    return true;
}
inline bool valid_cov(const Cov &c) {
    bool all_nan = true;
    for (double x : c)
        all_nan = all_nan && std::isnan(x);
    if (all_nan)
        return true;
    if (!finite(c))
        return false;
    for (int i = 0; i < 3; ++i)
        if (c[3 * i + i] < 0)
            return false;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < i; ++j) {
            if (std::abs(c[3 * i + j] - c[3 * j + i]) > 1e-8)
                return false;
            if (c[3 * i + i] * c[3 * j + j] - c[3 * i + j] * c[3 * i + j] < -1e-10)
                return false;
        }
    const double det = c[0] * (c[4] * c[8] - c[5] * c[7]) - c[1] * (c[3] * c[8] - c[5] * c[6]) +
                       c[2] * (c[3] * c[7] - c[4] * c[6]);
    return det >= -1e-10;
}
inline bool valid_stats(const Stats &s) {
    return s.stereo <= s.tracked && s.disparity <= s.tracked && std::isfinite(s.survival) &&
           s.survival >= 0 && s.survival <= 1 && std::isfinite(s.latency_s) && s.latency_s >= 0 &&
           std::isfinite(s.image_hz) && s.image_hz >= 0 && std::isfinite(s.imu_hz) &&
           s.imu_hz >= 0 && std::isfinite(s.imu_gap_s) && s.imu_gap_s >= 0;
}
inline bool decode(const uint8_t *b, size_t n, Packet &out, std::string &error) {
    try {
        if (n < header_bytes + 4 || n > max_datagram)
            throw std::runtime_error("packet size");
        Reader r(b, n - 4), crc(b + n - 4, 4);
        if (crc32(b, n - 4) != crc.u32())
            throw std::runtime_error("CRC");
        if (r.u32() != 0x56414e56U || r.u16() != wire_version)
            throw std::runtime_error("magic/version");
        Packet p;
        p.h.kind = Kind(r.u16());
        if (r.u32() != n - header_bytes - 4)
            throw std::runtime_error("payload size");
        p.h.generation = r.u32();
        p.h.session = r.u64();
        p.h.sequence = r.u64();
        p.h.sensor_ns = r.u64();
        p.h.capture_ns = r.u64();
        p.h.sent_ns = r.u64();
        p.h.flags = r.u32();
        p.h.resets = r.u32();
        if (!p.h.session || !p.h.sequence || (p.h.flags & ~uint32_t(15)))
            throw std::runtime_error("header fields");
        if (p.h.kind == Kind::Pose) {
            auto &s = p.pose;
            s.state = State(r.u8());
            s.quality = int8_t(r.u8());
            if (r.u16() != 0)
                throw std::runtime_error("reserved");
            s.faults = r.u32();
            r.floats(s.q);
            r.floats(s.p);
            r.floats(s.v);
            r.floats(s.omega);
            r.floats(s.position_cov);
            r.floats(s.attitude_cov);
            r.floats(s.velocity_cov);
            s.stats = read_stats(r);
            if (uint8_t(s.state) > 6 || s.quality < -1 || s.quality > 100 || !valid_stats(s.stats))
                throw std::runtime_error("pose status");
            double qn = 0;
            for (double v : s.q)
                qn += v * v;
            if (!finite(s.q) || std::abs(qn - 1) > 0.02 || !finite(s.p) || !finite(s.v) ||
                !finite(s.omega) || !valid_cov(s.position_cov) || !valid_cov(s.attitude_cov) ||
                !valid_cov(s.velocity_cov))
                throw std::runtime_error("pose numeric");
        } else if (p.h.kind == Kind::Imu) {
            r.floats(p.imu.accel);
            r.floats(p.imu.gyro);
            p.imu.gyro_before_ns = r.u64();
            p.imu.gyro_after_ns = r.u64();
            if (!finite(p.imu.accel) || !finite(p.imu.gyro) ||
                p.imu.gyro_before_ns > p.h.sensor_ns || p.imu.gyro_after_ns < p.h.sensor_ns ||
                p.imu.gyro_after_ns - p.imu.gyro_before_ns > 20000000)
                throw std::runtime_error("IMU sample");
        } else if (p.h.kind == Kind::Features) {
            p.features.stats = read_stats(r);
            const uint32_t count = r.u32();
            if (count > max_features || !valid_stats(p.features.stats) ||
                count > p.features.stats.tracked)
                throw std::runtime_error("features count/stats");
            uint32_t with_right = 0;
            for (uint32_t i = 0; i < count; ++i) {
                Feature f;
                f.id = r.u32();
                r.floats(f.left);
                r.floats(f.right);
                f.depth = r.f64();
                if (!finite(f.left) || !finite(f.right) || !std::isfinite(f.depth) || f.depth < 0)
                    throw std::runtime_error("feature numeric");
                if (has_right(f))
                    ++with_right;
                else
                    // A left-only corner must not carry a stray right observation.
                    for (double x : f.right)
                        if (x != 0)
                            throw std::runtime_error("feature numeric");
                for (const auto &prev : p.features.points)
                    if (f.id == prev.id)
                        throw std::runtime_error("duplicate feature");
                p.features.points.push_back(f);
            }
            if (with_right != p.features.stats.stereo)
                throw std::runtime_error("stereo count");
        } else if (p.h.kind == Kind::TrackerStatus) {
            p.stats = read_stats(r);
            if (!valid_stats(p.stats))
                throw std::runtime_error("stats");
        } else
            throw std::runtime_error("kind");
        if (!r.done())
            throw std::runtime_error("trailing payload");
        out = std::move(p);
        error.clear();
        return true;
    } catch (const std::exception &e) {
        error = e.what();
        return false;
    }
}

// New sessions/generations are reported to the owner; never silently realign
// here.
class StreamGuard {
    Header last{};
    bool have = false;
    std::set<uint64_t> retired;
    uint64_t measurement_sensor = 0, measurement_capture = 0;

  public:
    uint64_t lost = 0;
    bool accept(const Header &h, uint64_t now_ns, uint64_t max_age_ns, std::string &why,
                bool &changed, bool status = false) {
        changed = have && (h.session != last.session || h.generation != last.generation ||
                           h.resets != last.resets);
        if (retired.count(h.session)) {
            why = "retired session";
            return false;
        }
        if (h.capture_ns > now_ns + 2000000 || h.sent_ns > now_ns + 2000000 ||
            h.sent_ns < h.capture_ns || now_ns - std::min(now_ns, h.capture_ns) > max_age_ns ||
            now_ns - std::min(now_ns, h.sent_ns) > max_age_ns) {
            why = "stale/future clock";
            return false;
        }
        if (have && h.session == last.session) {
            if (h.sequence <= last.sequence || h.generation < last.generation ||
                h.resets < last.resets ||
                (!changed && !status &&
                 (h.sensor_ns <= measurement_sensor || h.capture_ns <= measurement_capture))) {
                why = "reordered/time reset";
                return false;
            }
            lost += h.sequence - last.sequence - 1;
        }
        if (!status && (!h.sensor_ns || !(h.flags & ClockOK))) {
            why = "unmapped clock";
            return false;
        }
        if (have && h.session != last.session)
            retired.insert(last.session);
        if (changed) {
            measurement_sensor = measurement_capture = 0;
        }
        if (!status) {
            measurement_sensor = h.sensor_ns;
            measurement_capture = h.capture_ns;
        }
        last = h;
        have = true;
        why.clear();
        return true;
    }
};
} // namespace navbridge
