#pragma once
#include "math.hpp"
#include "timing.hpp"
#include <deque>
#include <map>
#include <memory>

namespace navbridge {
inline bool valid_interval(double dt, double max_dt = 0.15) {
    return std::isfinite(dt) && dt > 1e-6 && dt <= max_dt;
}
// A group owns its buffers until consumption. Timestamp and arrival age checks
// are independent of sequence equality. Completed or expired groups cannot be
// reused.
template <class Left, class Right, class Disparity> class StereoSync {
  public:
    struct Group {
        std::shared_ptr<Left> left;
        std::shared_ptr<Right> right;
        std::shared_ptr<Disparity> disparity;
        uint64_t lt = 0, rt = 0, dt = 0, arrival = 0;
        int64_t seq = -1;
    };
    uint64_t dropped = 0;
    size_t capacity = 8;
    uint64_t max_age_ns = 150000000, max_skew_ns = 2000000;

  private:
    std::map<int64_t, Group> groups;
    int64_t consumed = -1;
    Group *entry(int64_t seq, uint64_t now) {
        expire(now);
        if (seq <= consumed) {
            ++dropped;
            return nullptr;
        }
        auto &g = groups[seq];
        if (!g.arrival) {
            g.arrival = now;
            g.seq = seq;
        }
        while (groups.size() > capacity) {
            ++dropped;
            groups.erase(groups.begin());
        }
        auto it = groups.find(seq);
        return it == groups.end() ? nullptr : &it->second;
    }

  public:
    void expire(uint64_t now) {
        for (auto it = groups.begin(); it != groups.end();) {
            if (now >= it->second.arrival && now - it->second.arrival > max_age_ns) {
                ++dropped;
                it = groups.erase(it);
            } else
                ++it;
        }
    }
    void left(int64_t seq, uint64_t ts, std::shared_ptr<Left> p, uint64_t now) {
        auto g = entry(seq, now);
        if (g) {
            g->left = std::move(p);
            g->lt = ts;
        }
    }
    void right(int64_t seq, uint64_t ts, std::shared_ptr<Right> p, uint64_t now) {
        auto g = entry(seq, now);
        if (g) {
            g->right = std::move(p);
            g->rt = ts;
        }
    }
    void disparity(int64_t seq, uint64_t ts, std::shared_ptr<Disparity> p, uint64_t now) {
        auto g = entry(seq, now);
        if (g) {
            g->disparity = std::move(p);
            g->dt = ts;
        }
    }
    template <class Ready> bool take(uint64_t now, Group &out, Ready ready) {
        expire(now);
        for (auto it = groups.begin(); it != groups.end(); ++it) {
            const auto &g = it->second;
            if (!g.left || !g.right || !g.disparity)
                continue;
            if (std::max({g.lt, g.rt, g.dt}) - std::min({g.lt, g.rt, g.dt}) > max_skew_ns) {
                ++dropped;
                groups.erase(it);
                return false;
            }
            if (!ready(g))
                return false;
            out = g;
            consumed = g.seq;
            for (auto p = groups.begin(); p != it; ++p)
                ++dropped;
            groups.erase(groups.begin(), std::next(it));
            return true;
        }
        return false;
    }
    bool take(uint64_t now, Group &out) {
        return take(now, out, [](const Group &) { return true; });
    }
    size_t size() const { return groups.size(); }
};
class ImuInterpolator {
  public:
    struct Sample {
        uint64_t sensor_ns = 0, host_ns = 0;
        Vec v{{0, 0, 0}};
    };
    struct Result {
        Header h;
        Imu imu;
    };
    uint64_t rejected = 0;
    double gap_s = 0, hz = 0;

  private:
    std::deque<Sample> acc, gyro;
    uint64_t last_acc = 0, last_gyro = 0;
    bool push(std::deque<Sample> &q, const Sample &s, uint64_t &last) {
        if (!s.sensor_ns || !s.host_ns || s.sensor_ns <= last || !finite(s.v)) {
            ++rejected;
            return false;
        }
        if (last) {
            const double dt = (s.sensor_ns - last) * 1e-9;
            if (&q == &acc) {
                gap_s = dt;
                hz = 1 / dt;
            }
        }
        last = s.sensor_ns;
        q.push_back(s);
        if (q.size() > 32) {
            q.pop_front();
            ++rejected;
        }
        return true;
    }

  public:
    bool acceleration(const Sample &s) { return push(acc, s, last_acc); }
    bool angular_velocity(const Sample &s) { return push(gyro, s, last_gyro); }
    bool take(uint64_t now, Result &result) {
        while (!acc.empty()) {
            const auto a = acc.front();
            if (timestamp_pending(now, a.host_ns))
                return false;
            if (a.host_ns > now + 2000000 || now - std::min(now, a.host_ns) > 100000000) {
                acc.pop_front();
                ++rejected;
                continue;
            }
            if (gyro.empty())
                return false;
            if (a.sensor_ns < gyro.front().sensor_ns) {
                acc.pop_front();
                ++rejected;
                continue;
            }
            while (gyro.size() > 1 && gyro[1].sensor_ns <= a.sensor_ns)
                gyro.pop_front();
            if (gyro.front().sensor_ns == a.sensor_ns) {
                result.imu.gyro = gyro.front().v;
                result.imu.gyro_before_ns = result.imu.gyro_after_ns = a.sensor_ns;
            } else {
                if (gyro.size() < 2)
                    return false;
                auto l = gyro[0], r = gyro[1];
                if (r.sensor_ns - l.sensor_ns > 20000000) {
                    acc.pop_front();
                    ++rejected;
                    continue;
                }
                result.imu.gyro =
                    add(l.v, scale(sub(r.v, l.v), double(a.sensor_ns - l.sensor_ns) /
                                                      double(r.sensor_ns - l.sensor_ns)));
                result.imu.gyro_before_ns = l.sensor_ns;
                result.imu.gyro_after_ns = r.sensor_ns;
            }
            result.imu.accel = a.v;
            result.h.sensor_ns = a.sensor_ns;
            result.h.capture_ns = a.host_ns;
            acc.pop_front();
            return true;
        }
        return false;
    }
};
} // namespace navbridge
