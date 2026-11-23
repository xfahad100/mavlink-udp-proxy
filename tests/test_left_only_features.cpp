// Features with and without a right observation in one packet. This file is
// identical in the proxy, VINS and OAK repositories, like wire.hpp itself.
#include "navbridge/wire.hpp"
#include <cassert>
#include <iostream>
using namespace navbridge;

static Header header() {
    Header h;
    h.kind = Kind::Features;
    h.session = 10;
    h.sequence = 1;
    h.flags = CameraOK | ImuOK | ClockOK;
    h.sensor_ns = 100;
    h.capture_ns = 1000;
    h.sent_ns = 1001;
    return h;
}
static Feature stereo(uint32_t id, double depth) {
    Feature f;
    f.id = id;
    f.depth = depth;
    f.left = {{0.10, 0.02, 367.3, 198.1, 0.01, -0.02}};
    f.right = {{0.10 - 0.07529 / depth, 0.02, 367.3 - 31.72 / depth, 198.1, 0.01, -0.02}};
    return f;
}
static Feature left_only(uint32_t id) {
    Feature f;
    f.id = id;
    f.left = {{-0.20, 0.05, 240.9, 210.8, 0.03, 0.00}};
    return f;
}
static bool roundtrip(const Features &f, Packet &p, std::string &why) {
    const auto bytes = encode(header(), f);
    return decode(bytes.data(), bytes.size(), p, why);
}

int main() {
    Packet p;
    std::string why;

    // 1. Mixed packet: 2 corners with depth, 3 without. stereo counts only the first kind.
    Features f;
    f.stats.tracked = 6;
    f.stats.stereo = 2;
    f.stats.disparity = 3;
    f.points = {stereo(1, 2.0), left_only(2), stereo(3, 63.4), left_only(4), left_only(5)};
    assert(roundtrip(f, p, why));
    assert(p.features.points.size() == 5 && p.features.stats.stereo == 2);
    assert(has_right(p.features.points[0]) && !has_right(p.features.points[1]));
    assert(has_right(p.features.points[2]) && p.features.points[2].depth == 63.4);
    assert(p.features.points[1].left[2] == 240.9 && p.features.points[1].right[0] == 0);
    for (double x : p.features.points[4].right)
        assert(x == 0);

    // 2. A far scene: every corner is left-only, stereo = 0.
    Features far;
    far.stats.tracked = 40;
    for (uint32_t i = 0; i < 40; ++i)
        far.points.push_back(left_only(100 + i));
    assert(roundtrip(far, p, why) && p.features.points.size() == 40 && p.features.stats.stereo == 0);

    // 3. Packets from a tracker built before the extension are unchanged: all with depth.
    Features old;
    old.stats.tracked = 50;
    old.stats.stereo = 3;
    old.points = {stereo(1, 1.0), stereo(2, 2.0), stereo(3, 3.0)};
    assert(roundtrip(old, p, why) && p.features.points.size() == 3);

    // 4. stats.stereo must equal the number of corners that carry a right observation.
    auto bad = f;
    bad.stats.stereo = 5; // the old meaning "stereo == count" is no longer accepted for mixed packets
    assert(!roundtrip(bad, p, why) && why == "stereo count");
    bad.stats.stereo = 1;
    assert(!roundtrip(bad, p, why) && why == "stereo count");

    // 5. A left-only corner may not carry a stray right observation.
    bad = f;
    bad.points[1].right[2] = 200;
    assert(!roundtrip(bad, p, why) && why == "feature numeric");

    // 6. Negative or non-finite depth is still rejected.
    bad = f;
    bad.points[0].depth = -1;
    assert(!roundtrip(bad, p, why) && why == "feature numeric");
    bad.points[0].depth = std::numeric_limits<double>::infinity();
    assert(!roundtrip(bad, p, why) && why == "feature numeric");
    bad.points[0].depth = std::numeric_limits<double>::quiet_NaN();
    assert(!roundtrip(bad, p, why) && why == "feature numeric");
    bad = f;
    bad.points[1].depth = -1; // no right observation and a negative depth: neither kind of corner
    assert(!roundtrip(bad, p, why) && why == "feature numeric");

    // 7. More corners than the tracker says it tracked is inconsistent.
    bad = f;
    bad.stats.tracked = 4;
    assert(!roundtrip(bad, p, why) && why == "features count/stats");
    bad.stats.tracked = 5; // exactly as many as were sent is fine
    bad.stats.disparity = 3;
    assert(roundtrip(bad, p, why));

    // 8. Capacity: 120 corners in any mix fit one datagram; 121 do not encode.
    Features full;
    full.stats.tracked = 120;
    full.stats.stereo = 60;
    for (uint32_t i = 0; i < 120; ++i)
        full.points.push_back(i % 2 ? left_only(i) : stereo(i, 1.0 + i));
    const auto bytes = encode(header(), full);
    assert(bytes.size() <= max_datagram);
    assert(decode(bytes.data(), bytes.size(), p, why) && p.features.points.size() == 120);
    full.points.push_back(left_only(999));
    bool threw = false;
    try {
        encode(header(), full);
    } catch (const std::exception &) {
        threw = true;
    }
    assert(threw);

    // 9. Duplicate ids are rejected whatever the mix.
    bad = f;
    bad.points[3].id = 1;
    assert(!roundtrip(bad, p, why) && why == "duplicate feature");

    std::cout << "PASS: left-only features: mixed packet, all left-only, old all-stereo packet, "
                 "stereo count, stray right observation, depth range, capacity, duplicates\n";
}
