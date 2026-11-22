#include "navbridge/startup.hpp"
#include <cassert>
#include <fstream>
#include <iostream>
using namespace navbridge;
static void near(double a, double b, double e = 1e-8) { assert(std::abs(a-b) < e); }
static void advance(Header &h) {
    ++h.sequence; h.capture_ns += 50000000; h.sensor_ns += 50000000; h.sent_ns = h.capture_ns + 10000000;
}
static Telemetry ready_fc(uint64_t now) {
    Telemetry fc;
    fc.heartbeat_ns = fc.rc_ns = now;
    fc.rc = 1; fc.armed = false; fc.firmware_ok = true;
    fc.identity.uid2[0] = 42;
    fc.parameters = fc.required_params;
    fc.parameters["VISO_QUAL_MIN"] = 50;
    fc.parameters["VISO_POS_M_NSE"] = .2f;
    fc.parameters["VISO_VEL_M_NSE"] = .1f;
    fc.parameters["VISO_YAW_M_NSE"] = .2f;
    for (uint64_t t : {now-2000000000, now-1000000000, now})
        assert(fc.clock.response(t-10000000, t-2000000000, t));
    assert(fc.base_ready(now));
    return fc;
}
int main() {
    Navigation nav;
    nav.transform.body_from_imu = {{0,1,0,0}};
    nav.transform.imu_in_body = {{.3,-.2,.1}};
    nav.limits.window_s = 1; nav.limits.min_samples = 10; nav.limits.ready_dwell_s = 1;
    Reference indoor;
    indoor.disarmed = indoor.source2 = indoor.origin_ready = indoor.indoor_allowed = true;
    // No GPS reference, AHRS yaw or local-position history exists at bootstrap.
    assert(!indoor.valid && !indoor.gps_ready && !indoor.source1);
    auto denied = indoor;
    denied.origin_ready = false; assert(!nav.request_indoor(denied, 0));
    denied = indoor; denied.source2 = false; assert(!nav.request_indoor(denied, 0));
    denied = indoor; denied.disarmed = false; assert(!nav.request_indoor(denied, 0));
    assert(!nav.request_calibration(indoor));
    assert(nav.request_indoor(indoor, 0));
    Pose p;
    p.state = State::Healthy; p.quality = 90;
    p.p = {{2,3,4}}; p.q = yaw_quat(pi/3);
    Header h;
    h.session = 7; h.sensor_ns = 1000000000; h.capture_ns = 10000000000; h.flags = 15;
    Pose out;
    for (int i=0; i<45; ++i) { advance(h); nav.process(h,p,h.sent_ns,indoor,out); }
    assert(nav.aligned && nav.ready && nav.frame == AlignmentFrame::Indoor && !nav.tracking_gps);
    near(norm(out.p),0); near(yaw(out.q),0); near(norm(out.v),0);
    const Vec start = p.p;
    p.v = rotate(p.q, {{.2,0,0}});
    indoor.disarmed = false;
    for (int i=1; i<=20; ++i) {
        p.p = add(start, scale(p.v,.05*i)); advance(h);
        assert(nav.process(h,p,h.sent_ns,indoor,out));
    }
    near(out.p[0],.2); near(out.p[1],0); near(out.v[0],.2); near(out.v[1],0);
    const Transform frozen = nav.transform;
    indoor.valid = indoor.gps_ready = indoor.source1 = true;
    indoor.source2 = indoor.indoor_allowed = false;
    indoor.q = yaw_quat(2); indoor.p = {{1000,2000,30}};
    p.v = {{0,0,0}}; advance(h);
    assert(nav.process(h,p,h.sent_ns,indoor,out));
    near(norm(sub(frozen.translation,nav.transform.translation)),0);
    near(angle(frozen.nav_from_world,nav.transform.nav_from_world),0);
    assert(nav.frame == AlignmentFrame::Indoor && !nav.tracking_gps);
    ++h.generation; advance(h);
    assert(!nav.process(h,p,h.sent_ns,indoor,out));
    assert(!nav.aligned && !nav.request_indoor(indoor,0)); // still armed

    char directory[] = "/tmp/vnav-origin-test-XXXXXX";
    assert(mkdtemp(directory));
    const std::string path = std::string(directory)+"/origin.bin";
    OriginRecord original;
    original.sysid = 1; original.identity.uid2[0] = 42;
    original.origin = {true,123456789,-987654321,123450};
    original.saved_unix_s = 1700000000;
    auto bytes = encode_origin(original);
    OriginRecord decoded;
    assert(decode_origin(bytes.data(),bytes.size(),decoded));
    assert(decoded.origin == original.origin && decoded.matches(1,original.identity));
    auto other = original.identity; other.uid2[0] = 43;
    assert(!decoded.matches(1,other) && !decoded.matches(2,original.identity));
    for (size_t n=0;n<bytes.size();++n) assert(!decode_origin(bytes.data(),n,decoded));
    bytes[40] ^= 1; assert(!decode_origin(bytes.data(),bytes.size(),decoded));
    bytes = encode_origin(original); bytes.push_back(0);
    assert(!decode_origin(bytes.data(),bytes.size(),decoded));
    auto invalid = original; invalid.origin.latitude = 910000000;
    bool rejected=false;
    try { encode_origin(invalid); } catch (...) { rejected=true; }
    assert(rejected);
    std::string why;
    assert(save_origin(path,original,why));
    assert(load_origin(path,decoded,why) && decoded.origin == original.origin);
    auto replacement = original; replacement.origin.altitude += 100;
    assert(save_origin(path,replacement,why));
    assert(load_origin(path,decoded,why) && decoded.origin == replacement.origin);
    assert(save_origin(path,original,why));
    struct stat info{}; assert(stat(path.c_str(),&info)==0 && (info.st_mode&0777)==0600);
    const uint64_t now = 10000000000;
    auto fc = ready_fc(now);
    Startup startup;
    startup.mode = StartupMode::Indoor; startup.cache_path = path; startup.load_cache();
    std::vector<mavlink_message_t> messages;
    const auto send = [&](const mavlink_message_t &m) { messages.push_back(m); };
    startup.tick(fc,nav,now,send);
    assert(startup.indoor_requested && messages.size()==1);
    assert(!fc.origin.valid()); // sending a request is not confirmation
    mavlink_set_gps_global_origin_t request;
    mavlink_msg_set_gps_global_origin_decode(&messages[0],&request);
    assert(request.target_system==1 && request.latitude==original.origin.latitude &&
           request.longitude==original.origin.longitude && request.altitude==original.origin.altitude);
    startup.tick(fc,nav,now+100000000,send); assert(messages.size()==1);
    mavlink_message_t confirmed;
    mavlink_msg_gps_global_origin_pack(1,1,&confirmed,request.latitude,request.longitude,request.altitude,0);
    fc.consume(confirmed,now+200000000);
    startup.tick(fc,nav,now+200000000,send);
    assert(fc.origin.valid() && startup.origin_status=="confirmed");
    fc.origin = {}; fc.identity = other;
    Startup wrong;
    wrong.mode = StartupMode::Indoor; wrong.cache_path = path; wrong.load_cache();
    messages.clear(); wrong.tick(fc,nav,now+300000000,send);
    assert(messages.empty() && wrong.origin_status=="origin cache belongs to another autopilot");

    // A poor 3D fix or a valid second receiver is not GPS absence.
    auto selecting = ready_fc(now);
    selecting.origin = original.origin;
    Startup automatic;
    automatic.mode = StartupMode::Auto; automatic.no_gps_wait_ns = 1000000000;
    automatic.cache_path = path; automatic.load_cache();
    selecting.receivers[0] = {now,1,3,65535,8.0,.2};
    automatic.tick(selecting,nav,now,send); assert(!automatic.indoor_requested);
    selecting.receivers[0].fix = 2;
    automatic.tick(selecting,nav,now+100000000,send); assert(!automatic.indoor_requested);
    selecting.heartbeat_ns = selecting.rc_ns = now+1200000000;
    automatic.tick(selecting,nav,now+1200000000,send); assert(automatic.indoor_requested);
    selecting.receivers[1] = {now+1200000000,1,3,0,.5,.1};
    automatic.tick(selecting,nav,now+1200000000,send); assert(!automatic.indoor_requested);
    automatic.mode = StartupMode::Indoor;
    automatic.tick(selecting,nav,now+1200000000,send); assert(automatic.indoor_requested);
    automatic.mode = StartupMode::Auto;
    nav.aligned = true; nav.frame = AlignmentFrame::Indoor;
    automatic.tick(selecting,nav,now+1200000000,send); assert(automatic.indoor_requested);
    nav.invalidate("test reset");
    automatic.tick(selecting,nav,now+1200000000,send); assert(automatic.indoor_requested);
    selecting.armed = true;
    automatic.tick(selecting,nav,now+1200000000,send); assert(!automatic.indoor_requested);
    Telemetry receiver_reports;
    mavlink_gps_raw_int_t gps_packet{};
    gps_packet.fix_type = 3; gps_packet.yaw = 65535; gps_packet.h_acc = 8000;
    mavlink_message_t packet;
    mavlink_msg_gps_raw_int_encode(1,1,&packet,&gps_packet);
    receiver_reports.consume(packet,now);
    assert(receiver_reports.any_3d_fix(now) && receiver_reports.gps.received == 0);
    mavlink_gps2_raw_t gps2_packet{};
    gps2_packet.time_usec = 1; gps2_packet.fix_type = 3;
    mavlink_msg_gps2_raw_encode(1,1,&packet,&gps2_packet);
    receiver_reports.consume(packet,now);
    assert(receiver_reports.receivers[1].fix == 3 && receiver_reports.any_3d_fix(now));
    auto adjusted = ready_fc(now);
    adjusted.origin = original.origin;
    Startup datum;
    datum.mode = StartupMode::Indoor; datum.cache_path = path; datum.load_cache();
    nav.aligned = true; nav.frame = AlignmentFrame::Indoor;
    datum.tick(adjusted,nav,now,send);
    adjusted.origin.altitude += 100;
    datum.tick(adjusted,nav,now+100000000,send);
    assert(nav.aligned && nav.frame == AlignmentFrame::Indoor);
    adjusted.origin.latitude += 100;
    datum.tick(adjusted,nav,now+200000000,send);
    assert(!nav.aligned);
    selecting.armed = false; selecting.rc = 0;
    automatic.tick(selecting,nav,now+1200000000,send); assert(!automatic.indoor_requested);
    unlink(path.c_str()); rmdir(directory);
    std::cout << "PASS: indoor bootstrap, local frames, GPS-return lock, armed reset, cached-origin integrity/identity/confirmation, mode selection\n";
}
