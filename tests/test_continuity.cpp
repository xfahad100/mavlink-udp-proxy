#include "navbridge/navigation.hpp"
#include "navbridge/publication.hpp"
#include "navbridge/diagnostics.hpp"
#include <cassert>
#include <iostream>
using namespace navbridge;
static void advance(Header &h) {
    ++h.sequence; h.capture_ns += 50000000; h.sensor_ns += 50000000;
    h.sent_ns = h.capture_ns + 10000000;
}
int main() {
    Navigation nav;
    nav.mav_reset = 5;
    for (int i=0; i<157; ++i) nav.invalidate("repeated invalid input");
    assert(nav.mav_reset == 5 && nav.alignment_losses == 0);
    nav.transform.body_from_imu = {{0,1,0,0}};
    nav.limits.window_s = 1; nav.limits.min_samples = 10; nav.limits.ready_dwell_s = 1;
    Reference reference;
    reference.valid = reference.disarmed = reference.source1 = reference.gps_ready = true;
    Pose p, out;
    p.state = State::Healthy; p.quality = 60;
    Header h;
    h.session = 123; h.flags = 15; h.sensor_ns = h.capture_ns = 10000000000;
    assert(nav.request_calibration(reference) && nav.mav_reset == 5);
    for (int i=0; i<50; ++i) { advance(h); nav.process(h,p,h.sent_ns,reference,out); }
    assert(nav.aligned && nav.ready && nav.mav_reset == 6);
    assert(nav.alignment_losses == 0);
    const Transform frozen = nav.transform;
    // Ten minutes of armed Source 2 with no independent GPS/EKF reference.
    reference = Reference{};
    reference.source2 = true;
    for (int i=1; i<=12000; ++i) {
        const double t = i * .05;
        p.p = {{.5*std::sin(.2*t), .5*(std::cos(.2*t)-1), .1*std::sin(.05*t)}};
        p.v = {{.1*std::cos(.2*t), -.1*std::sin(.2*t), .005*std::cos(.05*t)}};
        p.q = yaw_quat(.2*std::sin(.1*t));
        advance(h);
        assert(nav.process(h,p,h.sent_ns,reference,out));
        assert(nav.mav_reset == 6 && !nav.tracking_gps);
        assert(norm(sub(frozen.translation,nav.transform.translation)) < 1e-12);
        assert(angle(frozen.nav_from_world,nav.transform.nav_from_world) < 1e-7);
    }
    // Health failures remain rejected. A short health interruption does not
    // invent a new coordinate frame; recovery still observes the existing dwell.
    p.state = State::Degraded; p.quality = 0; advance(h);
    assert(!nav.process(h,p,h.sent_ns,reference,out) && nav.aligned && nav.mav_reset == 6);
    p.state = State::Healthy; p.quality = 60; p.v = {{0,0,0}};
    for (int i=0; i<30; ++i) { advance(h); nav.process(h,p,h.sent_ns,reference,out); }
    assert(nav.ready && nav.mav_reset == 6);
    // An actual VINS epoch change revokes alignment while armed. Repeated bad
    // packets cannot advance the output reset counter or erase the first cause.
    ++h.generation; ++h.resets; advance(h);
    assert(!nav.process(h,p,h.sent_ns,reference,out));
    assert(!nav.aligned && nav.alignment_losses == 1);
    const auto loss = nav.last_alignment_loss;
    assert(loss == "estimator generation changed; reinitialization required");
    p.v = {{40,0,0}};
    for (int i=0; i<157; ++i) { advance(h); assert(!nav.process(h,p,h.sent_ns,reference,out)); }
    assert(nav.mav_reset == 6 && nav.alignment_losses == 1 && nav.last_alignment_loss == loss);
    assert(!nav.request_calibration(reference));
    reference.valid = reference.disarmed = reference.source1 = reference.gps_ready = true;
    p = Pose{}; p.state = State::Healthy; p.quality = 60;
    assert(nav.request_calibration(reference) && nav.mav_reset == 6);
    for (int i=0; i<50; ++i) { advance(h); nav.process(h,p,h.sent_ns,reference,out); }
    assert(nav.aligned && nav.ready && nav.mav_reset == 7);
    Telemetry fc;
    const uint64_t now = h.sent_ns;
    fc.heartbeat_ns = fc.rc_ns = now; fc.rc = 1; fc.armed = true; fc.firmware_ok = true;
    fc.parameters = fc.required_params;
    fc.parameters["VISO_QUAL_MIN"] = 50;
    fc.parameters["VISO_POS_M_NSE"] = .2; fc.parameters["VISO_VEL_M_NSE"] = .1;
    fc.parameters["VISO_YAW_M_NSE"] = .2;
    for (uint64_t t : {now-2000000000, now-1000000000, now})
        assert(fc.clock.response(t-10000000,t-2000000000,t));
    assert(publication_blocker(fc,now,false,60,true,true,true).empty());
    assert(!fc.gps_healthy(now)); // Missing GPS is not a Source 2 publication gate.
    assert(publication_blocker(fc,now,false,49,true,true,true) == "quality below VISO_QUAL_MIN");
    fc.rc_ns = now-700000000;
    assert(publication_blocker(fc,now,false,60,true,true,true) == "RC7 telemetry unavailable/stale");
    fc.rc_ns = now; fc.parameters["VISO_TYPE"] = 0;
    assert(publication_blocker(fc,now,false,60,true,true,true) == "autopilot parameter verification failed");
    assert(json_text("a\"b\nc\\d") == "\"a\\\"b\\u000ac\\\\d\"");
    char directory[] = "/tmp/vnav-diag-test-XXXXXX";
    assert(mkdtemp(directory));
    const std::string logfile = std::string(directory)+"/events.jsonl";
    Diagnostics diagnostics;
    diagnostics.start(logfile);
    assert(diagnostics.enabled() && diagnostics.errors == 0);
    int fd = open(logfile.c_str(),O_WRONLY | O_CLOEXEC);
    assert(fd >= 0 && !ftruncate(fd,8*1024*1024)); close(fd);
    Startup startup;
    diagnostics.input(h,p);
    diagnostics.reject("navigation","a quoted \"failure\"\nwith newline");
    diagnostics.status(now,12000,11900,fc,nav,startup,0);
    struct stat info{};
    assert(!stat((logfile+".1").c_str(),&info) && info.st_size==8*1024*1024);
    assert(!stat(logfile.c_str(),&info) && info.st_size<8192 && (info.st_mode&0777)==0600);
    assert(diagnostics.errors==0);
    diagnostics.finish("test done");
    unlink(logfile.c_str()); unlink((logfile+".1").c_str()); rmdir(directory);
    std::cout << "PASS: ten-minute armed Source 2, GPS independence, output reset semantics, latched loss cause, explicit publication gates\n";
}
