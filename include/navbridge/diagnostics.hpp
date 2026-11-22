#pragma once
#include "startup.hpp"
#include <sstream>

namespace navbridge {
inline std::string json_text(const std::string &text) {
    std::ostringstream out;
    out << '"';
    const char *hex = "0123456789abcdef";
    for (unsigned char c : text) {
        if (c == '"' || c == '\\') out << '\\' << char(c);
        else if (c < 32) out << "\\u00" << hex[c >> 4] << hex[c & 15];
        else out << char(c);
    }
    out << '"';
    return out.str();
}

// Bounded, persistent local evidence. No fsync is added to the flight loop;
// logging errors are reported separately and do not stop navigation.
class Diagnostics {
    int fd = -1;
    std::string path;
    Header input_header{};
    Pose input_pose{};
    bool have_input = false;
    uint64_t previous_rx = 0, previous_tx = 0, previous_status = 0;
    uint64_t last_publication = 0;
    std::map<std::string, uint64_t> reject_counts;
    std::string first_rejection, last_rejection;
    void open_file() {
        fd = open(path.c_str(), O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK, 0600);
        if (fd < 0) ++errors;
    }
    void write_line(const std::string &line) {
        if (fd < 0) return;
        struct stat st{};
        if (fstat(fd, &st) || !S_ISREG(st.st_mode)) { ++errors; close(fd); fd = -1; return; }
        if (st.st_size >= 8 * 1024 * 1024) {
            close(fd); fd = -1;
            if (rename(path.c_str(), (path + ".1").c_str())) { ++errors; return; }
            open_file();
            if (fd < 0) return;
        }
        const auto data = line + '\n';
        size_t offset = 0;
        while (offset < data.size()) {
            const auto n = write(fd, data.data() + offset, data.size() - offset);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) { ++errors; close(fd); fd = -1; return; }
            offset += size_t(n);
        }
    }
  public:
    uint64_t errors = 0;
    ~Diagnostics() { if (fd >= 0) close(fd); }
    bool enabled() const { return fd >= 0; }
    void start(const std::string &file) {
        path = file;
        const auto slash = path.find_last_of('/');
        if (slash != std::string::npos && slash > 0 &&
            mkdir(path.substr(0, slash).c_str(), 0750) && errno != EEXIST) { ++errors; return; }
        open_file();
        write_line("{\"event\":\"start\",\"wire_version\":2,\"host_ns\":" +
                   std::to_string(monotonic_ns()) + ",\"pid\":" + std::to_string(getpid()) + "}");
    }
    void input(const Header &h, const Pose &p) { input_header = h; input_pose = p; have_input = true; }
    void reject(const std::string &stage, const std::string &reason) {
        ++reject_counts[stage];
        if (first_rejection.empty()) first_rejection = reason;
        last_rejection = reason;
    }
    void published(uint64_t now) { last_publication = now; first_rejection.clear(); }
    void finish(const std::string &reason) {
        write_line("{\"event\":\"exit\",\"host_ns\":" + std::to_string(monotonic_ns()) +
                   ",\"reason\":" + json_text(reason) + "}");
    }
    void status(uint64_t now, uint64_t rx, uint64_t tx, const Telemetry &fc,
                const Navigation &nav, const Startup &startup, uint64_t uart_errors) {
        const double dt = previous_status ? (now - previous_status) * 1e-9 : 1;
        std::string params;
        fc.params_ok(&params);
        std::ostringstream out;
        out.precision(15);
        out << "{\"event\":\"status\",\"host_ns\":" << now
            << ",\"fc_boot_s\":" << (fc.clock.ready(now) ? (int64_t(now) - fc.clock.offset_ns) * 1e-9 : -1)
            << ",\"rx_total\":" << rx << ",\"tx_total\":" << tx
            << ",\"rx_hz\":" << (rx - previous_rx) / dt << ",\"tx_hz\":" << (tx - previous_tx) / dt
            << ",\"last_tx_age_s\":" << (last_publication ? (now - last_publication) * 1e-9 : -1)
            << ",\"armed\":" << fc.armed << ",\"rc\":" << fc.rc
            << ",\"frame\":" << json_text(frame_name(nav.frame)) << ",\"aligned\":" << nav.aligned
            << ",\"ready\":" << nav.ready << ",\"reason\":" << json_text(nav.reason)
            << ",\"first_rejection\":" << json_text(first_rejection)
            << ",\"last_rejection\":" << json_text(last_rejection)
            << ",\"last_alignment_loss\":" << json_text(nav.last_alignment_loss)
            << ",\"alignment_losses\":" << nav.alignment_losses << ",\"mav_reset\":" << int(nav.mav_reset)
            << ",\"heartbeat_ok\":" << fc.live(now) << ",\"timesync_ok\":" << fc.clock.ready(now)
            << ",\"params_error\":" << json_text(params) << ",\"gps_ok\":" << fc.gps_healthy(now)
            << ",\"origin\":" << fc.origin.valid() << ",\"origin_status\":" << json_text(startup.origin_status)
            << ",\"uart_errors\":" << uart_errors << ",\"diagnostic_errors\":" << errors;
        if (have_input) {
            out << ",\"vins_session\":" << input_header.session << ",\"vins_generation\":" << input_header.generation
                << ",\"vins_resets\":" << input_header.resets << ",\"vins_sequence\":" << input_header.sequence
                << ",\"vins_state\":" << int(input_pose.state) << ",\"vins_quality\":" << int(input_pose.quality)
                << ",\"vins_flags\":" << input_header.flags << ",\"vins_faults\":" << input_pose.faults
                << ",\"input_age_s\":" << (int64_t(now) - int64_t(input_header.capture_ns)) * 1e-9;
        }
        out << ",\"reject_counts\":{";
        bool first = true;
        for (const auto &count : reject_counts) { out << (first ? "" : ",") << json_text(count.first) << ':' << count.second; first = false; }
        out << "}}";
        write_line(out.str());
        previous_status = now; previous_rx = rx; previous_tx = tx;
    }
};
} // namespace navbridge
