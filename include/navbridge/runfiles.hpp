#pragma once
// Files the proxy writes while it runs: the reset counter and the measurement CSV.
//
// None of them may stop the bridge. Before this header a file that could not be opened or
// written threw out of main(): the proxy exited, systemd restarted it, and it died again at
// the next accepted calibration (a crash loop with no ODOMETRY in between). Now:
//
//   * ResetCounter keeps the original rule "a new frame epoch is saved before its first pose
//     can reach the autopilot", but enforces it by HOLDING publication, not by exiting. While
//     the counter cannot be read or saved the process stays up, keep-alive ODOMETRY keeps
//     flowing, the reason is reported, and the file is retried once a second, so it recovers
//     by itself when the file becomes usable.
//   * CsvLog is evidence only. A CSV that cannot be opened or written is counted and retried;
//     navigation is not affected. It is also capped: at max_bytes the file is renamed to
//     "<path>.1" (replacing the previous one) and a new file is started.
#include "posix.hpp"
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <sys/stat.h>

namespace navbridge {
// Read (value < 0) or write the 4-byte reset counter. Throws on any failure.
inline uint8_t reset_file(const std::string &path, int value = -1) {
    int fd = open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd < 0)
        throw std::runtime_error("reset file " + path);
    uint32_t n = 0;
    ssize_t got = read(fd, &n, sizeof(n));
    if (got != 0 && got != sizeof(n)) {
        close(fd);
        throw std::runtime_error("corrupt reset file");
    }
    if (value < 0) {
        close(fd);
        return uint8_t(n);
    }
    n = uint32_t(value);
    if (lseek(fd, 0, SEEK_SET) < 0 || write(fd, &n, sizeof(n)) != sizeof(n) || fsync(fd)) {
        close(fd);
        throw std::runtime_error("persist reset");
    }
    close(fd);
    return uint8_t(n);
}

struct ResetCounter {
    std::string path, error; // error is empty while the file is usable
    bool loaded = false;     // the stored counter has been read at least once
    uint8_t persisted = 0;   // the value known to be on disk
    uint64_t failures = 0, next_attempt_ns = 0, retry_ns = 1000000000ULL;

    bool load(uint64_t now) {
        try {
            persisted = reset_file(path);
            loaded = true;
            error.clear();
            return true;
        } catch (const std::exception &e) {
            error = e.what();
            ++failures;
            next_attempt_ns = now + retry_ns;
            return false;
        }
    }
    // True when `value` is on disk. After a failure it retries at most every retry_ns.
    // If the stored counter could not be read at start-up, `value` only counts the epochs
    // created since then; once the file is readable they are added to the stored counter,
    // so a value the autopilot has already seen is not handed out again.
    bool ensure(uint8_t &value, uint64_t now) {
        if (!loaded) {
            if (now < next_attempt_ns)
                return false;
            const uint8_t created_since_start = value;
            if (!load(now))
                return false;
            value = uint8_t(persisted + created_since_start);
        }
        if (value == persisted)
            return true;
        if (now < next_attempt_ns)
            return false;
        try {
            reset_file(path, value);
            persisted = value;
            error.clear();
            return true;
        } catch (const std::exception &e) {
            error = e.what();
            ++failures;
            next_attempt_ns = now + retry_ns;
            return false;
        }
    }
    bool saved(uint8_t value) const { return loaded && value == persisted; }
};

class CsvLog {
    std::string path_, header_, buffer_;
    int fd_ = -1;
    uint64_t size_ = 0, max_bytes_ = 0, next_attempt_ns_ = 0;

    void fail(const char *what, uint64_t now) {
        last_error = std::string(what) + ": " + std::strerror(errno);
        ++errors;
        if (fd_ >= 0)
            close(fd_);
        fd_ = -1;
        buffer_.clear();
        next_attempt_ns_ = now + retry_ns;
    }
    bool write_all(const std::string &data) {
        size_t offset = 0;
        while (offset < data.size()) {
            const ssize_t n = write(fd_, data.data() + offset, data.size() - offset);
            if (n < 0 && errno == EINTR)
                continue;
            if (n <= 0)
                return false;
            offset += size_t(n);
        }
        size_ += data.size();
        return true;
    }
    bool open_file(uint64_t now) {
        fd_ = ::open(path_.c_str(), O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0644);
        if (fd_ < 0) {
            fail("cannot open", now);
            return false;
        }
        struct stat st {};
        size_ = fstat(fd_, &st) == 0 && st.st_size > 0 ? uint64_t(st.st_size) : 0;
        if (!write_all(header_)) {
            fail("cannot write", now);
            return false;
        }
        last_error.clear();
        return true;
    }

  public:
    uint64_t errors = 0, rotations = 0, retry_ns = 10000000000ULL;
    std::string last_error;
    ~CsvLog() {
        if (fd_ >= 0) {
            if (!buffer_.empty())
                write_all(buffer_);
            close(fd_);
        }
    }
    bool enabled() const { return fd_ >= 0; }
    bool open(const std::string &path, const std::string &header, uint64_t max_bytes, uint64_t now) {
        path_ = path;
        header_ = header;
        max_bytes_ = max_bytes;
        return open_file(now);
    }
    // Buffered in memory; reaches the file in flush(). Dropped while the file is unusable.
    void line(const std::string &text) {
        if (fd_ < 0)
            return;
        buffer_ += text;
        buffer_ += '\n';
    }
    // Call about once a second: writes the buffer, rotates at the size cap, retries a failed file.
    void flush(uint64_t now) {
        if (fd_ < 0) {
            if (path_.empty() || now < next_attempt_ns_)
                return;
            if (!open_file(now))
                return;
        }
        if (!buffer_.empty()) {
            if (!write_all(buffer_)) {
                fail("cannot write", now);
                return;
            }
            buffer_.clear();
        }
        if (max_bytes_ && size_ >= max_bytes_) {
            close(fd_);
            fd_ = -1;
            if (rename(path_.c_str(), (path_ + ".1").c_str())) {
                fail("cannot rotate", now);
                return;
            }
            ++rotations;
            open_file(now);
        }
    }
};
} // namespace navbridge
