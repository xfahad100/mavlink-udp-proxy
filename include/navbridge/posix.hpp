#pragma once
#include "wire.hpp"
#include <cerrno>
#include <chrono>
#include <fcntl.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace navbridge {
inline uint64_t monotonic_ns() {
    return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count());
}
inline uint64_t new_session() {
    uint64_t n = 0;
    if (getrandom(&n, sizeof(n), 0) != sizeof(n) || !n)
        throw std::runtime_error("getrandom session");
    return n;
}
inline sockaddr_un unix_addr(const std::string &path) {
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    if (path.size() >= sizeof(a.sun_path))
        throw std::runtime_error("socket path too long");
    std::memcpy(a.sun_path, path.c_str(), path.size() + 1);
    return a;
}
inline int bind_unix(const std::string &path) {
    int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0)
        throw std::runtime_error("socket");
    auto a = unix_addr(path);
    // Startup ownership is guaranteed by a single systemd unit/runtime directory.
    unlink(path.c_str());
    if (bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) < 0) {
        close(fd);
        throw std::runtime_error("bind " + path);
    }
    return fd;
}
inline bool send_packet(int fd, const sockaddr_un &a, const std::vector<uint8_t> &b) {
    return sendto(fd, b.data(), b.size(), MSG_DONTWAIT, reinterpret_cast<const sockaddr *>(&a),
                  sizeof(a)) == ssize_t(b.size());
}
inline ssize_t receive_packet(int fd, uint8_t *b, size_t capacity) {
    return recv(fd, b, capacity, MSG_DONTWAIT | MSG_TRUNC);
}
} // namespace navbridge
