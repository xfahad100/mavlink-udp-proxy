#pragma once
#include "posix.hpp"
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <sys/stat.h>

namespace navbridge {
struct GeographicOrigin {
    bool present = false;
    int32_t latitude = 0, longitude = 0, altitude = 0; // degE7, degE7, AMSL mm
    bool valid() const {
        return present && latitude >= -900000000 && latitude <= 900000000 &&
            longitude >= -1800000000 && longitude <= 1800000000 &&
            altitude >= -83000000 && altitude <= 83000000 &&
            (latitude != 0 || longitude != 0 || altitude != 0);
    }
    bool operator==(const GeographicOrigin &b) const {
        return present == b.present && latitude == b.latitude && longitude == b.longitude && altitude == b.altitude;
    }
};
struct VehicleIdentity {
    uint64_t uid = 0;
    std::array<uint8_t, 18> uid2{};
    bool known() const {
        return uid || std::any_of(uid2.begin(), uid2.end(), [](uint8_t x) { return x != 0; });
    }
    bool operator==(const VehicleIdentity &b) const { return uid == b.uid && uid2 == b.uid2; }
};
struct OriginRecord {
    uint8_t sysid = 0;
    VehicleIdentity identity;
    GeographicOrigin origin;
    uint64_t saved_unix_s = 0;
    bool matches(uint8_t system, const VehicleIdentity &vehicle) const {
        return origin.valid() && identity.known() && vehicle.known() && sysid == system && identity == vehicle;
    }
};
inline std::vector<uint8_t> encode_origin(const OriginRecord &r) {
    if (!r.origin.valid() || !r.identity.known() || !r.sysid)
        throw std::runtime_error("cannot cache invalid/unidentified origin");
    Writer w;
    w.u32(0x314f4e56); // VNO1: this is a disk cache, not a VNAV datagram
    w.u8(1); w.u8(r.sysid); w.u16(0);
    w.u64(r.identity.uid);
    for (auto b : r.identity.uid2) w.u8(b);
    w.u32(uint32_t(r.origin.latitude));
    w.u32(uint32_t(r.origin.longitude));
    w.u32(uint32_t(r.origin.altitude));
    w.u64(r.saved_unix_s);
    w.u32(crc32(w.b.data(), w.b.size()));
    return w.b;
}
inline bool decode_origin(const uint8_t *bytes, size_t n, OriginRecord &out) {
    if (n != 58) return false;
    try {
        Reader r(bytes, n);
        if (r.u32() != 0x314f4e56 || r.u8() != 1) return false;
        OriginRecord v;
        v.sysid = r.u8();
        if (r.u16() != 0) return false;
        v.identity.uid = r.u64();
        for (auto &b : v.identity.uid2) b = r.u8();
        const auto signed32 = [&]() {
            const auto u = r.u32();
            return int32_t(u <= INT32_MAX ? int64_t(u) : int64_t(u) - 0x100000000LL);
        };
        v.origin = {true, signed32(), signed32(), signed32()};
        v.saved_unix_s = r.u64();
        if (r.u32() != crc32(bytes, n - 4) || !r.done() || !v.sysid ||
            !v.origin.valid() || !v.identity.known()) return false;
        out = v;
        return true;
    } catch (...) { return false; }
}
inline std::string default_origin_cache_path() {
    char path[PATH_MAX];
    const auto n = readlink("/proc/self/exe", path, sizeof(path) - 1);
    if (n <= 0 || n >= ssize_t(sizeof(path) - 1))
        throw std::runtime_error("cannot locate proxy executable for origin cache");
    const std::string exe(path, size_t(n));
    return exe.substr(0, exe.find_last_of('/')) + "/state/ekf_origin.bin";
}
inline bool load_origin(const std::string &path, OriginRecord &out, std::string &error) {
    int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) { error = errno == ENOENT ? "origin cache not found" : "cannot read origin cache"; return false; }
    uint8_t bytes[59];
    ssize_t n;
    do { n = read(fd, bytes, sizeof(bytes)); } while (n < 0 && errno == EINTR);
    close(fd);
    if (n != 58 || !decode_origin(bytes, size_t(n), out)) {
        error = "origin cache corrupt/invalid"; return false;
    }
    error.clear();
    return true;
}
inline bool save_origin(const std::string &path, const OriginRecord &r, std::string &error) {
    int fd = -1;
    std::string temporary;
    try {
        const auto bytes = encode_origin(r);
        const auto slash = path.find_last_of('/');
        const std::string parent = slash == std::string::npos ? "." : (slash == 0 ? "/" : path.substr(0, slash));
        if (mkdir(parent.c_str(), 0750) && errno != EEXIST)
            throw std::runtime_error("cannot create origin cache directory");
        std::string pattern = path + ".tmp.XXXXXX";
        std::vector<char> name(pattern.begin(), pattern.end()); name.push_back(0);
        fd = mkstemp(name.data());
        if (fd < 0) throw std::runtime_error("cannot create origin cache temporary file");
        temporary = name.data();
        fcntl(fd, F_SETFD, FD_CLOEXEC);
        size_t offset = 0;
        while (offset < bytes.size()) {
            const auto n = write(fd, bytes.data() + offset, bytes.size() - offset);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) throw std::runtime_error("cannot write origin cache");
            offset += size_t(n);
        }
        if (fsync(fd)) throw std::runtime_error("cannot sync origin cache");
        close(fd); fd = -1;
        if (rename(temporary.c_str(), path.c_str())) throw std::runtime_error("cannot commit origin cache");
        temporary.clear();
        int directory = open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        if (directory < 0) throw std::runtime_error("cannot open origin cache directory");
        const int synced = fsync(directory); close(directory);
        if (synced) throw std::runtime_error("cannot sync origin cache directory");
        error.clear(); return true;
    } catch (const std::exception &e) {
        if (fd >= 0) close(fd);
        if (!temporary.empty()) unlink(temporary.c_str());
        error = e.what(); return false;
    }
}
} // namespace navbridge
