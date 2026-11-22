#pragma once
#include "math.hpp"
#include <fstream>
#include <map>
#include <set>
#include <sstream>

namespace navbridge {
// Strict key=value input: duplicates, unknown keys and non-finite numbers fail.
class Config {
    std::map<std::string, std::string> values;
    std::set<std::string> used;
    static std::string trim(std::string s) {
        auto b = s.find_first_not_of(" \t\r\n");
        if (b == std::string::npos)
            return "";
        return s.substr(b, s.find_last_not_of(" \t\r\n") - b + 1);
    }

  public:
    explicit Config(const std::string &path) {
        std::ifstream f(path);
        if (!f)
            throw std::runtime_error("cannot read config " + path);
        std::string s;
        while (std::getline(f, s)) {
            s = trim(s.substr(0, s.find('#')));
            if (s.empty())
                continue;
            auto p = s.find('=');
            if (p == std::string::npos)
                throw std::runtime_error("expected key=value");
            auto k = trim(s.substr(0, p)), v = trim(s.substr(p + 1));
            if (k.empty() || v.empty() || !values.emplace(k, v).second)
                throw std::runtime_error("empty/duplicate config key " + k);
        }
    }
    std::string text(const std::string &k, const std::string &fallback) {
        used.insert(k);
        auto i = values.find(k);
        return i == values.end() ? fallback : i->second;
    }
    double number(const std::string &k, double fallback, double lo, double hi) {
        const auto s = text(k, "");
        if (s.empty())
            return fallback;
        size_t p = 0;
        double v = std::stod(s, &p);
        if (p != s.size() || !std::isfinite(v) || v < lo || v > hi)
            throw std::runtime_error("invalid config number " + k);
        return v;
    }
    bool boolean(const std::string &k, bool fallback = false) {
        auto s = text(k, fallback ? "true" : "false");
        if (s == "true")
            return true;
        if (s == "false")
            return false;
        throw std::runtime_error("invalid config boolean " + k);
    }
    template <size_t N>
    std::array<double, N> array(const std::string &k, std::array<double, N> fallback) {
        auto s = text(k, "");
        if (s.empty())
            return fallback;
        for (char &c : s)
            if (c == ',')
                c = ' ';
        std::istringstream in(s);
        std::array<double, N> v;
        for (double &x : v)
            if (!(in >> x) || !std::isfinite(x))
                throw std::runtime_error("invalid config vector " + k);
        std::string extra;
        if (in >> extra)
            throw std::runtime_error("extra config vector element " + k);
        return v;
    }
    void finish() const {
        for (auto &kv : values)
            if (!used.count(kv.first))
                throw std::runtime_error("unknown config key " + kv.first);
    }
};
} // namespace navbridge
