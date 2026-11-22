// Run-time files (reset counter, measurement CSV) must never stop the bridge. See runfiles.hpp.
#include "navbridge/runfiles.hpp"
#include <cassert>
#include <fstream>
#include <iostream>
#include <sstream>
using namespace navbridge;

static std::string slurp(const std::string &path) {
    std::ifstream in(path, std::ios::binary);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}
static uint32_t stored(const std::string &path) {
    const std::string bytes = slurp(path);
    assert(bytes.size() == 4);
    uint32_t n;
    std::memcpy(&n, bytes.data(), 4);
    return n;
}
static bool have_dev_full() {
    const int fd = open("/dev/full", O_RDWR);
    if (fd < 0)
        return false;
    close(fd);
    return true;
}
int main() {
    char pattern[] = "/tmp/vnav-runfiles-XXXXXX";
    const std::string dir = mkdtemp(pattern);
    const uint64_t s = 1000000000ULL;

    // --- reset counter: normal life, survives a restart ---------------------------------------
    {
        ResetCounter r;
        r.path = dir + "/reset";
        assert(r.load(1 * s) && r.loaded && r.persisted == 0 && r.error.empty());
        uint8_t value = 0;
        assert(r.ensure(value, 1 * s) && r.saved(value));
        value = 1; // an accepted calibration
        assert(!r.saved(value));
        assert(r.ensure(value, 1 * s) && r.persisted == 1 && stored(r.path) == 1 && r.failures == 0);
        ResetCounter restarted;
        restarted.path = r.path;
        assert(restarted.load(2 * s) && restarted.persisted == 1);
    }
    // --- unreadable at start-up: no exception, held, rate-limited retry, no reuse on recovery ---
    {
        ResetCounter r;
        r.path = dir + "/unreadable";
        assert(mkdir(r.path.c_str(), 0700) == 0); // open(O_RDWR) on a directory fails
        assert(!r.load(10 * s) && !r.loaded && !r.error.empty() && r.failures == 1);
        uint8_t value = 0;
        assert(!r.ensure(value, 10 * s + 1) && r.failures == 1);      // inside the retry interval: no attempt
        assert(!r.ensure(value, 11 * s) && r.failures == 2);          // one attempt per second
        value = 2;                                                    // two epochs created meanwhile
        assert(!r.ensure(value, 11 * s + 5) && !r.saved(value) && value == 2);
        assert(rmdir(r.path.c_str()) == 0);
        { std::ofstream f(r.path, std::ios::binary); const uint32_t seven = 7; f.write(reinterpret_cast<const char *>(&seven), 4); }
        assert(!r.ensure(value, 11 * s + 10));                        // still rate limited
        assert(r.ensure(value, 12 * s));                              // stored 7 + 2 created since start
        assert(value == 9 && r.persisted == 9 && stored(r.path) == 9 && r.error.empty() && r.saved(value));
    }
    // --- corrupt file: reported, never trusted ------------------------------------------------
    {
        ResetCounter r;
        r.path = dir + "/corrupt";
        { std::ofstream f(r.path, std::ios::binary); f << "ab"; }
        assert(!r.load(1 * s) && r.error == "corrupt reset file" && !r.loaded);
    }
    // --- write failure (disk full): no exception, old value kept, retried, recovers -----------
    if (have_dev_full()) {
        ResetCounter r;
        r.path = "/dev/full";
        assert(r.load(1 * s) && r.persisted == 0);
        uint8_t value = 1;
        assert(!r.ensure(value, 1 * s) && r.persisted == 0 && r.error == "persist reset" && r.failures == 1);
        assert(!r.saved(value));
        assert(!r.ensure(value, 1 * s + 500000000ULL) && r.failures == 1); // rate limited
        assert(!r.ensure(value, 2 * s) && r.failures == 2);
        r.path = dir + "/recovered";                                   // space is back
        assert(r.ensure(value, 3 * s) && r.persisted == 1 && stored(r.path) == 1 && r.error.empty());
    } else
        std::cout << "note: /dev/full unavailable, disk-full cases skipped\n";

    // --- CSV: header, append, flush, size cap --------------------------------------------------
    const std::string header = "a,b\n";
    {
        const std::string path = dir + "/log.csv";
        {
            CsvLog csv;
            assert(csv.open(path, header, 40, 1 * s) && csv.enabled());
            csv.line("1,2");
            assert(slurp(path) == header);          // buffered until flush
            csv.flush(1 * s);
            assert(slurp(path) == header + "1,2\n" && csv.rotations == 0);
        }
        CsvLog csv;                                 // restart appends, with a new header line
        assert(csv.open(path, header, 40, 2 * s));
        csv.line("3,4");
        csv.flush(2 * s);
        assert(slurp(path) == header + "1,2\n" + header + "3,4\n");
        for (int i = 0; i < 4; ++i)
            csv.line("0123456789");
        csv.flush(3 * s);                           // 60 bytes >= 40: rotate
        assert(csv.rotations == 1 && csv.enabled() && csv.errors == 0);
        assert(slurp(path) == header);
        assert(slurp(path + ".1").size() == 60);
        csv.line("5,6");
        csv.flush(4 * s);
        assert(slurp(path) == header + "5,6\n");
    }
    // --- CSV that cannot be opened: disabled, no exception, retried, recovers ------------------
    {
        const std::string path = dir + "/blocked.csv";
        assert(mkdir(path.c_str(), 0700) == 0);
        CsvLog csv;
        assert(!csv.open(path, header, 0, 1 * s) && !csv.enabled() && csv.errors == 1 && !csv.last_error.empty());
        csv.line("lost");                            // dropped, harmless
        csv.flush(2 * s);                            // inside the 10 s retry interval
        assert(csv.errors == 1);
        assert(rmdir(path.c_str()) == 0);
        csv.flush(5 * s);
        assert(!csv.enabled());
        csv.flush(11 * s);                           // retry: file is usable now
        assert(csv.enabled() && csv.last_error.empty());
        csv.line("7,8");
        csv.flush(12 * s);
        assert(slurp(path) == header + "7,8\n");
    }
    if (have_dev_full()) {                           // CSV on a full disk
        CsvLog csv;
        assert(!csv.open("/dev/full", header, 0, 1 * s) && !csv.enabled() && csv.errors == 1);
        csv.line("x");
        csv.flush(20 * s);
        assert(!csv.enabled() && csv.errors == 2);
    }
    std::cout << "PASS: reset counter held (never fatal) when unreadable/unwritable, rate-limited retry, no counter reuse on "
                 "recovery; CSV append, cap/rotate, disabled and retried when unusable\n";
    return 0;
}
