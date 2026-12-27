#pragma once
// Shared helpers for the test suite.

#include <cstdint>
#include <vector>

#include "te/mavlink/mavlink.hpp"

namespace testutil {

/// Sanitizer builds run 5-20x slower; scale the heavy stress loops down.
#ifdef TE_TEST_SANITIZED
constexpr int kScale = 10;
#else
constexpr int kScale = 1;
#endif

/// Small deterministic PRNG (xorshift64*), so failures are reproducible.
struct Rng {
    std::uint64_t s;
    explicit Rng(std::uint64_t seed = 0x9E3779B97F4A7C15ull) : s(seed) {}
    std::uint64_t next() {
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        return s * 0x2545F4914F6CDD1Dull;
    }
    std::uint32_t below(std::uint32_t n) { return static_cast<std::uint32_t>(next() % n); }
};

/// Collects parsed frames into owning copies.
struct Collector {
    std::vector<te::mavlink::Frame> frames;
    void operator()(const te::mavlink::FrameView& v) {
        te::mavlink::Frame f{};
        v.copy_to(f);
        frames.push_back(f);
    }
};

template <typename M>
inline std::vector<std::uint8_t> pack(const M& m, std::uint8_t sysid = 1, std::uint8_t compid = 1, std::uint8_t seq = 0) {
    std::uint8_t buf[te::mavlink::kMaxFrameLen];
    const std::size_t n = te::mavlink::encode(m, sysid, compid, seq, buf);
    return std::vector<std::uint8_t>(buf, buf + n);
}

inline void append(std::vector<std::uint8_t>& dst, const std::vector<std::uint8_t>& src) {
    dst.insert(dst.end(), src.begin(), src.end());
}

/// A varied but deterministic telemetry frame; `i` is recoverable from the payload.
inline std::vector<std::uint8_t> sample_frame(std::uint32_t i, std::uint8_t sysid = 1) {
    using namespace te::mavlink;
    const std::uint8_t seq = static_cast<std::uint8_t>(i);
    switch (i % 5) {
        case 0: {
            Attitude m;
            m.time_boot_ms = i;
            m.roll = 0.01f * static_cast<float>(i % 100);
            m.pitch = -0.02f;
            m.yaw = 1.5f;
            return pack(m, sysid, 1, seq);
        }
        case 1: {
            GlobalPositionInt m;
            m.time_boot_ms = i;
            m.lat = 175110000 + static_cast<std::int32_t>(i);
            m.lon = 782752000;
            m.alt = 545000;
            m.relative_alt = 10000;
            m.hdg = 9000;
            return pack(m, sysid, 1, seq);
        }
        case 2: {
            VfrHud m;
            m.airspeed = 8.0f;
            m.groundspeed = 7.5f;
            m.heading = static_cast<std::int16_t>(i % 360);
            m.throttle = 40;
            m.alt = 555.0f;
            return pack(m, sysid, 1, seq);
        }
        case 3: {
            SystemTime m;
            m.time_unix_usec = 1798329600000000ull + i;
            m.time_boot_ms = i;
            return pack(m, sysid, 1, seq);
        }
        default: {
            Statustext m;
            m.severity = 6;
            m.set_text("Reached command #" + std::to_string(i));
            return pack(m, sysid, 1, seq);
        }
    }
}

}  // namespace testutil
