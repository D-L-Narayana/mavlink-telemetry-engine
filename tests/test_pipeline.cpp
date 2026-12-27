#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "doctest.h"
#include "te/mavlink/mavlink.hpp"
#include "te/pipeline.hpp"
#include "te/tlog.hpp"
#include "test_util.hpp"

using namespace te;
using namespace te::mavlink;

namespace {

/// A frame whose payload carries its own index, so ordering and loss can be verified downstream.
std::vector<std::uint8_t> indexed_frame(std::uint32_t i) {
    SystemTime m;
    m.time_unix_usec = 1000000ull + i;
    m.time_boot_ms = i;
    return testutil::pack(m, 1, 1, static_cast<std::uint8_t>(i));
}

/// Pushes without loss: waits for space instead of dropping.
void push_lossless(Pipeline& p, const std::uint8_t* data, std::size_t n) {
    while (n != 0) {
        Chunk* c = p.begin_chunk();
        if (c == nullptr) {
            std::this_thread::yield();
            continue;
        }
        const std::size_t take = n < Chunk::kCapacity ? n : Chunk::kCapacity;
        std::memcpy(c->data, data, take);
        p.commit_chunk(take);
        data += take;
        n -= take;
    }
}

std::string temp_path(const char* name) {
#ifdef _WIN32
    const char* dir = std::getenv("TEMP");
    return std::string(dir ? dir : ".") + "\\" + name;
#else
    return std::string("/tmp/") + name;
#endif
}

}  // namespace

TEST_CASE("pipeline (threaded): every frame is delivered exactly once and in order") {
    const std::uint32_t n = 200000u / static_cast<std::uint32_t>(testutil::kScale);
    PipelineConfig cfg;
    cfg.chunk_ring_capacity = 64;   // small rings on purpose: forces wrap-around and back-pressure
    cfg.frame_ring_capacity = 256;
    Pipeline pipe(cfg);
    std::vector<std::uint32_t> seen;
    seen.reserve(n);
    pipe.subscribe([&seen](const Frame& f) {
        SystemTime m;
        if (decode(f, m)) seen.push_back(m.time_boot_ms);
    });
    pipe.start();

    testutil::Rng rng(5);
    std::vector<std::uint8_t> batch;
    std::uint32_t i = 0;
    while (i < n) {
        batch.clear();
        const std::uint32_t frames_in_batch = 1 + rng.below(40);  // chunks start and end mid-frame
        for (std::uint32_t k = 0; k < frames_in_batch && i < n; ++k, ++i) testutil::append(batch, indexed_frame(i));
        std::size_t pos = 0;
        while (pos < batch.size()) {
            const std::size_t take = std::min<std::size_t>(1 + rng.below(900), batch.size() - pos);
            push_lossless(pipe, batch.data() + pos, take);
            pos += take;
        }
    }
    pipe.stop();

    REQUIRE(seen.size() == n);
    bool ordered = true;
    for (std::uint32_t k = 0; k < n; ++k) ordered = ordered && (seen[k] == k);
    CHECK(ordered);
    const PipelineStats s = pipe.stats();
    CHECK(s.frames_parsed == n);
    CHECK(s.frames_dispatched == n);
    CHECK(s.crc_errors == 0);
    CHECK(s.chunks_dropped == 0);
    CHECK(s.chunk_queue_depth == 0);
    CHECK(s.frame_queue_depth == 0);
    CHECK(pipe.latency().count() == n);
    CHECK(pipe.latency().percentile(0.5) > 0);
}

TEST_CASE("pipeline (inline): frames are dispatched synchronously inside push()") {
    PipelineConfig cfg;
    cfg.threaded = false;
    Pipeline pipe(cfg);
    int calls = 0;
    pipe.subscribe([&calls](const Frame&) { ++calls; });
    CHECK_FALSE(pipe.push(nullptr, 0));  // not started yet
    pipe.start();
    const auto bytes = indexed_frame(1);
    CHECK(pipe.push(bytes.data(), bytes.size() - 4));
    CHECK(calls == 0);  // frame incomplete
    CHECK(pipe.push(bytes.data() + bytes.size() - 4, 4));
    CHECK(calls == 1);  // delivered before push() returned
    CHECK(pipe.stats().frames_dispatched == 1);
    pipe.stop();
}

TEST_CASE("pipeline: lossy push() drops at ingress under back-pressure and accounts for every byte") {
    PipelineConfig cfg;
    cfg.chunk_ring_capacity = 8;
    cfg.frame_ring_capacity = 8;
    Pipeline pipe(cfg);
    std::atomic<std::uint64_t> handled{0};
    pipe.subscribe([&handled](const Frame&) {
        std::this_thread::sleep_for(std::chrono::microseconds(200));  // a deliberately slow consumer
        handled.fetch_add(1);
    });
    pipe.start();
    std::uint64_t offered_bytes = 0;
    std::uint64_t offered_frames = 0;
    std::uint64_t rejected = 0;
    for (std::uint32_t i = 0; i < 3000; ++i) {
        const auto bytes = indexed_frame(i);
        offered_bytes += bytes.size();
        ++offered_frames;
        if (!pipe.push(bytes.data(), bytes.size())) ++rejected;
    }
    pipe.stop();
    const PipelineStats s = pipe.stats();
    CHECK(rejected > 0);                              // the producer outran the consumer
    CHECK(s.chunks_dropped == rejected);
    CHECK(s.bytes_in + s.bytes_dropped == offered_bytes);  // nothing is lost silently
    CHECK(s.frames_parsed == offered_frames - rejected);   // whole frames were dropped, none corrupted
    CHECK(s.frames_dispatched == s.frames_parsed);         // stop() drained what was accepted
    CHECK(handled.load() == s.frames_dispatched);
    CHECK(s.crc_errors == 0);
}

TEST_CASE("pipeline: vehicle registry assembles state from separate messages") {
    PipelineConfig cfg;
    cfg.threaded = false;
    Pipeline pipe(cfg);
    pipe.start();
    std::uint8_t seq = 0;
    const auto feed = [&](const std::vector<std::uint8_t>& b) { pipe.push(b.data(), b.size()); };

    GlobalPositionInt pos;
    pos.lat = 175110000;
    pos.lon = 782752000;
    pos.alt = 555000;
    pos.relative_alt = 10000;
    pos.vx = 300;
    pos.hdg = 4500;
    feed(testutil::pack(pos, 9, 1, seq++));
    CHECK(pipe.vehicles().count() == 0);  // telemetry before the first heartbeat does not create a vehicle

    Heartbeat gcs;
    gcs.type = static_cast<std::uint8_t>(MAV_TYPE_GCS);
    gcs.autopilot = static_cast<std::uint8_t>(MAV_AUTOPILOT_INVALID);
    feed(testutil::pack(gcs, 255, 190, 0));
    CHECK(pipe.vehicles().count() == 0);  // ground stations are not vehicles

    Heartbeat hb;
    hb.type = static_cast<std::uint8_t>(MAV_TYPE_QUADROTOR);
    hb.autopilot = static_cast<std::uint8_t>(MAV_AUTOPILOT_ARDUPILOTMEGA);
    hb.base_mode = static_cast<std::uint8_t>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | MAV_MODE_FLAG_SAFETY_ARMED);
    hb.custom_mode = 4;
    feed(testutil::pack(hb, 9, 1, seq++));
    REQUIRE(pipe.vehicles().count() == 1);
    CHECK(pipe.vehicles().index_of(9) == 0);
    CHECK(pipe.vehicles().index_of(1) == -1);

    // Before its first fix an autopilot reports latitude = longitude = 0: altitude is taken, but
    // that is not a position (seen with ArduPilot SITL during EKF start-up).
    GlobalPositionInt no_fix;
    no_fix.relative_alt = 250;
    feed(testutil::pack(no_fix, 9, 1, seq++));
    {
        const VehicleState early = pipe.vehicles().snapshot(0);
        CHECK_FALSE(early.has(VehicleState::kPosition));
        CHECK(early.alt_rel_m == doctest::Approx(0.25));
    }

    feed(testutil::pack(pos, 9, 1, seq++));
    Attitude att;
    att.roll = 0.1f;
    att.pitch = -0.2f;
    att.yaw = 0.78f;
    feed(testutil::pack(att, 9, 1, seq++));
    SysStatus sys;
    sys.voltage_battery = 22800;
    sys.current_battery = 1550;
    sys.battery_remaining = 76;
    feed(testutil::pack(sys, 9, 1, seq++));
    seq += 3;  // simulate three frames lost on the radio link
    GpsRawInt gps;
    gps.fix_type = 3;
    gps.satellites_visible = 15;
    gps.eph = 70;
    feed(testutil::pack(gps, 9, 1, seq++));

    const VehicleState v = pipe.vehicles().snapshot(0);
    CHECK(v.sysid == 9);
    CHECK(v.armed);
    CHECK(v.custom_mode == 4u);
    CHECK(std::string(flight_mode_name(v.autopilot, v.mav_type, v.custom_mode)) == "GUIDED");
    CHECK(v.lat_deg == doctest::Approx(17.511));
    CHECK(v.lon_deg == doctest::Approx(78.2752));
    CHECK(v.alt_rel_m == doctest::Approx(10.0));
    CHECK(v.vel_n == doctest::Approx(3.0));
    CHECK(v.heading_deg == doctest::Approx(45.0));
    CHECK(v.pitch == doctest::Approx(-0.2));
    CHECK(v.battery_voltage == doctest::Approx(22.8));
    CHECK(v.battery_current == doctest::Approx(15.5));
    CHECK(v.battery_remaining == 76);
    CHECK(v.satellites == 15);
    CHECK(v.hdop == doctest::Approx(0.7));
    CHECK(v.has(VehicleState::kPosition));
    CHECK(v.has(VehicleState::kAttitude));
    CHECK_FALSE(v.has(VehicleState::kHome));
    CHECK(v.msg_count == 6);   // heartbeat, two positions, attitude, sys_status, gps (the first position predates the vehicle)
    CHECK(v.lost_count == 3);  // detected from the sequence gap
    CHECK(v.loss_pct() == doctest::Approx(100.0 * 3.0 / 9.0));

    MsgStats::Row rows[16];
    const std::size_t n = pipe.msg_stats().snapshot(rows, 16);
    std::uint64_t position_count = 0;
    for (std::size_t i = 0; i < n; ++i) {
        if (rows[i].sysid == 9 && rows[i].msgid == GlobalPositionInt::kId) position_count = rows[i].count;
    }
    CHECK(position_count == 3);  // the inspector counts every frame, including the two without a usable position
    pipe.stop();
}

TEST_CASE("flight mode names for ArduCopter, ArduPlane and PX4") {
    const auto ap = static_cast<std::uint8_t>(MAV_AUTOPILOT_ARDUPILOTMEGA);
    const auto px4 = static_cast<std::uint8_t>(MAV_AUTOPILOT_PX4);
    const auto quad = static_cast<std::uint8_t>(MAV_TYPE_QUADROTOR);
    const auto wing = static_cast<std::uint8_t>(MAV_TYPE_FIXED_WING);
    CHECK(std::string(flight_mode_name(ap, quad, 6)) == "RTL");
    CHECK(std::string(flight_mode_name(ap, quad, 9)) == "LAND");
    CHECK(std::string(flight_mode_name(ap, wing, 11)) == "RTL");   // same word, different number on planes
    CHECK(std::string(flight_mode_name(ap, wing, 12)) == "LOITER");
    CHECK(std::string(flight_mode_name(px4, quad, (4u << 16) | (4u << 24))) == "AUTO.MISSION");
    CHECK(std::string(flight_mode_name(px4, quad, 3u << 16)) == "POSCTL");
    CHECK(std::string(flight_mode_name(ap, quad, 999)) == "UNKNOWN");
}

TEST_CASE("pipeline: telemetry log round trip (.tlog)") {
    const std::string path = temp_path("te_test_roundtrip.tlog");
    const std::uint32_t n = 5000;
    std::vector<std::vector<std::uint8_t>> frames;
    {
        PipelineConfig cfg;
        cfg.tlog_path = path;
        Pipeline pipe(cfg);
        pipe.start();
        for (std::uint32_t i = 0; i < n; ++i) {
            frames.push_back(testutil::sample_frame(i));
            push_lossless(pipe, frames.back().data(), frames.back().size());
        }
        pipe.stop();
        const PipelineStats s = pipe.stats();
        CHECK(s.frames_parsed == n);
        CHECK(s.log_records + s.log_dropped == n);
        CHECK(s.log_dropped == 0);
    }
    TlogReader reader;
    REQUIRE(reader.open(path));
    TlogReader::Record rec;
    std::uint32_t count = 0;
    std::uint64_t last_ts = 0;
    bool identical = true;
    bool monotonic = true;
    while (reader.next(rec)) {
        if (count < n) {
            identical = identical && rec.len == frames[count].size() &&
                        std::memcmp(rec.data, frames[count].data(), rec.len) == 0;
        }
        monotonic = monotonic && rec.unix_time_us >= last_ts;
        last_ts = rec.unix_time_us;
        ++count;
    }
    CHECK(count == n);
    CHECK(identical);
    CHECK(monotonic);
    CHECK(last_ts > 1700000000000000ull);  // a plausible wall-clock timestamp in microseconds
    std::remove(path.c_str());
}
