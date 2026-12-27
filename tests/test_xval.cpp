// Cross-validation against the reference MAVLink C library (github.com/mavlink/c_library_v2).
//
// The engine has its own framing parser and its own generated message code. These tests prove
// both are wire-compatible with the reference implementation, in both directions:
//   ours  -> reference parser -> reference decoder   (per message, every field)
//   reference encoder -> our parser -> our decoder   (per message, every field, MAVLink 1 and 2)
// plus the complete CRC_EXTRA/length table and a long mixed stream through both parsers.

#include <cstdint>
#include <cstring>
#include <type_traits>
#include <vector>

#include "doctest.h"

#include <ardupilotmega/mavlink.h>

#include "te/mavlink/mavlink.hpp"
#include "te/sim/sim_vehicle.hpp"

namespace {

/// Deterministic value generator biased towards edge cases (zeros exercise payload trimming).
struct Gen {
    std::uint64_t s = 0x1234567887654321ull;
    std::uint64_t raw() {
        s ^= s >> 12;
        s ^= s << 25;
        s ^= s >> 27;
        return s * 0x2545F4914F6CDD1Dull;
    }
    template <typename T>
    T next() {
        const std::uint64_t r = raw();
        const unsigned kind = static_cast<unsigned>(r >> 60);  // 0..15
        if (kind < 4) return T{};                              // 25 % zeros
        if (std::is_floating_point<T>::value) {
            return static_cast<T>(static_cast<double>(static_cast<std::int32_t>(r)) / 977.0);
        }
        if (kind == 4) return static_cast<T>(~std::uint64_t{0});  // all ones: max unsigned / -1
        return static_cast<T>(r);
    }
};

struct XvalFixture {
    Gen gen;
};

/// Bitwise comparison so that floating-point values (including any NaN payload) must match exactly.
template <typename A, typename B>
bool same(A a, B b) {
    static_assert(sizeof(A) == sizeof(B), "field width differs from the reference");
    return std::memcmp(&a, &b, sizeof(A)) == 0;
}

bool ref_parse(const std::uint8_t* buf, std::size_t n, mavlink_message_t& msg) {
    mavlink_status_t status{};
    for (std::size_t i = 0; i < n; ++i) {
        if (mavlink_parse_char(MAVLINK_COMM_1, buf[i], &msg, &status)) return i + 1 == n;
    }
    return false;
}

void ref_set_version(int version) {
    mavlink_status_t* st = mavlink_get_channel_status(MAVLINK_COMM_0);
    if (version == 1) {
        st->flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    } else {
        st->flags &= static_cast<std::uint8_t>(~MAVLINK_STATUS_FLAG_OUT_MAVLINK1);
    }
}

bool my_parse(const std::uint8_t* buf, std::size_t n, te::mavlink::Frame& frame) {
    te::mavlink::Parser parser;
    int count = 0;
    parser.feed(buf, n, [&](const te::mavlink::FrameView& v) {
        v.copy_to(frame);
        ++count;
    });
    return count == 1 && parser.pending_bytes() == 0 && parser.stats().garbage_bytes == 0;
}

}  // namespace

#define XVAL_CASE(name) TEST_CASE_FIXTURE(XvalFixture, "xval message: " name)
#include "generated/xval_cases.inc"

TEST_CASE("xval: CRC_EXTRA and payload lengths match the reference for every message") {
    static const mavlink_msg_entry_t ref_table[] = MAVLINK_MESSAGE_CRCS;
    const std::size_t ref_count = sizeof(ref_table) / sizeof(ref_table[0]);
    std::size_t count = 0;
    const te::mavlink::MsgEntry* mine = te::mavlink::msg_table(count);
    CHECK(count == ref_count);
    std::size_t matched = 0;
    for (std::size_t i = 0; i < ref_count; ++i) {
        const te::mavlink::MsgEntry* e = te::mavlink::find_msg_entry(ref_table[i].msgid);
        REQUIRE_MESSAGE(e != nullptr, "missing message id " << ref_table[i].msgid);
        CHECK_MESSAGE(e->crc_extra == ref_table[i].crc_extra, "crc_extra of " << e->name);
        CHECK_MESSAGE(e->min_len == ref_table[i].min_msg_len, "min_len of " << e->name);
        CHECK_MESSAGE(e->max_len == ref_table[i].max_msg_len, "max_len of " << e->name);
        ++matched;
    }
    CHECK(matched == ref_count);
}

TEST_CASE("xval: checksum implementation matches the reference") {
    Gen gen;
    std::vector<std::uint8_t> buf(300);
    for (auto& b : buf) b = static_cast<std::uint8_t>(gen.raw());
    for (std::size_t n = 0; n <= buf.size(); n += 7) {
        CHECK(te::mavlink::crc_x25(buf.data(), n) == crc_calculate(buf.data(), static_cast<std::uint16_t>(n)));
    }
}

TEST_CASE("xval: both parsers extract identical frames from a long simulated stream") {
    te::sim::SimWorld world;
    te::sim::SimConfig copter;
    world.add_vehicle(copter);
    te::sim::SimConfig plane;
    plane.sysid = 2;
    plane.airframe = te::sim::Airframe::Plane;
    world.add_vehicle(plane);
    std::vector<std::uint8_t> stream, chunk;
    for (int i = 0; i < 50 * 120; ++i) {  // two minutes of two vehicles
        world.step(0.02);
        world.drain(chunk);
        stream.insert(stream.end(), chunk.begin(), chunk.end());
    }
    REQUIRE(stream.size() > 200000);

    std::vector<std::vector<std::uint8_t>> ref_frames;
    mavlink_message_t msg{};
    mavlink_status_t status{};
    for (std::uint8_t b : stream) {
        if (mavlink_parse_char(MAVLINK_COMM_2, b, &msg, &status)) {
            std::uint8_t out[MAVLINK_MAX_PACKET_LEN];
            const std::uint16_t n = mavlink_msg_to_send_buffer(out, &msg);
            ref_frames.emplace_back(out, out + n);
        }
    }
    std::vector<std::vector<std::uint8_t>> my_frames;
    te::mavlink::Parser parser;
    std::size_t pos = 0;
    Gen gen;
    while (pos < stream.size()) {
        const std::size_t take = std::min<std::size_t>(1 + gen.raw() % 500, stream.size() - pos);
        parser.feed(stream.data() + pos, take, [&](const te::mavlink::FrameView& v) {
            my_frames.emplace_back(v.data, v.data + v.size);
        });
        pos += take;
    }
    REQUIRE(ref_frames.size() > 10000);
    REQUIRE(my_frames.size() == ref_frames.size());
    bool identical = true;
    for (std::size_t i = 0; i < ref_frames.size(); ++i) identical = identical && (my_frames[i] == ref_frames[i]);
    CHECK(identical);
    CHECK(status.packet_rx_drop_count == 0);
    CHECK(parser.stats().crc_errors == 0);
}
