#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>

#include "doctest.h"
#include "te/mavlink/mavlink.hpp"
#include "test_util.hpp"

using namespace te::mavlink;
using testutil::Collector;

namespace {

bool same_bytes(const Frame& f, const std::vector<std::uint8_t>& bytes) {
    return f.raw_len == bytes.size() && std::memcmp(f.raw, bytes.data(), bytes.size()) == 0;
}

/// Hand-assembled MAVLink 1 frame (independent of the library's encoder).
std::vector<std::uint8_t> v1_frame(std::uint8_t msgid, std::uint8_t crc_extra, const std::vector<std::uint8_t>& payload,
                                   std::uint8_t seq, std::uint8_t sysid, std::uint8_t compid) {
    std::vector<std::uint8_t> f = {kStxV1, static_cast<std::uint8_t>(payload.size()), seq, sysid, compid, msgid};
    f.insert(f.end(), payload.begin(), payload.end());
    std::uint16_t crc = crc_x25_shift(f.data() + 1, f.size() - 1);
    crc = crc_accumulate(crc_extra, crc);
    f.push_back(static_cast<std::uint8_t>(crc & 0xFF));
    f.push_back(static_cast<std::uint8_t>(crc >> 8));
    return f;
}

}  // namespace

TEST_CASE("CRC-16/MCRF4XX: published check value and all implementations agree") {
    const std::uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc_x25_shift(check, sizeof(check)) == 0x6F91);  // catalogue check value for CRC-16/MCRF4XX
    CHECK(crc_x25_table(check, sizeof(check)) == 0x6F91);
    CHECK(crc_x25_slice8(check, sizeof(check)) == 0x6F91);
    CHECK(crc_x25(check, sizeof(check)) == 0x6F91);

    testutil::Rng rng(11);
    std::vector<std::uint8_t> buf(4096 + 16);
    for (auto& b : buf) b = static_cast<std::uint8_t>(rng.next());
    // Every length that occurs in a frame (and beyond), at every alignment, with arbitrary seeds:
    // the sliced implementation has separate 8-byte, 4-byte and tail paths that must all agree.
    bool all_equal = true;
    for (std::size_t offset = 0; offset < 9; ++offset) {
        for (std::size_t n = 0; n <= 600; ++n) {
            const std::uint16_t seed = static_cast<std::uint16_t>(rng.next());
            const std::uint16_t a = crc_x25_shift(buf.data() + offset, n, seed);
            all_equal = all_equal && a == crc_x25_table(buf.data() + offset, n, seed) &&
                        a == crc_x25_slice8(buf.data() + offset, n, seed);
        }
    }
    CHECK(all_equal);
    CHECK(crc_x25_shift(buf.data(), 4096) == crc_x25_slice8(buf.data(), 4096));

    // Incremental use (header, then payload, then CRC_EXTRA) equals one pass over the concatenation.
    const std::uint16_t whole = crc_x25(buf.data(), 300);
    CHECK(crc_x25(buf.data() + 9, 291, crc_x25(buf.data(), 9)) == whole);
    CHECK(crc_accumulate(buf[300], whole) == crc_x25(buf.data(), 301));
}

TEST_CASE("copy_frame_bytes: exact for every frame length, never touches a neighbouring byte") {
    testutil::Rng rng(5);
    for (std::size_t n = 0; n <= kMaxFrameLen; ++n) {
        // Heap buffers of exactly n bytes: under AddressSanitizer any over-read or over-write traps.
        std::vector<std::uint8_t> src(n), dst(n + 2, 0xAA);
        for (auto& b : src) b = static_cast<std::uint8_t>(rng.next());
        std::vector<std::uint8_t> exact(n);
        copy_frame_bytes(exact.data(), src.data(), n);
        CHECK(exact == src);
        // Guard bytes on both sides stay intact.
        copy_frame_bytes(dst.data() + 1, src.data(), n);
        CHECK(dst.front() == 0xAA);
        CHECK(dst.back() == 0xAA);
        CHECK(std::equal(src.begin(), src.end(), dst.begin() + 1));
    }
}

TEST_CASE("message table: sorted, complete lookup, agrees with the typed messages") {
    std::size_t count = 0;
    const MsgEntry* table = msg_table(count);
    REQUIRE(count > 300);
    for (std::size_t i = 0; i < count; ++i) {
        if (i > 0) REQUIRE(table[i - 1].msgid < table[i].msgid);
        REQUIRE(find_msg_entry(table[i].msgid) == &table[i]);
        REQUIRE(table[i].min_len <= table[i].max_len);
    }
    CHECK(find_msg_entry(3) == nullptr);        // gap in the low id range
    CHECK(find_msg_entry(60000) == nullptr);    // beyond every dialect
    CHECK(std::strcmp(msg_name(0), "HEARTBEAT") == 0);
    CHECK(std::strcmp(msg_name(60000), "UNKNOWN") == 0);
    const MsgEntry* hb = find_msg_entry(Heartbeat::kId);
    REQUIRE(hb != nullptr);
    CHECK(hb->crc_extra == Heartbeat::kCrcExtra);
    CHECK(hb->crc_extra == 50);   // value from the MAVLink specification
    CHECK(hb->max_len == Heartbeat::kLen);
    const MsgEntry* att = find_msg_entry(Attitude::kId);
    REQUIRE(att != nullptr);
    CHECK(att->crc_extra == 39);  // value from the MAVLink specification
    const MsgEntry* high = find_msg_entry(11020);  // ardupilotmega dialect, exercises the binary search
    if (high != nullptr) CHECK(high->msgid == 11020u);
}

TEST_CASE("parser: one complete frame") {
    Heartbeat hb;
    hb.type = 2;
    hb.autopilot = 3;
    hb.base_mode = 81;
    hb.custom_mode = 4;
    hb.system_status = 3;
    hb.mavlink_version = 3;
    const auto bytes = testutil::pack(hb, 7, 1, 200);
    Parser parser;
    Collector out;
    parser.feed(bytes.data(), bytes.size(), out);
    REQUIRE(out.frames.size() == 1);
    const Frame& f = out.frames[0];
    CHECK(f.version == 2);
    CHECK(f.msgid == 0u);
    CHECK(f.sysid == 7);
    CHECK(f.compid == 1);
    CHECK(f.seq == 200);
    CHECK(same_bytes(f, bytes));
    Heartbeat got;
    REQUIRE(decode(f, got));
    CHECK(got.custom_mode == 4u);
    CHECK(got.base_mode == 81);
    CHECK(parser.stats().frames == 1);
    CHECK(parser.stats().garbage_bytes == 0);
    CHECK(parser.pending_bytes() == 0);
}

TEST_CASE("parser: a stream split at every possible position yields identical frames") {
    std::vector<std::uint8_t> stream;
    std::vector<std::vector<std::uint8_t>> frames;
    for (std::uint32_t i = 0; i < 6; ++i) {
        frames.push_back(testutil::sample_frame(i));
        testutil::append(stream, frames.back());
    }
    for (std::size_t split = 0; split <= stream.size(); ++split) {
        Parser parser;
        Collector out;
        parser.feed(stream.data(), split, out);
        parser.feed(stream.data() + split, stream.size() - split, out);
        REQUIRE(out.frames.size() == frames.size());
        for (std::size_t i = 0; i < frames.size(); ++i) REQUIRE(same_bytes(out.frames[i], frames[i]));
        REQUIRE(parser.pending_bytes() == 0);
    }
}

TEST_CASE("parser: one byte at a time") {
    std::vector<std::uint8_t> stream;
    for (std::uint32_t i = 0; i < 50; ++i) testutil::append(stream, testutil::sample_frame(i));
    Parser parser;
    Collector out;
    for (std::size_t i = 0; i < stream.size(); ++i) parser.feed(stream.data() + i, 1, out);
    CHECK(out.frames.size() == 50);
    CHECK(parser.stats().garbage_bytes == 0);
}

TEST_CASE("parser: random chunking of a long noisy stream recovers every frame in order") {
    testutil::Rng rng(2026);
    std::vector<std::uint8_t> stream;
    std::vector<std::vector<std::uint8_t>> frames;
    const std::uint32_t n = 4000;
    for (std::uint32_t i = 0; i < n; ++i) {
        if (rng.below(10) == 0) {  // line noise between frames, deliberately containing STX bytes
            const std::uint32_t junk = 1 + rng.below(40);
            for (std::uint32_t j = 0; j < junk; ++j) {
                const std::uint32_t pick = rng.below(6);
                stream.push_back(pick == 0 ? kStxV2 : (pick == 1 ? kStxV1 : static_cast<std::uint8_t>(rng.next())));
            }
        }
        frames.push_back(testutil::sample_frame(i, static_cast<std::uint8_t>(1 + i % 3)));
        testutil::append(stream, frames.back());
    }
    // Trailing quiet period long enough to complete any false candidate at the tail.
    stream.insert(stream.end(), 600, 0x00);

    Parser parser;
    Collector out;
    std::size_t pos = 0;
    while (pos < stream.size()) {
        const std::size_t chunk = std::min<std::size_t>(1 + rng.below(700), stream.size() - pos);
        parser.feed(stream.data() + pos, chunk, out);
        pos += chunk;
    }
    REQUIRE(out.frames.size() == frames.size());
    for (std::size_t i = 0; i < frames.size(); ++i) REQUIRE(same_bytes(out.frames[i], frames[i]));
    CHECK(parser.stats().frames == n);
    CHECK(parser.stats().garbage_bytes > 0);
}

TEST_CASE("parser: a corrupted frame is dropped and cannot swallow the frame behind it") {
    auto bad = testutil::sample_frame(4);   // STATUSTEXT, long payload
    const auto good = testutil::sample_frame(0);
    bad[20] ^= 0x40;                        // flip one payload bit
    std::vector<std::uint8_t> stream = bad;
    testutil::append(stream, good);
    stream.insert(stream.end(), 300, 0x00);
    Parser parser;
    Collector out;
    parser.feed(stream.data(), stream.size(), out);
    REQUIRE(out.frames.size() == 1);
    CHECK(same_bytes(out.frames[0], good));
    CHECK(parser.stats().crc_errors >= 1);
}

TEST_CASE("parser: corrupting the length field does not hide later frames") {
    auto bad = testutil::sample_frame(0);
    const auto good1 = testutil::sample_frame(1);
    const auto good2 = testutil::sample_frame(2);
    bad[1] = 250;  // LEN now claims far more than was sent
    std::vector<std::uint8_t> stream = bad;
    testutil::append(stream, good1);
    testutil::append(stream, good2);
    stream.insert(stream.end(), 300, 0x00);
    Parser parser;
    Collector out;
    parser.feed(stream.data(), stream.size(), out);
    REQUIRE(out.frames.size() == 2);  // a byte-wise state machine would have swallowed both
    CHECK(same_bytes(out.frames[0], good1));
    CHECK(same_bytes(out.frames[1], good2));
}

TEST_CASE("parser: flush_stale releases a frame stuck behind a bogus frame start") {
    const auto good = testutil::sample_frame(3);
    std::vector<std::uint8_t> stream = {kStxV2, 240, 0x00};  // looks like the start of a 252-byte frame
    testutil::append(stream, good);
    Parser parser;
    Collector out;
    parser.feed(stream.data(), stream.size(), out);
    CHECK(out.frames.empty());  // undecidable yet: the bogus candidate could still complete
    CHECK(parser.pending_bytes() == stream.size());
    parser.flush_stale(out);    // link went idle
    REQUIRE(out.frames.size() == 1);
    CHECK(same_bytes(out.frames[0], good));
    CHECK(parser.pending_bytes() == 0);
}

TEST_CASE("parser: MAVLink 2 zero-trimmed payloads decode with implicit zeros") {
    GlobalPositionInt m;  // every field after `lat` is zero, so the tail is trimmed on the wire
    m.time_boot_ms = 0x01020304;
    m.lat = 123456789;
    const auto bytes = testutil::pack(m);
    CHECK(bytes[1] == 8);  // 28-byte payload sent as 8 bytes
    CHECK(bytes.size() == kHeaderLenV2 + 8 + kChecksumLen);
    Parser parser;
    Collector out;
    parser.feed(bytes.data(), bytes.size(), out);
    REQUIRE(out.frames.size() == 1);
    GlobalPositionInt got;
    got.hdg = 777;  // must be overwritten with the implicit zero
    REQUIRE(decode(out.frames[0], got));
    CHECK(got.time_boot_ms == 0x01020304u);
    CHECK(got.lat == 123456789);
    CHECK(got.lon == 0);
    CHECK(got.hdg == 0);

    Heartbeat hb_default;  // mavlink_version (the last byte) is 3 by default, so nothing is trimmed
    CHECK(hb_default.mavlink_version == 3);
    CHECK(testutil::pack(hb_default)[1] == 9);

    Heartbeat zero;  // an all-zero payload still sends its first byte
    zero.mavlink_version = 0;
    const auto hb = testutil::pack(zero);
    CHECK(hb[1] == 1);
}

TEST_CASE("parser: MAVLink 1 frames") {
    // HEARTBEAT payload in wire order: custom_mode(4) type autopilot base_mode system_status version
    const std::vector<std::uint8_t> payload = {0x04, 0x00, 0x00, 0x00, 0x02, 0x03, 0xD9, 0x04, 0x03};
    const auto bytes = v1_frame(0, 50, payload, 9, 1, 1);
    Parser parser;
    Collector out;
    parser.feed(bytes.data(), bytes.size(), out);
    REQUIRE(out.frames.size() == 1);
    const Frame& f = out.frames[0];
    CHECK(f.version == 1);
    CHECK(f.seq == 9);
    CHECK(f.sysid == 1);
    Heartbeat hb;
    REQUIRE(decode(f, hb));
    CHECK(hb.custom_mode == 4u);
    CHECK(hb.type == 2);
    CHECK(hb.base_mode == 0xD9);
    CHECK(parser.stats().frames_v1 == 1);
}

TEST_CASE("parser: signed MAVLink 2 frames are framed with their 13-byte signature") {
    auto bytes = testutil::sample_frame(0);
    // Re-issue the frame with the "signed" incompat flag; the CRC covers the header, so recompute it.
    bytes[2] = kIncompatSigned;
    const std::size_t len = bytes[1];
    std::uint16_t crc = crc_x25(bytes.data() + 1, kHeaderLenV2 - 1 + len);
    crc = crc_accumulate(Attitude::kCrcExtra, crc);
    bytes[kHeaderLenV2 + len] = static_cast<std::uint8_t>(crc & 0xFF);
    bytes[kHeaderLenV2 + len + 1] = static_cast<std::uint8_t>(crc >> 8);
    for (int i = 0; i < 13; ++i) bytes.push_back(static_cast<std::uint8_t>(0xA0 + i));  // link id, timestamp, signature
    const auto next = testutil::sample_frame(1);
    std::vector<std::uint8_t> stream = bytes;
    testutil::append(stream, next);
    Parser parser;
    Collector out;
    parser.feed(stream.data(), stream.size(), out);
    REQUIRE(out.frames.size() == 2);
    CHECK(out.frames[0].is_signed());
    CHECK(out.frames[0].raw_len == bytes.size());
    CHECK(same_bytes(out.frames[1], next));
    CHECK(parser.stats().frames_signed == 1);
}

TEST_CASE("parser: unknown incompat flags and unknown message ids are rejected") {
    auto flagged = testutil::sample_frame(0);
    flagged[2] = 0x02;  // an incompat flag this implementation does not understand
    Parser p1;
    Collector o1;
    flagged.insert(flagged.end(), 300, 0x00);
    p1.feed(flagged.data(), flagged.size(), o1);
    CHECK(o1.frames.empty());

    // A structurally valid frame whose message id (60000) is in no dialect: CRC cannot be seeded.
    std::vector<std::uint8_t> unknown = {kStxV2, 2, 0, 0, 0, 1, 1, 0x60, 0xEA, 0x00, 0x11, 0x22};
    std::uint16_t crc = crc_x25(unknown.data() + 1, unknown.size() - 1);
    unknown.push_back(static_cast<std::uint8_t>(crc & 0xFF));
    unknown.push_back(static_cast<std::uint8_t>(crc >> 8));
    const auto good = testutil::sample_frame(2);
    testutil::append(unknown, good);
    Parser p2;
    Collector o2;
    p2.feed(unknown.data(), unknown.size(), o2);
    REQUIRE(o2.frames.size() == 1);
    CHECK(same_bytes(o2.frames[0], good));
    CHECK(p2.stats().unknown_ids == 1);
}

TEST_CASE("parser: reset discards a partial frame") {
    const auto bytes = testutil::sample_frame(1);
    Parser parser;
    Collector out;
    parser.feed(bytes.data(), bytes.size() - 3, out);
    CHECK(parser.pending_bytes() == bytes.size() - 3);
    parser.reset();
    CHECK(parser.pending_bytes() == 0);
    parser.feed(bytes.data(), bytes.size(), out);
    CHECK(out.frames.size() == 1);
}
