#include <cmath>
#include <cstdint>
#include <string>

#include "doctest.h"
#include "te/gcs/command_encoder.hpp"
#include "te/mavlink/mavlink.hpp"
#include "test_util.hpp"

using namespace te::mavlink;
using testutil::Collector;

namespace {
template <typename M>
Frame roundtrip(const M& m, std::uint8_t sysid = 3, std::uint8_t compid = 1, std::uint8_t seq = 9) {
    const auto bytes = testutil::pack(m, sysid, compid, seq);
    Parser parser;
    Collector out;
    parser.feed(bytes.data(), bytes.size(), out);
    REQUIRE(out.frames.size() == 1);
    return out.frames[0];
}
}  // namespace

TEST_CASE("messages: scalar fields survive an encode/parse/decode round trip") {
    GpsRawInt m;
    m.time_usec = 0x0102030405060708ull;
    m.fix_type = 3;
    m.lat = -353632610;
    m.lon = 1491652300;
    m.alt = 584000;
    m.eph = 121;
    m.epv = 200;
    m.vel = 1234;
    m.cog = 35999;
    m.satellites_visible = 14;
    m.alt_ellipsoid = -5;
    m.h_acc = 300;
    m.v_acc = 400;
    m.vel_acc = 50;
    m.hdg_acc = 60;
    m.yaw = 36000;
    const Frame f = roundtrip(m);
    CHECK(f.msgid == GpsRawInt::kId);
    GpsRawInt got;
    REQUIRE(decode(f, got));
    CHECK(got.time_usec == m.time_usec);
    CHECK(got.lat == m.lat);
    CHECK(got.lon == m.lon);
    CHECK(got.alt == m.alt);
    CHECK(got.eph == m.eph);
    CHECK(got.cog == m.cog);
    CHECK(got.satellites_visible == 14);
    CHECK(got.alt_ellipsoid == -5);  // extension field
    CHECK(got.yaw == 36000);         // last extension field
}

TEST_CASE("messages: floats, negative values and arrays") {
    BatteryStatus b;
    b.id = 1;
    b.temperature = -150;
    for (std::size_t i = 0; i < b.voltages.size(); ++i) b.voltages[i] = static_cast<std::uint16_t>(4100 + i);
    b.current_battery = -1;
    b.current_consumed = 1234;
    b.energy_consumed = -1;
    b.battery_remaining = 87;
    const Frame f = roundtrip(b);
    BatteryStatus got;
    REQUIRE(decode(f, got));
    CHECK(got.temperature == -150);
    CHECK(got.current_battery == -1);
    CHECK(got.voltages[0] == 4100);
    CHECK(got.voltages[9] == 4109);
    CHECK(got.battery_remaining == 87);

    Attitude a;
    a.roll = -0.5f;
    a.pitch = 0.25f;
    a.yaw = 3.1f;
    Attitude ga;
    REQUIRE(decode(roundtrip(a), ga));
    CHECK(ga.roll == -0.5f);
    CHECK(ga.pitch == 0.25f);
    CHECK(ga.yaw == 3.1f);
}

TEST_CASE("messages: text fields") {
    Statustext s;
    s.severity = 4;
    s.set_text("PreArm: GPS not healthy");
    Statustext got;
    REQUIRE(decode(roundtrip(s), got));
    CHECK(got.severity == 4);
    CHECK(got.text_str() == "PreArm: GPS not healthy");

    const std::string long_text(80, 'x');  // longer than the 50-byte field: truncated, not overflowed
    s.set_text(long_text);
    REQUIRE(decode(roundtrip(s), got));
    CHECK(got.text_str() == std::string(50, 'x'));
}

TEST_CASE("messages: decode refuses a frame of a different type") {
    Attitude a;
    a.roll = 1.0f;
    const Frame f = roundtrip(a);
    Heartbeat hb;
    CHECK_FALSE(decode(f, hb));
}

TEST_CASE("command encoder: frames carry the ground station identity and rolling sequence") {
    te::gcs::CommandEncoder enc(255, 190);
    Parser parser;
    Collector out;
    const auto arm = enc.arm(1, true);
    const auto takeoff = enc.takeoff(1, 12.5f);
    const auto go = enc.goto_position(1, 17.5123456, 78.2765432, 20.0f);
    parser.feed(arm.data(), arm.size(), out);
    parser.feed(takeoff.data(), takeoff.size(), out);
    parser.feed(go.data(), go.size(), out);
    REQUIRE(out.frames.size() == 3);
    CHECK(out.frames[0].sysid == 255);
    CHECK(out.frames[0].compid == 190);
    CHECK(out.frames[0].seq == 0);
    CHECK(out.frames[1].seq == 1);
    CHECK(out.frames[2].seq == 2);

    CommandLong c;
    REQUIRE(decode(out.frames[0], c));
    CHECK(c.command == MAV_CMD_COMPONENT_ARM_DISARM);
    CHECK(c.param1 == 1.0f);
    CHECK(c.target_system == 1);
    REQUIRE(decode(out.frames[1], c));
    CHECK(c.command == MAV_CMD_NAV_TAKEOFF);
    CHECK(c.param7 == 12.5f);

    SetPositionTargetGlobalInt t;
    REQUIRE(decode(out.frames[2], t));
    CHECK(t.lat_int == 175123456);
    CHECK(t.lon_int == 782765432);
    CHECK(t.alt == 20.0f);
    CHECK(t.coordinate_frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    CHECK((t.type_mask & POSITION_TARGET_TYPEMASK_X_IGNORE) == 0);  // position is used
    CHECK((t.type_mask & POSITION_TARGET_TYPEMASK_VX_IGNORE) != 0); // velocity is not
}
