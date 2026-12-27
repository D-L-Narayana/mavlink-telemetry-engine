// End-to-end tests: simulated vehicles -> MAVLink bytes -> parser -> pipeline -> vehicle registry,
// with the ground-station side driven through CommandEncoder exactly as a GUI would.

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "doctest.h"
#include "te/gcs/command_encoder.hpp"
#include "te/mavlink/mavlink.hpp"
#include "te/pipeline.hpp"
#include "te/sim/sim_vehicle.hpp"

using namespace te;
using namespace te::mavlink;

namespace {

PipelineConfig inline_config() {
    PipelineConfig cfg;
    cfg.threaded = false;  // deterministic: everything runs on the test thread
    return cfg;
}

struct Harness {
    sim::SimWorld world;
    Pipeline pipe{inline_config()};
    gcs::CommandEncoder enc;
    std::vector<CommandAck> acks;
    std::vector<std::string> texts;
    std::vector<std::uint16_t> reached;
    std::vector<std::uint16_t> requested;  // mission item requests from the vehicle
    std::vector<MissionAck> mission_acks;
    std::vector<MissionItemInt> items;
    std::vector<MissionCount> counts;
    std::vector<std::uint8_t> buf;

    Harness() {
        pipe.subscribe([this](const Frame& f) {
            switch (f.msgid) {
                case CommandAck::kId: {
                    CommandAck m;
                    decode(f, m);
                    acks.push_back(m);
                    break;
                }
                case Statustext::kId: {
                    Statustext m;
                    decode(f, m);
                    texts.push_back(m.text_str());
                    break;
                }
                case MissionItemReached::kId: {
                    MissionItemReached m;
                    decode(f, m);
                    reached.push_back(m.seq);
                    break;
                }
                case MissionRequestInt::kId: {
                    MissionRequestInt m;
                    decode(f, m);
                    requested.push_back(m.seq);
                    break;
                }
                case MissionAck::kId: {
                    MissionAck m;
                    decode(f, m);
                    mission_acks.push_back(m);
                    break;
                }
                case MissionItemInt::kId: {
                    MissionItemInt m;
                    decode(f, m);
                    items.push_back(m);
                    break;
                }
                case MissionCount::kId: {
                    MissionCount m;
                    decode(f, m);
                    counts.push_back(m);
                    break;
                }
                default:
                    break;
            }
        });
        pipe.start();
    }

    void pump() {
        world.drain(buf);
        if (!buf.empty()) pipe.push(buf.data(), buf.size());
    }
    void run(double seconds, double dt = 0.02) {
        const int steps = static_cast<int>(seconds / dt + 0.5);
        for (int i = 0; i < steps; ++i) {
            world.step(dt);
            pump();
        }
    }
    void send(const gcs::Bytes& bytes) {
        world.feed(bytes.data(), bytes.size());
        pump();  // replies are generated synchronously
    }
    VehicleState state(std::uint8_t sysid) const {
        const int idx = pipe.vehicles().index_of(sysid);
        REQUIRE(idx >= 0);
        return pipe.vehicles().snapshot(static_cast<std::size_t>(idx));
    }
    /// Result of the most recent COMMAND_ACK for `command`, or 255 if none was received.
    std::uint8_t result_of(std::uint16_t command) const {
        for (auto it = acks.rbegin(); it != acks.rend(); ++it) {
            if (it->command == command) return it->result;
        }
        return 255;
    }
    bool saw_text(const std::string& needle) const {
        for (const auto& t : texts) {
            if (t.find(needle) != std::string::npos) return true;
        }
        return false;
    }
    /// Uploads a mission the way a ground station does: announce the count, answer each request.
    bool upload(std::uint8_t target, std::vector<MissionItem> mission) {
        for (std::size_t i = 0; i < mission.size(); ++i) mission[i].seq = static_cast<std::uint16_t>(i);
        requested.clear();
        mission_acks.clear();
        send(enc.mission_count(target, static_cast<std::uint16_t>(mission.size())));
        std::size_t handled = 0;
        for (int guard = 0; guard < 1000 && mission_acks.empty(); ++guard) {
            if (handled < requested.size()) {
                const std::uint16_t seq = requested[handled++];
                if (seq >= mission.size()) return false;
                send(enc.mission_item(target, mission[seq]));
            } else {
                run(0.02);
            }
        }
        return !mission_acks.empty() && mission_acks.back().type == MAV_MISSION_ACCEPTED;
    }
};

const geo::LatLon kHome{17.5110, 78.2752};

sim::SimConfig copter_config(std::uint8_t sysid = 1) {
    sim::SimConfig c;
    c.sysid = sysid;
    c.home = kHome;
    return c;
}

std::vector<MissionItem> square_mission() {
    const geo::LatLon a = geo::destination(kHome, 0.0, 80.0);
    const geo::LatLon b = geo::destination(a, 90.0, 80.0);
    const geo::LatLon c = geo::destination(kHome, 90.0, 80.0);
    return {MissionItem::waypoint(kHome.lat, kHome.lon, 0.0f),  // item 0 is home by ArduPilot convention
            MissionItem::takeoff(15.0f),
            MissionItem::waypoint(a.lat, a.lon, 15.0f),
            MissionItem::waypoint(b.lat, b.lon, 15.0f),
            MissionItem::waypoint(c.lat, c.lon, 15.0f),
            MissionItem::return_to_launch()};
}

}  // namespace

TEST_CASE("sim: a copter appears on the ground, disarmed, with clean telemetry") {
    Harness h;
    h.world.add_vehicle(copter_config());
    h.run(3.0);
    REQUIRE(h.pipe.vehicles().count() == 1);
    const VehicleState v = h.state(1);
    CHECK_FALSE(v.armed);
    CHECK(v.mav_type == MAV_TYPE_QUADROTOR);
    CHECK(v.autopilot == MAV_AUTOPILOT_ARDUPILOTMEGA);
    CHECK(std::string(flight_mode_name(v.autopilot, v.mav_type, v.custom_mode)) == "STABILIZE");
    CHECK(v.lat_deg == doctest::Approx(kHome.lat).epsilon(1e-7));
    CHECK(v.lon_deg == doctest::Approx(kHome.lon).epsilon(1e-7));
    CHECK(v.alt_rel_m == doctest::Approx(0.0));
    CHECK(v.gps_fix == GPS_FIX_TYPE_3D_FIX);
    CHECK(v.satellites >= 11);
    CHECK(v.battery_voltage > 24.0f);
    CHECK(v.battery_remaining == 100);
    CHECK(v.has(VehicleState::kHome));
    CHECK(v.home_lat_deg == doctest::Approx(kHome.lat).epsilon(1e-7));
    CHECK(v.lost_count == 0);
    const PipelineStats s = h.pipe.stats();
    CHECK(s.crc_errors == 0);
    CHECK(s.garbage_bytes == 0);
    CHECK(s.unknown_ids == 0);
    CHECK(s.frames_parsed > 100);  // ~58 frames per second per vehicle
}

TEST_CASE("sim: commands are refused when preconditions are not met") {
    Harness h;
    h.world.add_vehicle(copter_config());
    h.run(1.5);
    h.send(h.enc.takeoff(1, 10.0f));  // not armed, not guided
    CHECK(h.result_of(MAV_CMD_NAV_TAKEOFF) == MAV_RESULT_FAILED);
    h.send(h.enc.set_mode(1, COPTER_MODE_AUTO));  // no mission loaded
    CHECK(h.result_of(MAV_CMD_DO_SET_MODE) == MAV_RESULT_FAILED);
    CHECK(h.saw_text("no mission"));
    h.send(h.enc.set_mode(1, 99));  // not a flight mode
    CHECK(h.result_of(MAV_CMD_DO_SET_MODE) == MAV_RESULT_FAILED);
    h.send(h.enc.set_mode(1, COPTER_MODE_RTL));
    CHECK(h.result_of(MAV_CMD_DO_SET_MODE) == MAV_RESULT_ACCEPTED);
    h.send(h.enc.arm(1, true));  // RTL is not an armable mode
    CHECK(h.result_of(MAV_CMD_COMPONENT_ARM_DISARM) == MAV_RESULT_FAILED);
    CHECK(h.saw_text("Mode not armable"));
    h.send(h.enc.command_long(1, 31010));  // a command the vehicle does not implement
    CHECK(h.result_of(31010) == MAV_RESULT_UNSUPPORTED);
    h.send(h.enc.arm(7, true));  // addressed to another system: ignored, no reply at all
    const std::size_t acks_before = h.acks.size();
    h.send(h.enc.set_mode(7, COPTER_MODE_GUIDED));
    CHECK(h.acks.size() == acks_before);
}

TEST_CASE("sim: armed on the ground without taking off -> automatic disarm") {
    Harness h;
    h.world.add_vehicle(copter_config());
    h.run(1.0);
    h.send(h.enc.arm(1, true));
    CHECK(h.result_of(MAV_CMD_COMPONENT_ARM_DISARM) == MAV_RESULT_ACCEPTED);
    h.run(2.0);
    CHECK(h.state(1).armed);
    h.run(15.0);
    CHECK_FALSE(h.state(1).armed);
    CHECK(h.saw_text("Disarming motors"));
}

TEST_CASE("sim: guided flight - arm, take off, fly to a point, land") {
    Harness h;
    h.world.add_vehicle(copter_config());
    h.run(1.5);
    h.send(h.enc.set_mode(1, COPTER_MODE_GUIDED));
    h.send(h.enc.arm(1, true));
    REQUIRE(h.result_of(MAV_CMD_COMPONENT_ARM_DISARM) == MAV_RESULT_ACCEPTED);
    CHECK(h.saw_text("Arming motors"));
    h.send(h.enc.takeoff(1, 10.0f));
    REQUIRE(h.result_of(MAV_CMD_NAV_TAKEOFF) == MAV_RESULT_ACCEPTED);
    h.run(9.0);
    VehicleState v = h.state(1);
    CHECK(v.armed);
    CHECK(std::string(flight_mode_name(v.autopilot, v.mav_type, v.custom_mode)) == "GUIDED");
    CHECK(v.alt_rel_m == doctest::Approx(10.0).epsilon(0.05));
    CHECK(v.system_status == MAV_STATE_ACTIVE);
    CHECK(v.landed_state == MAV_LANDED_STATE_IN_AIR);

    h.send(h.enc.arm(1, false));  // disarming in flight is refused
    CHECK(h.result_of(MAV_CMD_COMPONENT_ARM_DISARM) == MAV_RESULT_FAILED);
    CHECK(h.state(1).armed);

    const geo::LatLon target = geo::destination(kHome, 45.0, 60.0);
    h.send(h.enc.goto_position(1, target.lat, target.lon, 20.0f));
    h.run(5.0);
    v = h.state(1);
    CHECK(v.groundspeed > 5.0f);                                   // cruising
    CHECK(std::fabs(geo::wrap180(v.heading_deg - 45.0)) < 10.0);   // nose points along the track
    CHECK(v.pitch < -0.05f);                                       // pitched forward to hold the speed
    CHECK(v.battery_current > 25.0f);
    h.run(15.0);
    v = h.state(1);
    CHECK(geo::distance_m(geo::LatLon{v.lat_deg, v.lon_deg}, target) < 1.0);
    CHECK(v.alt_rel_m == doctest::Approx(20.0).epsilon(0.05));
    CHECK(v.groundspeed < 0.5f);
    CHECK(v.battery_remaining < 100);

    h.send(h.enc.land(1));
    CHECK(h.result_of(MAV_CMD_NAV_LAND) == MAV_RESULT_ACCEPTED);
    h.run(40.0);
    v = h.state(1);
    CHECK(std::string(flight_mode_name(v.autopilot, v.mav_type, v.custom_mode)) == "LAND");
    CHECK(v.alt_rel_m == doctest::Approx(0.0));
    CHECK_FALSE(v.armed);
    CHECK(v.landed_state == MAV_LANDED_STATE_ON_GROUND);
    CHECK(h.saw_text("Land complete"));
    CHECK(geo::distance_m(geo::LatLon{v.lat_deg, v.lon_deg}, target) < 1.5);  // landed where it was told to
    CHECK(v.lost_count == 0);
}

TEST_CASE("sim: mission upload, download and autonomous execution") {
    Harness h;
    h.world.add_vehicle(copter_config());
    h.run(1.5);
    const std::vector<MissionItem> mission = square_mission();
    REQUIRE(h.upload(1, mission));
    CHECK(h.world.vehicle(0).mission_size() == mission.size());
    CHECK(h.saw_text("Flight plan received"));

    // Read it back with the download half of the protocol.
    h.counts.clear();
    h.items.clear();
    h.send(h.enc.mission_request_list(1));
    REQUIRE(h.counts.size() == 1);
    REQUIRE(h.counts[0].count == mission.size());
    for (std::uint16_t seq = 0; seq < mission.size(); ++seq) h.send(h.enc.mission_request_int(1, seq));
    h.send(h.enc.mission_ack(1));
    REQUIRE(h.items.size() == mission.size());
    for (std::size_t i = 1; i < mission.size(); ++i) {
        CHECK(h.items[i].seq == i);
        CHECK(h.items[i].command == mission[i].command);
        CHECK(h.items[i].x == mission[i].x);
        CHECK(h.items[i].y == mission[i].y);
        CHECK(h.items[i].z == mission[i].z);
    }
    h.mission_acks.clear();
    h.send(h.enc.mission_request_int(1, 99));  // out of range
    REQUIRE(h.mission_acks.size() == 1);
    CHECK(h.mission_acks[0].type == MAV_MISSION_INVALID_SEQUENCE);

    // Fly it.
    h.send(h.enc.mission_start(1));
    CHECK(h.result_of(MAV_CMD_MISSION_START) == MAV_RESULT_FAILED);  // must be armed first
    h.send(h.enc.set_mode(1, COPTER_MODE_GUIDED));
    h.send(h.enc.arm(1, true));
    h.send(h.enc.mission_start(1));
    REQUIRE(h.result_of(MAV_CMD_MISSION_START) == MAV_RESULT_ACCEPTED);
    h.run(1.0);
    CHECK(std::string(flight_mode_name(h.state(1).autopilot, h.state(1).mav_type, h.state(1).custom_mode)) == "AUTO");

    double max_dist_from_home = 0.0;
    double max_alt = 0.0;
    double elapsed = 0.0;
    while (elapsed < 240.0 && h.state(1).armed) {
        h.run(1.0);
        elapsed += 1.0;
        const VehicleState v = h.state(1);
        max_dist_from_home = std::max(max_dist_from_home, geo::distance_m(kHome, geo::LatLon{v.lat_deg, v.lon_deg}));
        max_alt = std::max(max_alt, static_cast<double>(v.alt_rel_m));
    }
    const VehicleState v = h.state(1);
    CHECK_FALSE(v.armed);          // finished: returned, landed and disarmed by itself
    CHECK(elapsed < 200.0);
    CHECK(v.alt_rel_m == doctest::Approx(0.0));
    CHECK(geo::distance_m(kHome, geo::LatLon{v.lat_deg, v.lon_deg}) < 1.5);
    CHECK(max_dist_from_home == doctest::Approx(std::sqrt(2.0) * 80.0).epsilon(0.05));  // reached the far corner
    CHECK(max_alt == doctest::Approx(15.0).epsilon(0.08));
    CHECK(h.reached == std::vector<std::uint16_t>{1, 2, 3, 4, 5});  // take-off, three waypoints, then the RTL item
    CHECK(h.saw_text("Mission: 1 Takeoff"));
    CHECK(h.saw_text("Mission: 5 RTL"));
    CHECK(h.saw_text("Land complete"));
    CHECK(v.mission_total == mission.size());
    CHECK(v.lost_count == 0);

    // Clearing removes it from the vehicle.
    h.mission_acks.clear();
    h.send(h.enc.mission_clear_all(1));
    REQUIRE(h.mission_acks.size() == 1);
    CHECK(h.mission_acks[0].type == MAV_MISSION_ACCEPTED);
    CHECK(h.world.vehicle(0).mission_size() == 0);
}

TEST_CASE("sim: a mission upload survives a lost item (vehicle re-requests)") {
    Harness h;
    h.world.add_vehicle(copter_config());
    h.run(1.0);
    std::vector<MissionItem> mission = square_mission();
    for (std::size_t i = 0; i < mission.size(); ++i) mission[i].seq = static_cast<std::uint16_t>(i);
    h.send(h.enc.mission_count(1, static_cast<std::uint16_t>(mission.size())));
    REQUIRE(h.requested.size() == 1);
    CHECK(h.requested[0] == 0);
    h.send(h.enc.mission_item(1, mission[0]));
    REQUIRE(h.requested.back() == 1);
    // Item 1 is "lost": the ground station stays silent and the vehicle asks again after a second.
    const std::size_t before = h.requested.size();
    h.run(1.3);
    REQUIRE(h.requested.size() == before + 1);
    CHECK(h.requested.back() == 1);
    // An out-of-order item is not accepted either; the vehicle repeats what it needs.
    h.send(h.enc.mission_item(1, mission[3]));
    CHECK(h.requested.back() == 1);
    for (std::uint16_t seq = 1; seq < mission.size(); ++seq) h.send(h.enc.mission_item(1, mission[seq]));
    REQUIRE(!h.mission_acks.empty());
    CHECK(h.mission_acks.back().type == MAV_MISSION_ACCEPTED);
    CHECK(h.world.vehicle(0).mission_size() == mission.size());
}

TEST_CASE("sim: return-to-launch climbs, comes home and lands") {
    Harness h;
    h.world.add_vehicle(copter_config());
    h.run(1.0);
    h.send(h.enc.set_mode(1, COPTER_MODE_GUIDED));
    h.send(h.enc.arm(1, true));
    h.send(h.enc.takeoff(1, 6.0f));
    h.run(6.0);
    const geo::LatLon target = geo::destination(kHome, 200.0, 70.0);
    h.send(h.enc.goto_position(1, target.lat, target.lon, 6.0f));
    h.run(18.0);
    CHECK(geo::distance_m(geo::LatLon{h.state(1).lat_deg, h.state(1).lon_deg}, target) < 1.5);
    h.send(h.enc.return_to_launch(1));
    REQUIRE(h.result_of(MAV_CMD_NAV_RETURN_TO_LAUNCH) == MAV_RESULT_ACCEPTED);
    h.run(5.0);
    CHECK(h.state(1).alt_rel_m > 12.0f);  // climbing to the 15 m return altitude before heading home
    double elapsed = 0.0;
    while (elapsed < 120.0 && h.state(1).armed) {
        h.run(1.0);
        elapsed += 1.0;
    }
    const VehicleState v = h.state(1);
    CHECK_FALSE(v.armed);
    CHECK(std::string(flight_mode_name(v.autopilot, v.mav_type, v.custom_mode)) == "RTL");
    CHECK(geo::distance_m(kHome, geo::LatLon{v.lat_deg, v.lon_deg}) < 1.5);
    CHECK(v.alt_rel_m == doctest::Approx(0.0));
}

TEST_CASE("sim: mixed fleet - a fixed-wing loiters while a copter is commanded independently") {
    Harness h;
    h.world.add_vehicle(copter_config(1));
    sim::SimConfig plane;
    plane.sysid = 2;
    plane.airframe = sim::Airframe::Plane;
    plane.home = kHome;
    plane.cruise_speed = 18.0f;
    plane.start_north_m = 250.0f;
    plane.start_east_m = -150.0f;
    h.world.add_vehicle(plane);
    h.run(3.0);
    REQUIRE(h.pipe.vehicles().count() == 2);

    const geo::LatLon centre = geo::from_local(kHome, geo::Vec2{-150.0, 250.0});
    double min_r = 1e9, max_r = 0.0;
    for (int i = 0; i < 60; ++i) {
        h.run(1.0);
        const VehicleState p = h.state(2);
        const double r = geo::distance_m(centre, geo::LatLon{p.lat_deg, p.lon_deg});
        min_r = std::min(min_r, r);
        max_r = std::max(max_r, r);
    }
    VehicleState p = h.state(2);
    CHECK(p.mav_type == MAV_TYPE_FIXED_WING);
    CHECK(p.armed);
    CHECK(std::string(flight_mode_name(p.autopilot, p.mav_type, p.custom_mode)) == "LOITER");
    CHECK(min_r > 75.0);   // holds the 90 m loiter radius
    CHECK(max_r < 105.0);
    CHECK(p.alt_rel_m == doctest::Approx(110.0).epsilon(0.03));
    CHECK(p.groundspeed == doctest::Approx(18.0).epsilon(0.01));
    CHECK(p.roll > 0.2f);  // banked into the clockwise turn

    // Commands addressed to the plane must not affect the copter and vice versa.
    const geo::LatLon new_centre = geo::destination(kHome, 90.0, 500.0);
    h.send(h.enc.reposition(2, new_centre.lat, new_centre.lon, 140.0f));
    CHECK(h.result_of(MAV_CMD_DO_REPOSITION) == MAV_RESULT_ACCEPTED);
    h.send(h.enc.set_mode(1, COPTER_MODE_GUIDED));
    h.send(h.enc.arm(1, true));
    h.send(h.enc.takeoff(1, 8.0f));
    h.run(90.0);
    p = h.state(2);
    CHECK(std::string(flight_mode_name(p.autopilot, p.mav_type, p.custom_mode)) == "GUIDED");
    CHECK(geo::distance_m(new_centre, geo::LatLon{p.lat_deg, p.lon_deg}) == doctest::Approx(90.0).epsilon(0.2));
    CHECK(p.alt_rel_m == doctest::Approx(140.0).epsilon(0.03));
    const VehicleState c = h.state(1);
    CHECK(c.armed);
    CHECK(c.alt_rel_m == doctest::Approx(8.0).epsilon(0.05));
    CHECK(geo::distance_m(kHome, geo::LatLon{c.lat_deg, c.lon_deg}) < 0.5);  // the copter did not move sideways

    h.send(h.enc.land(2));  // the simulated aircraft cannot land: reported, not silently ignored
    CHECK(h.result_of(MAV_CMD_NAV_LAND) == MAV_RESULT_UNSUPPORTED);
    h.send(h.enc.return_to_launch(2));
    h.run(90.0);
    p = h.state(2);
    CHECK(std::string(flight_mode_name(p.autopilot, p.mav_type, p.custom_mode)) == "RTL");
    CHECK(geo::distance_m(kHome, geo::LatLon{p.lat_deg, p.lon_deg}) == doctest::Approx(90.0).epsilon(0.2));
    CHECK(h.state(1).lost_count == 0);
    CHECK(h.state(2).lost_count == 0);
    CHECK(h.pipe.stats().crc_errors == 0);
}

TEST_CASE("sim: runs are deterministic for a given seed") {
    const auto fly = [](std::uint32_t seed) {
        sim::SimWorld world;
        sim::SimConfig c = copter_config();
        c.seed = seed;
        world.add_vehicle(c);
        std::vector<std::uint8_t> all, chunk;
        for (int i = 0; i < 500; ++i) {
            world.step(0.02);
            world.drain(chunk);
            all.insert(all.end(), chunk.begin(), chunk.end());
        }
        return all;
    };
    const auto a = fly(42), b = fly(42), c = fly(43);
    CHECK(a == b);
    CHECK(a != c);
    CHECK(a.size() > 10000);
}
