// MissionTransfer: the mission protocol state machine against the simulator, including a lossy
// link in both directions, a silent vehicle and protocol violations.

#include <cstdint>
#include <vector>

#include "doctest.h"
#include "te/gcs/mission_transfer.hpp"
#include "te/mavlink/mavlink.hpp"
#include "te/sim/sim_vehicle.hpp"
#include "test_util.hpp"

using namespace te;
using namespace te::mavlink;

namespace {

/// GCS <-> simulated vehicle with independent, deterministic frame loss in each direction.
struct LossyLink {
    sim::SimWorld world;
    gcs::CommandEncoder enc;
    gcs::MissionTransfer transfer;
    Parser from_vehicle;
    testutil::Rng rng{42};
    std::uint32_t loss_pct_up = 0;    // GCS -> vehicle
    std::uint32_t loss_pct_down = 0;  // vehicle -> GCS
    int drop_acks = 0;                // additionally swallow this many MISSION_ACKs from the vehicle
    double now = 0.0;
    int sent = 0, dropped_up = 0, dropped_down = 0;
    std::vector<std::uint32_t> sent_ids;
    std::vector<std::uint8_t> buf;

    LossyLink()
        : transfer(enc, [this](const gcs::Bytes& bytes) {
              ++sent;
              sent_ids.push_back(static_cast<std::uint32_t>(bytes[7]) | (static_cast<std::uint32_t>(bytes[8]) << 8));
              if (rng.below(100) < loss_pct_up) {
                  ++dropped_up;
                  return;
              }
              world.feed(bytes.data(), bytes.size());
          }) {}

    void pump() {
        world.drain(buf);
        from_vehicle.feed(buf.data(), buf.size(), [this](const FrameView& v) {
            const bool protocol = v.msgid == MissionRequestInt::kId || v.msgid == MissionRequest::kId ||
                                  v.msgid == MissionAck::kId || v.msgid == MissionCount::kId ||
                                  v.msgid == MissionItemInt::kId;
            if (protocol && rng.below(100) < loss_pct_down) {
                ++dropped_down;
                return;
            }
            if (v.msgid == MissionAck::kId && drop_acks > 0) {
                --drop_acks;
                ++dropped_down;
                return;
            }
            Frame f{};
            v.copy_to(f);
            transfer.on_frame(f, now);
        });
    }

    /// Runs until the transfer leaves the busy state (or the time limit expires).
    void run(double limit_s) {
        const double dt = 0.02;
        const double end = now + limit_s;
        pump();
        while (transfer.busy() && now < end) {
            world.step(dt);
            now += dt;
            pump();
            transfer.tick(now);
            pump();
        }
    }
};

std::vector<MissionItem> sample_mission(std::size_t waypoints) {
    std::vector<MissionItem> m;
    m.push_back(MissionItem::waypoint(17.5110, 78.2752, 0.0f));  // item 0: home
    m.push_back(MissionItem::takeoff(20.0f));
    for (std::size_t i = 0; i < waypoints; ++i) {
        m.push_back(MissionItem::waypoint(17.5110 + 0.0002 * static_cast<double>(i + 1), 78.2752 + 0.0001 * static_cast<double>(i),
                                          20.0f + static_cast<float>(i), static_cast<float>(i % 3)));
    }
    m.push_back(MissionItem::return_to_launch());
    return m;
}

}  // namespace

TEST_CASE("mission transfer: upload then download over a clean link") {
    LossyLink link;
    link.world.add_vehicle(sim::SimConfig{});
    const auto mission = sample_mission(8);

    CHECK(link.transfer.state() == gcs::MissionTransfer::State::Idle);
    link.transfer.start_upload(1, mission, link.now);
    CHECK(link.transfer.busy());
    link.run(5.0);
    CHECK(link.transfer.state() == gcs::MissionTransfer::State::Done);
    CHECK(link.transfer.progress() == doctest::Approx(1.0));
    CHECK(link.world.vehicle(0).mission_size() == mission.size());
    CHECK(link.sent == 1 + static_cast<int>(mission.size()));  // MISSION_COUNT + one item each, no retries

    link.transfer.start_download(1, link.now);
    link.run(5.0);
    REQUIRE(link.transfer.state() == gcs::MissionTransfer::State::Done);
    const auto& got = link.transfer.items();
    REQUIRE(got.size() == mission.size());
    for (std::size_t i = 0; i < got.size(); ++i) {
        CHECK(got[i].seq == i);
        CHECK(got[i].command == mission[i].command);
        CHECK(got[i].z == mission[i].z);
        CHECK(got[i].param1 == mission[i].param1);
        if (i != 0) {  // item 0 is replaced by the vehicle's home position
            CHECK(got[i].x == mission[i].x);
            CHECK(got[i].y == mission[i].y);
        }
    }
    CHECK(link.sent_ids.back() == MissionAck::kId);  // a download ends with our acknowledgement
}

TEST_CASE("mission transfer: a lost final acknowledgement is resolved, ArduPilot and PX4 style") {
    const auto mission = sample_mission(4);
    const auto ids = [](const LossyLink& link, std::size_t from) {
        return std::vector<std::uint32_t>(link.sent_ids.begin() + static_cast<std::ptrdiff_t>(from), link.sent_ids.end());
    };

    SUBCASE("ArduPilot answers the repeated item with an error: the mission is read back and compared") {
        LossyLink link;
        link.world.add_vehicle(sim::SimConfig{});
        link.drop_acks = 1;  // exactly the final MISSION_ACK disappears
        link.transfer.start_upload(1, mission, link.now);
        link.run(30.0);
        REQUIRE(link.transfer.state() == gcs::MissionTransfer::State::Done);
        CHECK(link.world.vehicle(0).mission_size() == mission.size());
        // MISSION_COUNT, the items, the repeated final item, then the read-back and our ACK.
        std::vector<std::uint32_t> expected = {MissionCount::kId};
        for (std::size_t i = 0; i < mission.size(); ++i) expected.push_back(MissionItemInt::kId);
        expected.push_back(MissionItemInt::kId);
        expected.push_back(MissionRequestList::kId);
        for (std::size_t i = 0; i < mission.size(); ++i) expected.push_back(MissionRequestInt::kId);
        expected.push_back(MissionAck::kId);
        CHECK(ids(link, 0) == expected);
        CHECK(link.transfer.items().size() == mission.size());  // items() still is the uploaded mission
    }

    SUBCASE("PX4 acknowledges the repeated item again: no read-back needed") {
        LossyLink link;
        sim::SimConfig cfg;
        cfg.reack_repeated_final_item = true;
        link.world.add_vehicle(cfg);
        link.drop_acks = 1;
        link.transfer.start_upload(1, mission, link.now);
        link.run(30.0);
        REQUIRE(link.transfer.state() == gcs::MissionTransfer::State::Done);
        CHECK(link.sent == 1 + static_cast<int>(mission.size()) + 1);  // one repeated item, nothing else
    }

    SUBCASE("a read-back that differs is a failure, never a silent success") {
        std::vector<MissionItem> other = mission;
        other[2].x += 100;
        CHECK_FALSE(gcs::MissionTransfer::same_mission(mission, other));
        other = mission;
        other.pop_back();
        CHECK_FALSE(gcs::MissionTransfer::same_mission(mission, other));
        other = mission;
        other[0].x += 12345;   // item 0 is the vehicle's home: ignored
        other[3].z += 0.004f;  // centimetre rounding: ignored
        CHECK(gcs::MissionTransfer::same_mission(mission, other));
    }
}

// The mission protocol tolerates loss by re-requesting, but the vehicle gives up after a bounded
// number of attempts (as ArduPilot does), so under heavy loss a single transfer may legitimately
// fail. What must always hold:
//   * a transfer never hangs: it ends in Done or Failed within its timeouts,
//   * Done is only ever reported when the vehicle really holds the identical mission,
//   * simply starting again (what an operator or the application does) eventually succeeds.
TEST_CASE("mission transfer: lossy link in both directions") {
    for (std::uint32_t loss : {10u, 30u}) {
        int total_attempts = 0;
        for (std::uint64_t seed = 1; seed <= 20; ++seed) {
            CAPTURE(loss);
            CAPTURE(seed);
            LossyLink link;
            link.rng = testutil::Rng(seed * 7919);
            link.world.add_vehicle(sim::SimConfig{});
            link.loss_pct_up = loss;
            link.loss_pct_down = loss;
            const auto mission = sample_mission(25);

            bool uploaded = false;
            for (int attempt = 0; attempt < 12 && !uploaded; ++attempt) {
                ++total_attempts;
                link.transfer.start_upload(1, mission, link.now);
                link.run(300.0);
                REQUIRE_FALSE(link.transfer.busy());  // never hangs
                uploaded = link.transfer.state() == gcs::MissionTransfer::State::Done;
                if (uploaded) REQUIRE(link.world.vehicle(0).mission_size() == mission.size());
            }
            REQUIRE(uploaded);

            bool downloaded = false;
            for (int attempt = 0; attempt < 12 && !downloaded; ++attempt) {
                link.transfer.start_download(1, link.now);
                link.run(300.0);
                REQUIRE_FALSE(link.transfer.busy());
                downloaded = link.transfer.state() == gcs::MissionTransfer::State::Done;
            }
            REQUIRE(downloaded);
            REQUIRE(link.transfer.items().size() == mission.size());
            bool same = true;
            for (std::size_t i = 1; i < mission.size(); ++i) {
                const MissionItem& a = link.transfer.items()[i];
                const MissionItem& b = mission[i];
                same = same && a.command == b.command && a.x == b.x && a.y == b.y && a.z == b.z && a.param1 == b.param1;
            }
            CHECK(same);  // what came back is exactly what was sent, despite the losses
            CHECK(link.dropped_up > 0);
            CHECK(link.dropped_down > 0);
        }
        MESSAGE("loss " << loss << " %: " << total_attempts << " upload attempts for 20 missions");
    }
}

TEST_CASE("mission transfer: gives up on a silent vehicle after bounded retries") {
    LossyLink link;  // no vehicle in the world: nobody answers
    gcs::MissionTransfer::Timing timing;
    timing.retry_s = 0.5;
    timing.max_retries = 3;
    link.transfer.set_timing(timing);

    link.transfer.start_upload(1, sample_mission(3), link.now);
    link.run(30.0);
    CHECK(link.transfer.state() == gcs::MissionTransfer::State::Failed);
    CHECK(std::string(link.transfer.error()) == "no response to MISSION_COUNT");
    CHECK(link.sent == 1 + 3);  // the original MISSION_COUNT plus three retries
    CHECK(link.now < 3.0);

    link.sent = 0;
    link.transfer.start_download(1, link.now);
    link.run(30.0);
    CHECK(link.transfer.state() == gcs::MissionTransfer::State::Failed);
    CHECK(std::string(link.transfer.error()) == "no response to MISSION_REQUEST_LIST");
    CHECK(link.sent == 1 + 3);
}

TEST_CASE("mission transfer: rejection, foreign frames and cancel") {
    gcs::CommandEncoder enc;
    std::vector<gcs::Bytes> sent;
    gcs::MissionTransfer transfer(enc, [&](const gcs::Bytes& b) { sent.push_back(b); });

    auto frame_from = [](std::uint8_t sysid, const std::vector<std::uint8_t>& bytes) {
        (void)sysid;
        Frame f{};
        Parser p;
        p.feed(bytes.data(), bytes.size(), [&](const FrameView& v) { v.copy_to(f); });
        return f;
    };

    transfer.start_upload(1, sample_mission(2), 0.0);
    REQUIRE(sent.size() == 1);

    // A request from a different vehicle must not be answered.
    MissionRequestInt req;
    req.target_system = 255;
    req.seq = 0;
    transfer.on_frame(frame_from(2, testutil::pack(req, 2, 1)), 0.1);
    CHECK(sent.size() == 1);

    // A request addressed to a different ground station must not be answered either.
    req.target_system = 250;
    transfer.on_frame(frame_from(1, testutil::pack(req, 1, 1)), 0.1);
    CHECK(sent.size() == 1);

    // The deprecated MISSION_REQUEST is answered with MISSION_ITEM_INT.
    MissionRequest old_req;
    old_req.target_system = 255;
    old_req.seq = 0;
    transfer.on_frame(frame_from(1, testutil::pack(old_req, 1, 1)), 0.2);
    REQUIRE(sent.size() == 2);
    CHECK((static_cast<std::uint32_t>(sent[1][7]) | (static_cast<std::uint32_t>(sent[1][8]) << 8)) == MissionItemInt::kId);

    // The vehicle rejects the mission.
    MissionAck nack;
    nack.target_system = 255;
    nack.type = static_cast<std::uint8_t>(MAV_MISSION_NO_SPACE);
    transfer.on_frame(frame_from(1, testutil::pack(nack, 1, 1)), 0.3);
    CHECK(transfer.state() == gcs::MissionTransfer::State::Failed);
    CHECK(transfer.result() == MAV_MISSION_NO_SPACE);

    // The final MISSION_ACK is lost: the last item is repeated until the vehicle answers.
    {
        gcs::MissionTransfer::Timing timing;
        timing.retry_s = 0.5;
        timing.max_retries = 2;
        transfer.set_timing(timing);
        sent.clear();
        const auto mission = sample_mission(0);  // home, take-off, RTL
        transfer.start_upload(1, mission, 10.0);
        req.target_system = 255;
        for (std::uint16_t seq = 0; seq < mission.size(); ++seq) {
            req.seq = seq;
            transfer.on_frame(frame_from(1, testutil::pack(req, 1, 1)), 10.0);
        }
        REQUIRE(sent.size() == 1 + mission.size());
        transfer.tick(10.3);
        CHECK(sent.size() == 1 + mission.size());  // not yet
        transfer.tick(10.6);
        REQUIRE(sent.size() == 2 + mission.size());  // last item repeated
        CHECK(sent.back() != sent[sent.size() - 3]);
        transfer.tick(11.2);
        CHECK(sent.size() == 3 + mission.size());
        CHECK(transfer.busy());
        transfer.tick(11.8);  // retries exhausted
        CHECK(transfer.state() == gcs::MissionTransfer::State::Failed);
        CHECK(std::string(transfer.error()) == "no acknowledgement after the last item");

        // ... an error in reply to the repeat starts a read-back instead of failing outright ...
        transfer.start_upload(1, mission, 15.0);
        for (std::uint16_t seq = 0; seq < mission.size(); ++seq) {
            req.seq = seq;
            transfer.on_frame(frame_from(1, testutil::pack(req, 1, 1)), 15.0);
        }
        transfer.tick(15.6);  // repeat of the final item
        MissionAck err;
        err.target_system = 255;
        err.type = static_cast<std::uint8_t>(MAV_MISSION_ERROR);
        sent.clear();
        transfer.on_frame(frame_from(1, testutil::pack(err, 1, 1)), 15.7);
        CHECK(transfer.busy());
        CHECK(transfer.verifying());
        REQUIRE(sent.size() == 1);
        CHECK((static_cast<std::uint32_t>(sent[0][7]) | (static_cast<std::uint32_t>(sent[0][8]) << 8)) == MissionRequestList::kId);
        // ... and a vehicle that turns out to hold a different mission makes the upload fail.
        MissionCount count;
        count.target_system = 255;
        count.count = static_cast<std::uint16_t>(mission.size() + 1);
        transfer.on_frame(frame_from(1, testutil::pack(count, 1, 1)), 15.8);
        for (std::uint16_t seq = 0; seq < count.count; ++seq) {
            MissionItemInt item;
            item.target_system = 255;
            item.seq = seq;
            item.command = static_cast<std::uint16_t>(MAV_CMD_NAV_WAYPOINT);
            transfer.on_frame(frame_from(1, testutil::pack(item, 1, 1)), 15.9);
        }
        CHECK(transfer.state() == gcs::MissionTransfer::State::Failed);
        CHECK(std::string(transfer.error()).find("differs") != std::string::npos);

        // ... and when the acknowledgement does arrive after a repeat, the upload succeeds.
        transfer.start_upload(1, mission, 20.0);
        for (std::uint16_t seq = 0; seq < mission.size(); ++seq) {
            req.seq = seq;
            transfer.on_frame(frame_from(1, testutil::pack(req, 1, 1)), 20.0);
        }
        transfer.tick(20.6);
        MissionAck ok;
        ok.target_system = 255;
        ok.type = static_cast<std::uint8_t>(MAV_MISSION_ACCEPTED);
        transfer.on_frame(frame_from(1, testutil::pack(ok, 1, 1)), 20.7);
        CHECK(transfer.state() == gcs::MissionTransfer::State::Done);
        transfer.set_timing(gcs::MissionTransfer::Timing{});
    }

    // A request for an item that does not exist aborts the upload.
    transfer.start_upload(1, sample_mission(2), 1.0);
    req.target_system = 255;
    req.seq = 99;
    transfer.on_frame(frame_from(1, testutil::pack(req, 1, 1)), 1.1);
    CHECK(transfer.state() == gcs::MissionTransfer::State::Failed);

    transfer.start_download(1, 2.0);
    CHECK(transfer.busy());
    transfer.cancel();
    CHECK(transfer.state() == gcs::MissionTransfer::State::Failed);
    CHECK(std::string(transfer.error()) == "cancelled");
}
