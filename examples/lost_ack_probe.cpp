// lost_ack_probe: what does an autopilot do when the final MISSION_ACK of an upload is lost?
//
//   lost_ack_probe tcp:127.0.0.1:5760 --confirm-upload
//
// Uploads a small mission, throws away the first MISSION_ACK the vehicle sends (as a lossy radio
// link would) and prints the exchange while te::gcs::MissionTransfer recovers. The protocol's
// retransmission rule makes the ground station repeat the last item; vehicles differ in how they
// answer that, see docs/sitl-acceptance.md.
//
// It replaces the mission stored on the vehicle, so it asks for --confirm-upload. It never arms.

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "net.hpp"
#include "te/gcs/mission_transfer.hpp"
#include "te/mavlink/mavlink.hpp"

using namespace te;
using namespace te::mavlink;

int main(int argc, char** argv) {
    std::string spec;
    bool confirmed = false;
    int target = 1;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--confirm-upload") {
            confirmed = true;
        } else if (a == "--target" && i + 1 < argc) {
            target = std::atoi(argv[++i]);
        } else if (!a.empty() && a[0] != '-') {
            spec = a;
        } else {
            spec.clear();
            break;
        }
    }
    if (spec.empty() || !confirmed) {
        std::printf("usage: lost_ack_probe tcp:HOST:PORT|udp:PORT --confirm-upload [--target SYSID]\n"
                    "This replaces the mission stored on the vehicle. Use it with a simulator.\n");
        return 2;
    }

    net::Link link;
    if (!link.open(spec)) {
        std::printf("cannot open %s: %s\n", spec.c_str(), link.error().c_str());
        return 1;
    }

    gcs::CommandEncoder enc;
    Parser parser;
    gcs::MissionTransfer transfer(enc, [&](const gcs::Bytes& bytes) {
        std::uint32_t msgid = 0;  // every frame the encoder emits is MAVLink 2: the id is bytes 7..9
        if (bytes.size() >= 10) msgid = bytes[7] | (static_cast<std::uint32_t>(bytes[8]) << 8) | (static_cast<std::uint32_t>(bytes[9]) << 16);
        const MsgEntry* entry = find_msg_entry(msgid);
        std::printf("   GCS     -> %s\n", entry != nullptr ? entry->name : "?");
        link.write(bytes);
    });

    // Item 0 is the home position by ArduPilot convention. Deliberately awkward values, so that the
    // read-back comparison has something to get wrong.
    std::vector<MissionItem> mission = {MissionItem::waypoint(17.5110, 78.2752, 0.0f), MissionItem::takeoff(12.34f)};
    for (int i = 0; i < 6; ++i) {
        mission.push_back(MissionItem::waypoint(17.5110 + 0.000123 * (i + 1), 78.2752 + 0.000077 * i, 17.77f + static_cast<float>(i),
                                                static_cast<float>(i % 3)));
    }
    mission.push_back(MissionItem::return_to_launch());

    const auto t0 = std::chrono::steady_clock::now();
    const auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };

    int acks_to_drop = 1;
    double last_heartbeat = -1.0;
    bool started = false;
    std::uint8_t buf[2048];
    while (now() < 20.0) {
        if (now() - last_heartbeat > 1.0) {
            last_heartbeat = now();
            link.write(enc.heartbeat());
        }
        if (!started && now() > 0.5) {
            started = true;
            std::printf("uploading %zu items to vehicle %d\n", mission.size(), target);
            transfer.start_upload(static_cast<std::uint8_t>(target), mission, now());
        }
        const int n = link.read(buf, sizeof(buf), 20);
        if (n < 0) break;
        if (n > 0) {
            parser.feed(buf, static_cast<std::size_t>(n), [&](const FrameView& view) {
                switch (view.msgid) {
                    case MissionAck::kId:
                    case MissionRequest::kId:
                    case MissionRequestInt::kId:
                    case MissionCount::kId:
                    case MissionItemInt::kId:
                        break;
                    default:
                        return;
                }
                Frame frame{};
                view.copy_to(frame);
                if (view.msgid == MissionAck::kId) {
                    MissionAck ack;
                    if (!decode(frame, ack)) return;
                    if (acks_to_drop > 0) {
                        --acks_to_drop;
                        std::printf("   vehicle -> MISSION_ACK type %u      ** dropped on purpose **\n", static_cast<unsigned>(ack.type));
                        return;
                    }
                    std::printf("   vehicle -> MISSION_ACK type %u%s\n", static_cast<unsigned>(ack.type),
                                ack.type == MAV_MISSION_ERROR ? " (MAV_MISSION_ERROR)" : "");
                }
                transfer.on_frame(frame, now());
            });
        }
        transfer.tick(now());
        if (started && !transfer.busy()) break;
    }

    const bool done = transfer.state() == gcs::MissionTransfer::State::Done;
    if (done) {
        std::printf("result: DONE in %.2f s, the mission stored on the vehicle is identical to the one sent\n", now());
    } else {
        std::printf("result: FAILED after %.2f s: %s\n", now(), transfer.error());
    }
    return done ? 0 : 1;
}
