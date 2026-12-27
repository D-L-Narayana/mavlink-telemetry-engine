// fly_mission: a complete autonomous flight, driven by the same ground-station code against
// either the built-in simulator or a real autopilot.
//
//   fly_mission                                   built-in simulator, 20x real time, no network
//   fly_mission --speed 50 --tlog flight.tlog     faster, and record a telemetry log
//   fly_mission --connect tcp:127.0.0.1:5760 --confirm-fly
//                                                 ArduPilot SITL (the script ARMS and FLIES the
//                                                 vehicle, hence the explicit confirmation flag)
//
// What it does, as an operator would: wait for the vehicle, plan a lawn-mower survey over a
// polygon, upload it with the mission protocol, read it back and compare, arm, start the
// mission, monitor it, and report the result. Telemetry flows through the threaded Pipeline;
// this thread only reads lock-free snapshots and handles the rare command/ack traffic.

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "net.hpp"
#include "te/geo.hpp"
#include "te/gcs/command_encoder.hpp"
#include "te/gcs/mission_transfer.hpp"
#include "te/mavlink/mavlink.hpp"
#include "te/pipeline.hpp"
#include "te/sim/sim_vehicle.hpp"

using namespace te;
using namespace te::mavlink;

namespace {

struct Options {
    double speed = 20.0;
    std::string tlog;
    std::string connect;
    bool confirm_fly = false;
    bool quiet = false;
    int target = 1;
};

[[noreturn]] void usage(int code) {
    std::printf("usage: fly_mission [--speed N] [--tlog FILE] [--quiet]\n"
                "       fly_mission --connect tcp:HOST:PORT|udp:PORT --confirm-fly [--target SYSID] [--tlog FILE]\n");
    std::exit(code);
}

Options parse_args(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--speed" && i + 1 < argc) {
            o.speed = std::atof(argv[++i]);
        } else if (a == "--tlog" && i + 1 < argc) {
            o.tlog = argv[++i];
        } else if (a == "--connect" && i + 1 < argc) {
            o.connect = argv[++i];
        } else if (a == "--target" && i + 1 < argc) {
            o.target = std::atoi(argv[++i]);
        } else if (a == "--confirm-fly") {
            o.confirm_fly = true;
        } else if (a == "--quiet") {
            o.quiet = true;
        } else {
            usage(a == "--help" ? 0 : 2);
        }
    }
    if (o.speed <= 0.0) o.speed = 1.0;
    return o;
}

/// What the script needs from a link: send bytes, tell the time, stop.
class Transport {
public:
    virtual ~Transport() = default;
    virtual void start() = 0;
    virtual void stop() = 0;
    virtual void send(const gcs::Bytes& bytes) = 0;
    /// Seconds on the vehicle's time base (simulated seconds for the simulator, wall clock otherwise).
    virtual double time() const = 0;
    virtual bool alive() const { return true; }
};

/// The built-in simulator on its own thread. Uplink bytes are queued under a mutex (commands
/// are rare); downlink telemetry goes straight into the pipeline.
class SimTransport final : public Transport {
public:
    SimTransport(Pipeline& pipeline, double speed) : pipeline_(pipeline), speed_(speed) {
        sim::SimConfig copter;
        copter.sysid = 1;
        world_.add_vehicle(copter);
        sim::SimConfig plane;  // a second vehicle on the same link, to show fleet handling
        plane.sysid = 2;
        plane.airframe = sim::Airframe::Plane;
        plane.start_north_m = 350.0f;
        plane.start_east_m = -200.0f;
        world_.add_vehicle(plane);
    }
    ~SimTransport() override { stop(); }

    void start() override {
        thread_ = std::thread([this] { run(); });
    }
    void stop() override {
        stop_.store(true);
        if (thread_.joinable()) thread_.join();
    }
    void send(const gcs::Bytes& bytes) override {
        std::lock_guard<std::mutex> lock(m_);
        uplink_.insert(uplink_.end(), bytes.begin(), bytes.end());
    }
    double time() const override { return sim_time_.load(); }

private:
    void run() {
        const double dt = 0.02;  // 50 Hz of simulated time
        std::vector<std::uint8_t> out, up;
        const auto t0 = std::chrono::steady_clock::now();
        double t = 0.0;
        while (!stop_.load()) {
            // Step until simulated time has caught up with wall time x speed. Working from the clock
            // (instead of sleeping a fixed period per step) keeps the speed-up exact even where the
            // OS timer is coarse, e.g. the default 15.6 ms tick on Windows.
            const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            const double target = wall * speed_;
            for (int burst = 0; t < target && burst < 25; ++burst) {
                {
                    std::lock_guard<std::mutex> lock(m_);
                    up.swap(uplink_);
                }
                if (!up.empty()) {
                    world_.feed(up.data(), up.size());
                    up.clear();
                }
                world_.step(dt);
                t += dt;
                world_.drain(out);
                if (!out.empty()) pipeline_.push(out.data(), out.size());
            }
            sim_time_.store(t);
            std::this_thread::sleep_for(std::chrono::microseconds(500));
        }
    }

    Pipeline& pipeline_;
    double speed_;
    sim::SimWorld world_;
    std::mutex m_;
    std::vector<std::uint8_t> uplink_;
    std::atomic<bool> stop_{false};
    std::atomic<double> sim_time_{0.0};
    std::thread thread_;
};

/// A real link (TCP/UDP). The receive thread reads from the socket directly into pipeline chunks.
class NetTransport final : public Transport {
public:
    NetTransport(Pipeline& pipeline, net::Link& link) : pipeline_(pipeline), link_(link) {}
    ~NetTransport() override { stop(); }

    void start() override {
        t0_ = std::chrono::steady_clock::now();
        thread_ = std::thread([this] { run(); });
    }
    void stop() override {
        stop_.store(true);
        if (thread_.joinable()) thread_.join();
    }
    void send(const gcs::Bytes& bytes) override {
        std::lock_guard<std::mutex> lock(m_);  // one writer at a time
        link_.write(bytes);
    }
    double time() const override {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count();
    }
    bool alive() const override { return alive_.load(); }

private:
    void run() {
        std::uint8_t scratch[2048];
        while (!stop_.load()) {
            Chunk* chunk = pipeline_.begin_chunk();
            const int n = link_.read(chunk ? chunk->data : scratch, chunk ? Chunk::kCapacity : sizeof(scratch), 50);
            if (n < 0) {
                alive_.store(false);
                return;
            }
            if (n == 0) continue;
            if (chunk) {
                pipeline_.commit_chunk(static_cast<std::size_t>(n));
            } else {
                pipeline_.count_drop(static_cast<std::size_t>(n));
            }
        }
    }

    Pipeline& pipeline_;
    net::Link& link_;
    std::mutex m_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> alive_{true};
    std::chrono::steady_clock::time_point t0_;
    std::thread thread_;
};

/// Events that arrive on the dispatcher thread and are consumed by the main thread.
struct Inbox {
    std::mutex m;
    std::vector<Frame> mission_frames;  // for MissionTransfer
    std::vector<std::string> texts;     // STATUSTEXT
    std::vector<CommandAck> acks;
    std::vector<std::uint16_t> reached;
};

}  // namespace

int main(int argc, char** argv) {
    const Options opt = parse_args(argc, argv);
    const bool remote = !opt.connect.empty();
    if (remote && !opt.confirm_fly) {
        std::printf("--connect makes this program ARM the vehicle and FLY a mission.\n"
                    "Use it with a simulator (ArduPilot SITL) and pass --confirm-fly to proceed.\n");
        return 2;
    }
    const std::uint8_t target = static_cast<std::uint8_t>(opt.target);

    PipelineConfig cfg;
    cfg.tlog_path = opt.tlog;
    Pipeline pipeline(cfg);
    Inbox inbox;
    pipeline.subscribe([&inbox, target](const Frame& f) {
        if (f.sysid != target) return;  // other vehicles on the link are tracked but not commanded
        switch (f.msgid) {
            case Statustext::kId: {
                Statustext m;
                if (decode(f, m)) {
                    std::lock_guard<std::mutex> lock(inbox.m);
                    inbox.texts.push_back(m.text_str());
                }
                break;
            }
            case CommandAck::kId: {
                CommandAck m;
                if (decode(f, m)) {
                    std::lock_guard<std::mutex> lock(inbox.m);
                    inbox.acks.push_back(m);
                }
                break;
            }
            case MissionItemReached::kId: {
                MissionItemReached m;
                if (decode(f, m)) {
                    std::lock_guard<std::mutex> lock(inbox.m);
                    inbox.reached.push_back(m.seq);
                }
                break;
            }
            case MissionRequestInt::kId:
            case MissionRequest::kId:
            case MissionAck::kId:
            case MissionCount::kId:
            case MissionItemInt::kId: {
                std::lock_guard<std::mutex> lock(inbox.m);
                inbox.mission_frames.push_back(f);
                break;
            }
            default:
                break;
        }
    });
    pipeline.start();

    net::Link socket;
    std::unique_ptr<Transport> link;
    if (remote) {
        if (!socket.open(opt.connect)) {
            std::printf("cannot open %s: %s\n", opt.connect.c_str(), socket.error().c_str());
            return 1;
        }
        link = std::make_unique<NetTransport>(pipeline, socket);
    } else {
        link = std::make_unique<SimTransport>(pipeline, opt.speed);
    }
    gcs::CommandEncoder enc;
    gcs::MissionTransfer transfer(enc, [&link](const gcs::Bytes& b) { link->send(b); });
    link->start();

    const auto vehicle = [&pipeline, target]() {
        const int idx = pipeline.vehicles().index_of(target);
        return idx >= 0 ? pipeline.vehicles().snapshot(static_cast<std::size_t>(idx)) : VehicleState{};
    };
    const auto say = [&](const char* what) {
        if (!opt.quiet) std::printf("[%7.1f s] %s\n", link->time(), what);
    };
    std::size_t texts_printed = 0, acks_seen = 0;
    std::uint16_t last_reached = 0;
    double max_alt = 0.0, distance = 0.0, next_heartbeat = 0.0;
    geo::LatLon last_pos{};
    bool have_pos = false, streams_requested = false;

    // One iteration of the ground station's main loop.
    const auto service = [&] {
        const double now = link->time();
        if (remote && now >= next_heartbeat) {  // announce ourselves at 1 Hz; ask for telemetry once
            next_heartbeat = now + 1.0;
            link->send(enc.heartbeat());
            const VehicleState v = vehicle();
            if (v.has(VehicleState::kHeartbeat)) {
                if (!streams_requested) {
                    streams_requested = true;
                    link->send(enc.request_data_stream(target, MAV_DATA_STREAM_ALL, 4));
                    link->send(enc.request_data_stream(target, MAV_DATA_STREAM_EXTRA1, 10));
                    link->send(enc.request_data_stream(target, MAV_DATA_STREAM_POSITION, 5));
                }
                if (!v.has(VehicleState::kHome)) link->send(enc.request_message(target, HomePosition::kId));
            }
        }
        std::vector<Frame> frames;
        {
            std::lock_guard<std::mutex> lock(inbox.m);
            frames.swap(inbox.mission_frames);
            for (; texts_printed < inbox.texts.size(); ++texts_printed) {
                if (!opt.quiet) std::printf("[%7.1f s]   vehicle: %s\n", now, inbox.texts[texts_printed].c_str());
            }
            if (!inbox.reached.empty()) last_reached = inbox.reached.back();
        }
        for (const Frame& f : frames) transfer.on_frame(f, now);
        transfer.tick(now);
        const VehicleState v = vehicle();
        if (v.has(VehicleState::kPosition)) {
            const geo::LatLon p{v.lat_deg, v.lon_deg};
            if (have_pos) distance += geo::distance_m(last_pos, p);
            last_pos = p;
            have_pos = true;
            if (v.alt_rel_m > max_alt) max_alt = v.alt_rel_m;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    };
    // Runs the loop until `done()` or until `timeout_s` seconds (link time) have passed.
    const auto wait_for = [&](double timeout_s, const std::function<bool()>& done) {
        const double end = link->time() + timeout_s;
        while (link->time() < end && link->alive()) {
            service();
            if (done()) return true;
        }
        return false;
    };
    // Result of the newest COMMAND_ACK for `command` that arrived after this call started, or -1.
    const auto wait_ack = [&](std::uint16_t command, double timeout_s) {
        int result = -1;
        wait_for(timeout_s, [&] {
            std::lock_guard<std::mutex> lock(inbox.m);
            for (; acks_seen < inbox.acks.size(); ++acks_seen) {
                if (inbox.acks[acks_seen].command == command) result = inbox.acks[acks_seen].result;
            }
            return result >= 0;
        });
        return result;
    };
    const auto fail = [&](const char* why) {
        std::printf("FAILED: %s\n", why);
        link->stop();
        pipeline.stop();
        return 1;
    };

    // 1. Wait for the vehicle to appear with a position and a home location.
    if (!wait_for(remote ? 90.0 : 10.0, [&] {
            const VehicleState v = vehicle();
            return v.has(VehicleState::kHeartbeat) && v.has(VehicleState::kPosition) && v.has(VehicleState::kHome) &&
                   (v.home_lat_deg != 0.0 || v.home_lon_deg != 0.0);
        })) {
        return fail("the vehicle did not come online with a home position");
    }
    const VehicleState start = vehicle();
    if (!opt.quiet) {
        std::printf("[%7.1f s] vehicle %u online: %s, autopilot %u, mode %s, %u satellites, battery %d %%\n", link->time(),
                    start.sysid, is_multirotor(start.mav_type) ? "multirotor" : "fixed wing", start.autopilot,
                    flight_mode_name(start.autopilot, start.mav_type, start.custom_mode), start.satellites,
                    start.battery_remaining);
    }
    if (!is_multirotor(start.mav_type)) return fail("this script flies a multirotor");

    // 2. Plan: a lawn-mower survey over a field north-east of home.
    const geo::LatLon home{start.home_lat_deg, start.home_lon_deg};
    const std::vector<geo::LatLon> field = {
        geo::from_local(home, {40.0, 40.0}),
        geo::from_local(home, {220.0, 60.0}),
        geo::from_local(home, {240.0, 190.0}),
        geo::from_local(home, {30.0, 170.0}),
    };
    geo::SurveyParams survey;
    survey.spacing_m = 30.0;
    survey.angle_deg = 90.0;
    const std::vector<geo::LatLon> track = geo::survey_grid(field, survey);
    std::vector<MissionItem> mission;
    mission.push_back(MissionItem::waypoint(home.lat, home.lon, 0.0f));  // item 0: home (ArduPilot convention)
    mission.push_back(MissionItem::takeoff(25.0f));
    for (const geo::LatLon& p : track) mission.push_back(MissionItem::waypoint(p.lat, p.lon, 25.0f));
    mission.push_back(MissionItem::return_to_launch());
    if (!opt.quiet) {
        std::printf("[%7.1f s] survey plan: %.2f ha field, %zu waypoints, %.0f m of track\n", link->time(),
                    geo::polygon_area_m2(field) / 1e4, track.size(), geo::path_length_m(track));
    }

    // 3. Upload it with the mission protocol, then read it back and compare.
    transfer.start_upload(target, mission, link->time());
    if (!wait_for(60.0, [&] { return !transfer.busy(); }) || transfer.state() != gcs::MissionTransfer::State::Done) {
        std::printf("mission upload: %s (MAV_MISSION_RESULT %u)\n", transfer.error(), transfer.result());
        return fail("mission upload failed");
    }
    say("mission uploaded and acknowledged");
    transfer.start_download(target, link->time());
    if (!wait_for(60.0, [&] { return !transfer.busy(); }) || transfer.state() != gcs::MissionTransfer::State::Done) {
        std::printf("mission download: %s\n", transfer.error());
        return fail("mission download failed");
    }
    {
        const std::vector<MissionItem>& got = transfer.items();
        bool same = got.size() == mission.size();
        for (std::size_t i = 1; same && i < mission.size(); ++i) {  // item 0 is the vehicle's own home
            same = got[i].command == mission[i].command && got[i].x == mission[i].x && got[i].y == mission[i].y &&
                   got[i].z == mission[i].z;
        }
        if (!same) return fail("the mission read back from the vehicle differs from what was sent");
        if (!opt.quiet) std::printf("[%7.1f s] mission read back: %zu items, identical\n", link->time(), got.size());
    }

    // 4. GUIDED, arm (retrying while the autopilot's pre-arm checks are still settling), start.
    link->send(enc.set_mode(target, COPTER_MODE_GUIDED));
    if (!wait_for(10.0, [&] { return vehicle().custom_mode == COPTER_MODE_GUIDED; })) return fail("mode change refused");
    say("mode GUIDED");
    bool armed = false;
    for (int attempt = 0; attempt < 60 && !armed && link->alive(); ++attempt) {
        link->send(enc.arm(target, true));
        const int result = wait_ack(MAV_CMD_COMPONENT_ARM_DISARM, 3.0);
        if (result == MAV_RESULT_ACCEPTED) {
            armed = wait_for(5.0, [&] { return vehicle().armed; });
        } else {
            wait_for(2.0, [] { return false; });  // pre-arm checks not passing yet: wait and retry
        }
    }
    if (!armed) return fail("arming refused");
    say("armed");
    link->send(enc.mission_start(target));
    if (!wait_for(10.0, [&] { return vehicle().custom_mode == COPTER_MODE_AUTO; })) return fail("mission start refused");
    say("mission started (AUTO)");
    const double takeoff_time = link->time();

    // 5. Watch it fly; print a status line every 20 seconds.
    double next_report = link->time() + 20.0;
    const bool finished = wait_for(3600.0, [&] {
        const VehicleState v = vehicle();
        if (!opt.quiet && link->time() >= next_report) {
            next_report += 20.0;
            std::printf("[%7.1f s]   %-6s alt %5.1f m  speed %4.1f m/s  hdg %3.0f  wp %u/%u  dist-to-wp %4.0f m  batt %d %% (%.1f V)\n",
                        link->time(), flight_mode_name(v.autopilot, v.mav_type, v.custom_mode), v.alt_rel_m, v.groundspeed,
                        v.heading_deg, v.mission_seq, v.mission_total, v.wp_dist_m, v.battery_remaining, v.battery_voltage);
        }
        return !v.armed;  // the mission ends with RTL, landing and automatic disarm
    });
    if (!finished) return fail("mission did not complete");
    wait_for(1.0, [] { return false; });  // let the last status texts arrive

    const double flight_time = link->time() - takeoff_time;
    link->stop();
    pipeline.stop();

    const VehicleState v = vehicle();
    const PipelineStats s = pipeline.stats();
    const LatencyHistogram& h = pipeline.latency();
    const std::size_t last_waypoint = mission.size() - 2;  // the item before RTL
    std::printf("\nFlight complete\n");
    std::printf("  flight time         %.0f s %s\n", flight_time,
                remote ? "(wall clock; a simulator may run faster than real time)" : "(simulated)");
    std::printf("  distance flown      %.0f m, max altitude %.1f m\n", distance, max_alt);
    std::printf("  mission             %zu items, last item reported reached: #%u, landed %.1f m from home\n",
                mission.size() - 1, last_reached, geo::distance_m(home, geo::LatLon{v.lat_deg, v.lon_deg}));
    std::printf("  battery             %d %% remaining\n", v.battery_remaining);
    std::printf("  vehicles on link    %zu\n", pipeline.vehicles().count());
    std::printf("  telemetry           %llu frames, %llu bytes, %llu CRC errors, %llu unknown ids, %llu dropped chunks\n",
                static_cast<unsigned long long>(s.frames_dispatched), static_cast<unsigned long long>(s.bytes_in),
                static_cast<unsigned long long>(s.crc_errors), static_cast<unsigned long long>(s.unknown_ids),
                static_cast<unsigned long long>(s.chunks_dropped));
    std::printf("  sequence gaps       %llu frames (%.3f %%)\n", static_cast<unsigned long long>(v.lost_count), v.loss_pct());
    std::printf("  ingress -> state    p50 %.1f us, p99 %.1f us, max %.1f us\n", static_cast<double>(h.percentile(0.5)) / 1e3,
                static_cast<double>(h.percentile(0.99)) / 1e3, static_cast<double>(h.max()) / 1e3);
    if (!opt.tlog.empty()) {
        std::printf("  telemetry log       %s (%llu records)\n", opt.tlog.c_str(), static_cast<unsigned long long>(s.log_records));
    }
    const bool ok = !v.armed && s.crc_errors == 0 && last_reached >= last_waypoint &&
                    geo::distance_m(home, geo::LatLon{v.lat_deg, v.lon_deg}) < 5.0;
    std::printf("%s\n", ok ? "OK" : "FAILED: unexpected end state");
    return ok ? 0 : 1;
}
