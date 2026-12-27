// mavdump: a tiny headless ground station.
//
//   mavdump udp:14550                     listen for a vehicle / SITL / MAVProxy output
//   mavdump tcp:127.0.0.1:5760            connect to ArduPilot SITL
//   mavdump flight.tlog                   analyse a recorded telemetry log (as fast as possible)
//   options: --seconds N   stop after N seconds (default: run until Ctrl-C)
//            --tlog FILE   record everything that is received
//
// The receive loop reads from the socket straight into a pipeline chunk (no intermediate copy),
// the parser and dispatcher threads do the rest, and this thread only prints snapshots.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "net.hpp"
#include "te/gcs/command_encoder.hpp"
#include "te/mavlink/mavlink.hpp"
#include "te/pipeline.hpp"
#include "te/tlog.hpp"

using namespace te;

namespace {

std::atomic<bool> g_stop{false};
void on_signal(int) { g_stop.store(true); }

bool ends_with(const std::string& s, const char* suffix) {
    const std::size_t n = std::strlen(suffix);
    return s.size() >= n && s.compare(s.size() - n, n, suffix) == 0;
}

void print_vehicles(const Pipeline& pipeline, double t) {
    const VehicleRegistry& reg = pipeline.vehicles();
    const PipelineStats s = pipeline.stats();
    std::printf("\n t=%.0fs  frames %llu  bytes %llu  crc-errors %llu  unknown-ids %llu  dropped-chunks %llu\n", t,
                static_cast<unsigned long long>(s.frames_dispatched), static_cast<unsigned long long>(s.bytes_in),
                static_cast<unsigned long long>(s.crc_errors), static_cast<unsigned long long>(s.unknown_ids),
                static_cast<unsigned long long>(s.chunks_dropped));
    std::printf(" sys  mode        armed  lat          lon          alt(m)  gs(m/s)  hdg  batt   sats  loss\n");
    for (std::size_t i = 0; i < reg.count(); ++i) {
        const VehicleState v = reg.snapshot(i);
        std::printf(" %-4u %-11s %-5s  %-12.7f %-12.7f %-7.1f %-8.1f %-4.0f %3d%%   %-4u  %.2f%%\n", v.sysid,
                    flight_mode_name(v.autopilot, v.mav_type, v.custom_mode), v.armed ? "yes" : "no", v.lat_deg, v.lon_deg,
                    v.alt_rel_m, v.groundspeed, v.heading_deg, v.battery_remaining, v.satellites, v.loss_pct());
    }
}

void print_summary(const Pipeline& pipeline, double seconds, bool live) {
    std::vector<MsgStats::Row> rows(MsgStats::kCapacity);
    rows.resize(pipeline.msg_stats().snapshot(rows.data(), rows.size()));
    std::sort(rows.begin(), rows.end(), [](const MsgStats::Row& a, const MsgStats::Row& b) {
        return a.sysid != b.sysid ? a.sysid < b.sysid : a.count > b.count;
    });
    std::printf("\nMessage inspector (%zu streams)\n sys  id     name                             count     Hz      bytes\n", rows.size());
    for (const MsgStats::Row& r : rows) {
        const mavlink::MsgEntry* e = mavlink::find_msg_entry(r.msgid);
        std::printf(" %-4u %-6u %-32s %-9llu %-7.1f %llu\n", r.sysid, r.msgid, e ? e->name : "?",
                    static_cast<unsigned long long>(r.count), seconds > 0 ? static_cast<double>(r.count) / seconds : 0.0,
                    static_cast<unsigned long long>(r.bytes));
    }
    const LatencyHistogram& h = pipeline.latency();
    // Latency only means something at the real message rate. A replay as fast as possible keeps the
    // ingress ring full on purpose, so the number would be queueing time.
    if (live && h.count() != 0) {
        std::printf("\nIngress -> vehicle-state latency over %llu frames: p50 %.1f us, p99 %.1f us, p99.9 %.1f us, max %.1f us\n",
                    static_cast<unsigned long long>(h.count()), static_cast<double>(h.percentile(0.5)) / 1e3,
                    static_cast<double>(h.percentile(0.99)) / 1e3, static_cast<double>(h.percentile(0.999)) / 1e3,
                    static_cast<double>(h.max()) / 1e3);
    }
}

int run_tlog(const std::string& path) {
    TlogReader reader;
    if (!reader.open(path)) {
        std::printf("cannot open %s\n", path.c_str());
        return 1;
    }
    Pipeline pipeline;
    pipeline.start();
    TlogReader::Record rec;
    std::uint64_t first_us = 0, last_us = 0, records = 0;
    const auto t0 = std::chrono::steady_clock::now();
    while (reader.next(rec)) {
        if (records++ == 0) first_us = rec.unix_time_us;
        last_us = rec.unix_time_us;
        // Lossless replay: when the pipeline is saturated, wait for a free chunk instead of dropping.
        Chunk* chunk = nullptr;
        while ((chunk = pipeline.begin_chunk()) == nullptr) std::this_thread::yield();
        std::memcpy(chunk->data, rec.data, rec.len);
        pipeline.commit_chunk(rec.len);
    }
    pipeline.stop();
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const double span = static_cast<double>(last_us - first_us) / 1e6;
    std::printf("%s: %llu records, %.1f s of flight, replayed in %.3f s (%.0fx real time)\n", path.c_str(),
                static_cast<unsigned long long>(records), span, wall, wall > 0 ? span / wall : 0.0);
    print_vehicles(pipeline, span);
    print_summary(pipeline, span, false);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    std::string spec, tlog;
    double seconds = 0.0;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
            seconds = std::atof(argv[++i]);
        } else if (std::strcmp(argv[i], "--tlog") == 0 && i + 1 < argc) {
            tlog = argv[++i];
        } else if (argv[i][0] != '-') {
            spec = argv[i];
        }
    }
    if (spec.empty()) {
        std::printf("usage: mavdump udp:PORT | udpout:HOST:PORT | tcp:HOST:PORT | FILE.tlog [--seconds N] [--tlog FILE]\n");
        return 2;
    }
    if (ends_with(spec, ".tlog")) return run_tlog(spec);

    net::Link link;
    if (!link.open(spec)) {
        std::printf("cannot open %s: %s\n", spec.c_str(), link.error().c_str());
        return 1;
    }
    std::signal(SIGINT, on_signal);

    PipelineConfig cfg;
    cfg.tlog_path = tlog;
    Pipeline pipeline(cfg);
    pipeline.start();
    gcs::CommandEncoder enc;

    std::printf("listening on %s (Ctrl-C to stop)\n", spec.c_str());
    const auto t0 = std::chrono::steady_clock::now();
    const auto elapsed = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    double next_heartbeat = 0.0, next_print = 1.0;
    std::size_t streams_requested_for = 0;
    std::uint8_t scratch[2048];
    bool link_ok = true;

    while (!g_stop.load() && link_ok && (seconds <= 0.0 || elapsed() < seconds)) {
        // Zero-copy ingress: receive directly into the next free chunk of the ring.
        Chunk* chunk = pipeline.begin_chunk();
        const int n = link.read(chunk ? chunk->data : scratch, chunk ? Chunk::kCapacity : sizeof(scratch), 100);
        if (n < 0) {
            link_ok = false;
        } else if (n > 0) {
            if (chunk) {
                pipeline.commit_chunk(static_cast<std::size_t>(n));
            } else {
                pipeline.count_drop(static_cast<std::size_t>(n));  // saturated: drop at ingress, and say so
            }
        }
        const double t = elapsed();
        if (t >= next_heartbeat) {  // a ground station announces itself at 1 Hz
            next_heartbeat = t + 1.0;
            link.write(enc.heartbeat());
            // Ask every newly discovered vehicle for its telemetry streams (ArduPilot convention).
            const VehicleRegistry& reg = pipeline.vehicles();
            for (; streams_requested_for < reg.count(); ++streams_requested_for) {
                const VehicleState v = reg.snapshot(streams_requested_for);
                link.write(enc.request_data_stream(v.sysid, mavlink::MAV_DATA_STREAM_ALL, 4));
                link.write(enc.request_data_stream(v.sysid, mavlink::MAV_DATA_STREAM_EXTRA1, 10));  // attitude
                link.write(enc.request_data_stream(v.sysid, mavlink::MAV_DATA_STREAM_POSITION, 5));
            }
        }
        if (t >= next_print) {
            next_print = t + 1.0;
            print_vehicles(pipeline, t);
        }
    }
    const double total = elapsed();
    pipeline.stop();
    if (!link_ok) std::printf("\nlink closed by the remote end\n");
    print_vehicles(pipeline, total);
    print_summary(pipeline, total, true);
    return 0;
}
