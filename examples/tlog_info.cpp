// tlog_info: summarise a telemetry log (.tlog as written by this engine, Mission Planner,
// MAVProxy or QGroundControl) and optionally export the flight track.
//
//   tlog_info flight.tlog [--csv track.csv] [--sysid N]
//
// Demonstrates the single-threaded ("inline") pipeline mode and the data-structure helpers:
// the track is simplified with Ramer-Douglas-Peucker and the altitude series is downsampled
// with LTTB, the same code a map view and a chart use to stay fast with hours of data.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "te/geo.hpp"
#include "te/mavlink/mavlink.hpp"
#include "te/pipeline.hpp"
#include "te/timeseries.hpp"
#include "te/tlog.hpp"

using namespace te;
using namespace te::mavlink;

int main(int argc, char** argv) {
    std::string path, csv;
    int sysid = 0;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
            csv = argv[++i];
        } else if (std::strcmp(argv[i], "--sysid") == 0 && i + 1 < argc) {
            sysid = std::atoi(argv[++i]);
        } else if (argv[i][0] != '-') {
            path = argv[i];
        }
    }
    if (path.empty()) {
        std::printf("usage: tlog_info FILE.tlog [--csv track.csv] [--sysid N]\n");
        return 2;
    }
    TlogReader reader;
    if (!reader.open(path)) {
        std::printf("cannot open %s\n", path.c_str());
        return 1;
    }

    struct Point {
        double t;
        geo::LatLon pos;
        double alt;
    };
    std::vector<Point> track;
    std::vector<std::string> texts;
    double t_now = 0.0;

    PipelineConfig cfg;
    cfg.threaded = false;  // everything runs on this thread, inside push()
    Pipeline pipeline(cfg);
    pipeline.subscribe([&](const Frame& f) {
        if (f.msgid == GlobalPositionInt::kId) {
            if (sysid == 0) sysid = f.sysid;  // default: the first vehicle that reports a position
            if (f.sysid != sysid) return;
            GlobalPositionInt m;
            if (decode(f, m) && (m.lat != 0 || m.lon != 0)) {
                track.push_back({t_now, geo::LatLon{m.lat * 1e-7, m.lon * 1e-7}, m.relative_alt * 1e-3});
            }
        } else if (f.msgid == Statustext::kId) {
            Statustext m;
            if (decode(f, m) && texts.size() < 400) {
                char line[96];
                std::snprintf(line, sizeof(line), "%8.1f s  sys %-3u %s", t_now, f.sysid, m.text_str().c_str());
                texts.emplace_back(line);
            }
        }
    });
    pipeline.start();

    TlogReader::Record rec;
    std::uint64_t first_us = 0, records = 0;
    while (reader.next(rec)) {
        if (records++ == 0) first_us = rec.unix_time_us;
        t_now = static_cast<double>(rec.unix_time_us - first_us) / 1e6;
        pipeline.push(rec.data, rec.len);
    }
    pipeline.stop();

    const PipelineStats s = pipeline.stats();
    std::printf("%s\n  %llu records, %.1f s, %zu bytes, %llu frames parsed, %llu CRC errors, %zu vehicle(s)\n", path.c_str(),
                static_cast<unsigned long long>(records), t_now, reader.size_bytes(),
                static_cast<unsigned long long>(s.frames_parsed), static_cast<unsigned long long>(s.crc_errors),
                pipeline.vehicles().count());

    if (!track.empty()) {
        std::vector<geo::LatLon> path_ll;
        std::vector<geo::Vec2> local;
        std::vector<Sample> alt_series;
        double max_alt = 0.0;
        for (const Point& p : track) {
            path_ll.push_back(p.pos);
            local.push_back(geo::to_local(track.front().pos, p.pos));
            alt_series.push_back({p.t, p.alt});
            if (p.alt > max_alt) max_alt = p.alt;
        }
        const std::vector<std::size_t> keep = geo::simplify_rdp(local, 0.5);
        const std::vector<Sample> chart = lttb(alt_series, 200);
        std::printf("  vehicle %d: %zu position fixes, %.0f m flown, max altitude %.1f m\n", sysid, track.size(),
                    geo::path_length_m(path_ll), max_alt);
        std::printf("  track simplified (RDP, 0.5 m tolerance): %zu -> %zu points (%.1f %% kept)\n", track.size(), keep.size(),
                    100.0 * static_cast<double>(keep.size()) / static_cast<double>(track.size()));
        std::printf("  altitude series downsampled (LTTB): %zu -> %zu points\n", alt_series.size(), chart.size());
        if (!csv.empty()) {
            if (std::FILE* f = std::fopen(csv.c_str(), "w")) {
                std::fprintf(f, "t_s,lat,lon,alt_rel_m\n");
                for (std::size_t i : keep) {
                    std::fprintf(f, "%.2f,%.7f,%.7f,%.2f\n", track[i].t, track[i].pos.lat, track[i].pos.lon, track[i].alt);
                }
                std::fclose(f);
                std::printf("  wrote %s (%zu rows)\n", csv.c_str(), keep.size());
            }
        }
    }
    if (!texts.empty()) {
        std::printf("\nStatus messages\n");
        for (const std::string& t : texts) std::printf("  %s\n", t.c_str());
    }
    return 0;
}
