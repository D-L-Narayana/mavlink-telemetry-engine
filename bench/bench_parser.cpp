// Parser benchmark.
//
//  1. Framing + CRC validation throughput of te::mavlink::Parser for several input chunk sizes
//     (a serial port delivers a few bytes at a time, UDP delivers whole datagrams).
//  2. The same stream through the reference C library (mavlink_parse_char), when the benchmark
//     is built with -DTE_BUILD_XVAL=ON. This is the baseline almost every ground station uses.
//  3. CRC-16/MCRF4XX: shift/xor form vs lookup table.
//  4. Typed decode cost.
//
// The input is a recorded-style stream produced by the built-in simulator (two vehicles), so the
// message mix and sizes are those of a real telemetry link, not a synthetic best case.

#include <cstdint>
#include <cstdio>
#include <vector>

#include "bench_common.hpp"
#include "te/mavlink/mavlink.hpp"

#ifdef TE_BENCH_WITH_REFERENCE
#include <ardupilotmega/mavlink.h>
#endif

namespace {

using te::mavlink::Frame;
using te::mavlink::FrameView;
using te::mavlink::Parser;

struct Run {
    double seconds = 0.0;
    std::uint64_t frames = 0;
    std::uint64_t check = 0;
};

Run parse_ours(const std::vector<std::uint8_t>& stream, std::size_t chunk, int passes, bool copy) {
    Run r;
    // "copy" mode stores every frame into the next slot of a small ring, as the pipeline does.
    static Frame slots[256];
    std::size_t slot = 0;
    const auto t0 = bench::Clock::now();
    for (int p = 0; p < passes; ++p) {
        Parser parser;
        std::uint64_t check = 0;
        for (std::size_t pos = 0; pos < stream.size(); pos += chunk) {
            const std::size_t n = std::min(chunk, stream.size() - pos);
            if (copy) {
                parser.feed(stream.data() + pos, n, [&](const FrameView& v) {
                    v.copy_to(slots[slot++ & 255u]);
                    check += v.msgid + v.data[v.size - 1];
                });
            } else {
                parser.feed(stream.data() + pos, n, [&](const FrameView& v) { check += v.msgid + v.data[v.size - 1]; });
            }
        }
        r.frames += parser.stats().frames;
        r.check += check;
    }
    r.seconds = bench::seconds_since(t0);
    bench::do_not_optimize(r.check);
    bench::do_not_optimize(slots);
    return r;
}

#ifdef TE_BENCH_WITH_REFERENCE
Run parse_reference(const std::vector<std::uint8_t>& stream, int passes) {
    Run r;
    const auto t0 = bench::Clock::now();
    for (int p = 0; p < passes; ++p) {
        mavlink_message_t msg{};
        mavlink_status_t status{};
        std::uint64_t check = 0;
        for (std::uint8_t b : stream) {
            if (mavlink_parse_char(MAVLINK_COMM_0, b, &msg, &status)) {
                ++r.frames;
                check += msg.msgid + msg.ck[1];
            }
        }
        r.check += check;
    }
    r.seconds = bench::seconds_since(t0);
    bench::do_not_optimize(r.check);
    return r;
}
#endif

void row(const char* name, const Run& r, std::size_t bytes_per_pass, int passes, double baseline_seconds) {
    const double bytes = static_cast<double>(bytes_per_pass) * passes;
    std::printf("| %s | %.0f MB/s | %.2f M frames/s | %.1f ns | ", name, bytes / r.seconds / 1e6,
                static_cast<double>(r.frames) / r.seconds / 1e6, r.seconds / static_cast<double>(r.frames) * 1e9);
    if (baseline_seconds > 0.0) {
        std::printf("%.1fx |\n", baseline_seconds / r.seconds);
    } else {
        std::printf("- |\n");
    }
}

}  // namespace

int main(int argc, char** argv) {
    const bool quick = bench::has_flag(argc, argv, "--quick");
    const std::vector<std::uint8_t> stream = bench::make_stream(quick ? 120.0 : 600.0);
    const int passes = quick ? 3 : 20;

    bench::print_environment("MAVLink parser");

    {
        Parser probe;
        std::uint64_t frames = 0;
        probe.feed(stream.data(), stream.size(), [&](const FrameView&) { ++frames; });
        std::printf("Input: %zu bytes, %llu frames (mean %.1f bytes/frame), parsed %d times per row, single thread.\n\n",
                    stream.size(), static_cast<unsigned long long>(frames),
                    static_cast<double>(stream.size()) / static_cast<double>(frames), passes);
    }

    double baseline = 0.0;
    std::uint64_t reference_check = 0, reference_frames = 0;
#ifdef TE_BENCH_WITH_REFERENCE
    Run ref = parse_reference(stream, passes);
    for (int i = 0; i < 2; ++i) {
        const Run again = parse_reference(stream, passes);
        if (again.seconds < ref.seconds) ref = again;
    }
    baseline = ref.seconds;
    reference_check = ref.check;
    reference_frames = ref.frames;
#endif

    std::printf("| parser | throughput | frame rate | per frame | vs reference |\n|---|---|---|---|---|\n");
#ifdef TE_BENCH_WITH_REFERENCE
    row("reference C library (`mavlink_parse_char`, byte at a time)", ref, stream.size(), passes, 0.0);
#endif
    struct Case {
        const char* name;
        std::size_t chunk;
        bool copy;
    };
    const Case cases[] = {
        {"te::Parser, 64 KiB blocks, zero-copy views", 65536, false},
        {"te::Parser, 1400-byte datagrams, zero-copy views", 1400, false},
        {"te::Parser, 1400-byte datagrams, copy into owning Frame", 1400, true},
        {"te::Parser, 64-byte reads (serial port)", 64, true},
        {"te::Parser, 1 byte at a time (worst case)", 1, true},
    };
    bool consistent = true;
    for (const Case& c : cases) {
        Run best = parse_ours(stream, c.chunk, passes, c.copy);
        for (int i = 0; i < 2; ++i) {
            const Run again = parse_ours(stream, c.chunk, passes, c.copy);
            if (again.seconds < best.seconds) best = again;
        }
        row(c.name, best, stream.size(), passes, baseline);
        if (reference_frames != 0 && (best.frames != reference_frames || best.check != reference_check)) consistent = false;
    }
#ifdef TE_BENCH_WITH_REFERENCE
    std::printf("\nBoth parsers extracted the same %llu frames with identical checksums: %s.\n",
                static_cast<unsigned long long>(reference_frames / passes), consistent ? "yes" : "NO");
#else
    (void)consistent;
    std::printf("\n(Reference comparison not built; configure with -DTE_BUILD_XVAL=ON to include it.)\n");
#endif

    // ---- CRC -------------------------------------------------------------------------------------
    {
        const int crc_passes = quick ? 20 : 200;
        std::uint16_t a = 0, b = 0;
        const double t_shift = bench::best_of(3, [&] {
            std::uint16_t crc = te::mavlink::kCrcInit;
            for (int i = 0; i < crc_passes; ++i) crc = te::mavlink::crc_x25_shift(stream.data(), stream.size(), crc);
            a = crc;
            bench::do_not_optimize(a);
        });
        const double t_table = bench::best_of(3, [&] {
            std::uint16_t crc = te::mavlink::kCrcInit;
            for (int i = 0; i < crc_passes; ++i) crc = te::mavlink::crc_x25_table(stream.data(), stream.size(), crc);
            b = crc;
            bench::do_not_optimize(b);
        });
        std::uint16_t c = 0;
        const double t_slice = bench::best_of(3, [&] {
            std::uint16_t crc = te::mavlink::kCrcInit;
            for (int i = 0; i < crc_passes; ++i) crc = te::mavlink::crc_x25_slice8(stream.data(), stream.size(), crc);
            c = crc;
            bench::do_not_optimize(c);
        });
        // The same three on frame-sized pieces (32 bytes), which is how the parser uses them.
        const std::size_t piece = 32;
        const std::size_t pieces = stream.size() / piece;
        const auto short_run = [&](std::uint16_t (*fn)(const std::uint8_t*, std::size_t, std::uint16_t)) {
            return bench::best_of(3, [&] {
                std::uint32_t acc = 0;
                for (int i = 0; i < crc_passes / 4; ++i) {
                    for (std::size_t k = 0; k < pieces; ++k) acc += fn(stream.data() + k * piece, piece, te::mavlink::kCrcInit);
                }
                bench::do_not_optimize(acc);
            });
        };
        const double s_shift = short_run(te::mavlink::crc_x25_shift);
        const double s_table = short_run(te::mavlink::crc_x25_table);
        const double s_slice = short_run(te::mavlink::crc_x25_slice8);
        const double mb = static_cast<double>(stream.size()) * crc_passes / 1e6;
        const double per = 1e9 / (static_cast<double>(pieces) * (crc_passes / 4));
        std::printf("\n### CRC-16/MCRF4XX\n\n| implementation | one long buffer | per 32-byte frame |\n|---|---|---|\n");
        std::printf("| shift/xor (reference formulation) | %.0f MB/s | %.1f ns |\n", mb / t_shift, s_shift * per);
        std::printf("| byte-wise lookup table | %.0f MB/s | %.1f ns |\n", mb / t_table, s_table * per);
        std::printf("| slicing-by-8 (default) | %.0f MB/s | %.1f ns |\n", mb / t_slice, s_slice * per);
        std::printf("\nResults identical: %s.\n", (a == b && b == c) ? "yes" : "NO");
    }

    // ---- typed decode ------------------------------------------------------------------------------
    {
        std::vector<Frame> frames;
        Parser parser;
        parser.feed(stream.data(), stream.size(), [&](const FrameView& v) {
            if (v.msgid == te::mavlink::Attitude::kId || v.msgid == te::mavlink::GlobalPositionInt::kId) {
                Frame f{};
                v.copy_to(f);
                frames.push_back(f);
            }
        });
        const int decode_passes = quick ? 20 : 200;
        double sink = 0.0;
        const double t = bench::best_of(3, [&] {
            double acc = 0.0;
            for (int p = 0; p < decode_passes; ++p) {
                for (const Frame& f : frames) {
                    if (f.msgid == te::mavlink::Attitude::kId) {
                        te::mavlink::Attitude m;
                        te::mavlink::decode(f, m);
                        acc += m.roll;
                    } else {
                        te::mavlink::GlobalPositionInt m;
                        te::mavlink::decode(f, m);
                        acc += m.relative_alt;
                    }
                }
            }
            sink = acc;
            bench::do_not_optimize(sink);
        });
        std::printf("\n### Typed decode\n\nATTITUDE / GLOBAL_POSITION_INT payload to struct: %.1f ns per message.\n",
                    t / (static_cast<double>(frames.size()) * decode_passes) * 1e9);
    }
    return 0;
}
