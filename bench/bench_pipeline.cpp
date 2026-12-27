// End-to-end pipeline benchmark: bytes in -> parser thread -> dispatcher thread -> vehicle state.
//
//  1. Saturation throughput: the whole stream is pushed as fast as the pipeline accepts it
//     (lossless: the producer waits when the ingress ring is full).
//  2. Latency under paced load: datagrams are sent at a fixed rate and the time from ingress
//     (timestamp taken when the bytes enter the pipeline) to the moment the dispatcher has
//     applied the frame to the vehicle state is recorded for every single frame.
//
// Latency depends on how many cores are free: the pipeline uses two worker threads plus the
// producer. On a machine with fewer free cores than threads the tail is dominated by the OS
// scheduler, which is why the hardware is printed next to the numbers.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <vector>

#include "bench_common.hpp"
#include "te/mavlink/mavlink.hpp"
#include "te/pipeline.hpp"

namespace {

using te::mavlink::FrameView;

/// Splits the stream into datagram-sized pieces that end on frame boundaries, like a UDP link.
std::vector<std::pair<std::size_t, std::size_t>> split_datagrams(const std::vector<std::uint8_t>& stream,
                                                                 std::size_t frames_per_datagram) {
    std::vector<std::pair<std::size_t, std::size_t>> out;
    te::mavlink::Parser parser;
    std::size_t start = 0, count = 0;
    parser.feed(stream.data(), stream.size(), [&](const FrameView& v) {
        ++count;
        const std::size_t end = static_cast<std::size_t>(v.data - stream.data()) + v.size;
        if (count == frames_per_datagram || end - start > 1200) {
            out.emplace_back(start, end - start);
            start = end;
            count = 0;
        }
    });
    if (start < stream.size()) out.emplace_back(start, stream.size() - start);
    return out;
}

void saturation(const std::vector<std::uint8_t>& stream, int passes, bool record_latency, bool with_log) {
    te::PipelineConfig cfg;
    cfg.record_latency = record_latency;
    if (with_log) cfg.tlog_path = "bench_pipeline.tlog";
    te::Pipeline pipeline(cfg);
    pipeline.start();
    const auto t0 = bench::Clock::now();
    for (int p = 0; p < passes; ++p) {
        std::size_t pos = 0;
        while (pos < stream.size()) {
            te::Chunk* c = pipeline.begin_chunk();
            if (c == nullptr) {  // saturated: wait instead of dropping, we are measuring capacity
                std::this_thread::yield();
                continue;
            }
            const std::size_t n = std::min(te::Chunk::kCapacity, stream.size() - pos);
            std::memcpy(c->data, stream.data() + pos, n);
            pipeline.commit_chunk(n);
            pos += n;
        }
    }
    pipeline.stop();  // drains everything
    const double secs = bench::seconds_since(t0);
    const te::PipelineStats s = pipeline.stats();
    std::printf("| %s%s | %.2f M frames/s | %.0f MB/s | %llu | %llu | %llu |\n",
                record_latency ? "per-frame latency recording on" : "latency recording off",
                with_log ? ", .tlog writer on" : "", static_cast<double>(s.frames_dispatched) / secs / 1e6,
                static_cast<double>(s.bytes_in) / secs / 1e6, static_cast<unsigned long long>(s.frames_dispatched),
                static_cast<unsigned long long>(s.chunks_dropped),
                static_cast<unsigned long long>(with_log ? s.log_dropped : 0));
    if (with_log) std::remove("bench_pipeline.tlog");
}

void paced(const std::vector<std::uint8_t>& stream, const char* label, double datagrams_per_s,
           std::size_t frames_per_datagram, double seconds, bool busy_pace, bool busy_poll = false) {
    const auto grams = split_datagrams(stream, frames_per_datagram);
    te::PipelineConfig cfg;
    if (busy_poll) cfg.spin_iterations = 2000000000;  // workers never yield or park
    te::Pipeline pipeline(cfg);
    pipeline.start();
    const auto period = std::chrono::duration_cast<bench::Clock::duration>(std::chrono::duration<double>(1.0 / datagrams_per_s));
    const auto t0 = bench::Clock::now();
    auto next = t0;
    std::size_t i = 0;
    std::uint64_t sent = 0;
    while (bench::seconds_since(t0) < seconds) {
        const auto& g = grams[i];
        pipeline.push(stream.data() + g.first, g.second);
        ++sent;
        i = (i + 1) % grams.size();
        next += period;
        if (busy_pace) {
            while (bench::Clock::now() < next) te::cpu_relax();
        } else {
            std::this_thread::sleep_until(next);
        }
    }
    const double elapsed = bench::seconds_since(t0);
    pipeline.stop();
    const te::PipelineStats s = pipeline.stats();
    const te::LatencyHistogram& h = pipeline.latency();
    std::printf("| %s | %.0f | %.1f | %.1f | %.1f | %.1f | %.1f | %llu |\n", label,
                static_cast<double>(s.frames_dispatched) / elapsed, static_cast<double>(h.percentile(0.50)) / 1e3,
                static_cast<double>(h.percentile(0.99)) / 1e3, static_cast<double>(h.percentile(0.999)) / 1e3,
                static_cast<double>(h.max()) / 1e3, h.mean() / 1e3, static_cast<unsigned long long>(s.chunks_dropped));
    (void)sent;
}

/// Control experiment: how long does this machine take to wake ONE thread that is parked on a
/// condition variable? A parked pipeline has to wake two in sequence (parser, then dispatcher),
/// so this is the floor for the low-rate rows above, and its tail shows the scheduler's share.
void wakeup_control(double seconds) {
    te::Signal signal;
    te::LatencyHistogram h;
    std::atomic<std::uint64_t> sent_ns{0};
    std::atomic<bool> stop{false};
    std::thread sleeper([&] {
        std::uint64_t seen = 0;
        while (!stop.load(std::memory_order_acquire)) {
            signal.wait_for(std::chrono::microseconds(100000), [&] {
                return sent_ns.load(std::memory_order_acquire) != seen || stop.load(std::memory_order_acquire);
            });
            const std::uint64_t t = sent_ns.load(std::memory_order_acquire);
            if (t != seen) {
                seen = t;
                h.record(te::Pipeline::now_ns() - t);
            }
        }
    });
    const auto t0 = bench::Clock::now();
    auto next = t0;
    while (bench::seconds_since(t0) < seconds) {
        next += std::chrono::milliseconds(2);
        std::this_thread::sleep_until(next);
        sent_ns.store(te::Pipeline::now_ns(), std::memory_order_release);
        signal.notify();
    }
    stop.store(true, std::memory_order_release);
    signal.notify();
    sleeper.join();
    std::printf("| control: wake one parked thread (500/s), no pipeline | - | %.1f | %.1f | %.1f | %.1f | %.1f | - |\n",
                static_cast<double>(h.percentile(0.50)) / 1e3, static_cast<double>(h.percentile(0.99)) / 1e3,
                static_cast<double>(h.percentile(0.999)) / 1e3, static_cast<double>(h.max()) / 1e3, h.mean() / 1e3);
}

}  // namespace

int main(int argc, char** argv) {
    const bool quick = bench::has_flag(argc, argv, "--quick");
    const std::vector<std::uint8_t> stream = bench::make_stream(quick ? 120.0 : 600.0);

    bench::print_environment("Threaded pipeline (ingress -> parser thread -> dispatcher thread -> vehicle state)");

    std::printf("### Saturation throughput (lossless, producer waits when the ingress ring is full)\n\n");
    std::printf("| configuration | end-to-end rate | bytes | frames delivered | ingress drops | log drops |\n|---|---|---|---|---|---|\n");
    const int passes = quick ? 3 : 30;
    saturation(stream, passes, false, false);
    saturation(stream, passes, true, false);
    saturation(stream, passes, true, true);

    const double secs = quick ? 2.0 : 10.0;
    std::printf("\n### Ingress-to-dispatch latency under paced load (every frame measured, %.0f s per row)\n\n", secs);
    std::printf("| load | frames/s | p50 (us) | p99 (us) | p99.9 (us) | max (us) | mean (us) | drops |\n|---|---|---|---|---|---|---|---|\n");
    paced(stream, "2 vehicles, real telemetry rate (50 datagrams/s)", 50.0, 2, secs, false);
    paced(stream, "20 vehicles equivalent (500 datagrams/s)", 500.0, 2, secs, false);
    paced(stream, "stress: 2,000 datagrams/s x 10 frames", 2000.0, 10, secs, true);
    paced(stream, "stress: 10,000 datagrams/s x 10 frames", 10000.0, 10, secs, true);
    paced(stream, "2 vehicles, workers busy-polling instead of parking", 50.0, 2, secs, false, true);
    wakeup_control(secs);
    std::printf("\nBy default the workers spin briefly, then yield, then park on a condition variable, so an idle\n"
                "link costs no CPU. At low rates they are parked between datagrams and the latency is the time\n"
                "the OS needs to wake two threads in sequence (compare the control row). Busy-polling removes\n"
                "that at the price of two cores at 100 %%: a deployment choice (PipelineConfig::spin_iterations).\n");
    const unsigned cores = std::thread::hardware_concurrency();
    if (cores < 4) {
        std::printf("\nNote: this machine has %u hardware threads for the benchmark's load generator plus two pipeline\n"
                    "workers, so the tail percentiles above are dominated by OS time-slicing, not by the pipeline.\n", cores);
    }
    return 0;
}
