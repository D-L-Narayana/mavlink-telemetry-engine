// Queue benchmark: the wait-free SPSC ring against the textbook mutex + condition_variable queue,
// for a small element (8 bytes) and for a real MAVLink frame (304 bytes).
//
// Both queues are bounded with the same capacity and both are driven by one producer thread and
// one consumer thread that verify ordering. The mutex queue is the fair baseline, not a straw
// man: it is bounded, uses a ring (no allocation per element) and only notifies on transitions.

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>

#include "bench_common.hpp"
#include "te/mavlink/frame.hpp"
#include "te/signal.hpp"
#include "te/spsc_ring.hpp"

namespace {

template <typename T>
class MutexQueue {
public:
    explicit MutexQueue(std::size_t capacity) : buf_(capacity) {}

    void push(const T& v) {
        std::unique_lock<std::mutex> lock(m_);
        not_full_.wait(lock, [this] { return size_ < buf_.size(); });
        buf_[(head_ + size_) % buf_.size()] = v;
        const bool was_empty = (size_ == 0);
        ++size_;
        lock.unlock();
        if (was_empty) not_empty_.notify_one();
    }

    void pop(T& out) {
        std::unique_lock<std::mutex> lock(m_);
        not_empty_.wait(lock, [this] { return size_ != 0; });
        out = buf_[head_];
        head_ = (head_ + 1) % buf_.size();
        const bool was_full = (size_ == buf_.size());
        --size_;
        lock.unlock();
        if (was_full) not_full_.notify_one();
    }

private:
    std::mutex m_;
    std::condition_variable not_full_, not_empty_;
    std::vector<T> buf_;
    std::size_t head_ = 0, size_ = 0;
};

struct Small {
    std::uint64_t id = 0;
};

struct Result {
    double seconds = 0.0;
    bool ordered = true;
};

template <typename T, typename SetId, typename GetId>
Result run_spsc(std::size_t capacity, std::uint64_t count, SetId set_id, GetId get_id) {
    te::SpscRing<T> ring(capacity);
    Result r;
    std::atomic<bool> go{false};
    std::thread consumer([&] {
        while (!go.load(std::memory_order_acquire)) te::cpu_relax();
        std::uint64_t expect = 0;
        while (expect < count) {
            T* slot = ring.front();
            if (slot == nullptr) {
                te::cpu_relax();
                continue;
            }
            if (get_id(*slot) != expect) r.ordered = false;
            ++expect;
            ring.pop();
        }
    });
    const auto t0 = bench::Clock::now();
    go.store(true, std::memory_order_release);
    for (std::uint64_t i = 0; i < count;) {
        T* slot = ring.try_begin_push();
        if (slot == nullptr) {
            te::cpu_relax();
            continue;
        }
        set_id(*slot, i);
        ring.commit_push();
        ++i;
    }
    consumer.join();
    r.seconds = bench::seconds_since(t0);
    return r;
}

template <typename T, typename SetId, typename GetId>
Result run_mutex(std::size_t capacity, std::uint64_t count, SetId set_id, GetId get_id) {
    MutexQueue<T> queue(capacity);
    Result r;
    std::atomic<bool> go{false};
    std::thread consumer([&] {
        while (!go.load(std::memory_order_acquire)) te::cpu_relax();
        T item{};
        for (std::uint64_t expect = 0; expect < count; ++expect) {
            queue.pop(item);
            if (get_id(item) != expect) r.ordered = false;
        }
    });
    const auto t0 = bench::Clock::now();
    go.store(true, std::memory_order_release);
    T item{};
    for (std::uint64_t i = 0; i < count; ++i) {
        set_id(item, i);
        queue.push(item);
    }
    consumer.join();
    r.seconds = bench::seconds_since(t0);
    return r;
}

template <typename RunA, typename RunB>
void report(const char* element, std::uint64_t count, int repeats, RunA run_ring, RunB run_mutex_q) {
    double best_ring = 1e300, best_mutex = 1e300;
    bool ok = true;
    for (int i = 0; i < repeats; ++i) {
        const Result a = run_ring();
        const Result b = run_mutex_q();
        best_ring = std::min(best_ring, a.seconds);
        best_mutex = std::min(best_mutex, b.seconds);
        ok = ok && a.ordered && b.ordered;
    }
    const double n = static_cast<double>(count);
    std::printf("| %s | %.1f M/s (%.0f ns) | %.1f M/s (%.0f ns) | %.1fx | %s |\n", element, n / best_ring / 1e6,
                best_ring / n * 1e9, n / best_mutex / 1e6, best_mutex / n * 1e9, best_mutex / best_ring,
                ok ? "yes" : "NO");
}

}  // namespace

int main(int argc, char** argv) {
    const bool quick = bench::has_flag(argc, argv, "--quick");
    const std::uint64_t n_small = quick ? 2'000'000 : 20'000'000;
    const std::uint64_t n_frame = quick ? 500'000 : 5'000'000;
    const int repeats = quick ? 1 : 3;
    const std::size_t capacity = 8192;

    bench::print_environment("Queue hand-off: wait-free SPSC ring vs mutex + condition_variable");
    std::printf("One producer thread, one consumer thread, capacity %zu, best of %d runs.\n\n", capacity, repeats);
    std::printf("| element | SpscRing | mutex queue | speed-up | order verified |\n");
    std::printf("|---|---|---|---|---|\n");

    auto set_small = [](Small& s, std::uint64_t i) { s.id = i; };
    auto get_small = [](const Small& s) { return s.id; };
    report(
        "8-byte item", n_small, repeats, [&] { return run_spsc<Small>(capacity, n_small, set_small, get_small); },
        [&] { return run_mutex<Small>(capacity, n_small, set_small, get_small); });

    using te::mavlink::Frame;
    auto set_frame = [](Frame& f, std::uint64_t i) {
        f.rx_time_ns = i;
        f.raw_len = 44;  // a typical telemetry frame
        std::memset(f.raw, static_cast<int>(i & 0xFF), f.raw_len);
    };
    auto get_frame = [](const Frame& f) { return f.rx_time_ns; };
    char label[64];
    std::snprintf(label, sizeof(label), "MAVLink Frame (%zu bytes)", sizeof(Frame));
    report(
        label, n_frame, repeats, [&] { return run_spsc<Frame>(capacity, n_frame, set_frame, get_frame); },
        [&] { return run_mutex<Frame>(capacity, n_frame, set_frame, get_frame); });

    std::printf("\nThe ring constructs elements in place (two-phase push), so a frame is written once; the mutex\n"
                "queue copies it in and out under the lock.\n");
    return 0;
}
