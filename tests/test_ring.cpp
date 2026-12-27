#include <atomic>
#include <chrono>
#include <cstdint>
#include <thread>
#include <vector>

#include "doctest.h"
#include "te/histogram.hpp"
#include "te/seqlock.hpp"
#include "te/signal.hpp"
#include "te/spsc_ring.hpp"
#include "test_util.hpp"

using namespace te;

TEST_CASE("SpscRing: capacity is rounded up to a power of two") {
    CHECK(SpscRing<int>(1).capacity() == 2);
    CHECK(SpscRing<int>(5).capacity() == 8);
    CHECK(SpscRing<int>(1024).capacity() == 1024);
    CHECK(SpscRing<int>(1025).capacity() == 2048);
}

TEST_CASE("SpscRing: FIFO order, full and empty conditions") {
    SpscRing<int> ring(4);
    int out = -1;
    CHECK_FALSE(ring.try_pop(out));
    for (int i = 0; i < 4; ++i) CHECK(ring.try_push(i));
    CHECK_FALSE(ring.try_push(99));  // full
    CHECK(ring.size_approx() == 4);
    for (int i = 0; i < 4; ++i) {
        REQUIRE(ring.try_pop(out));
        CHECK(out == i);
    }
    CHECK_FALSE(ring.try_pop(out));
    CHECK(ring.empty_approx());
}

TEST_CASE("SpscRing: indices wrap correctly over many laps") {
    SpscRing<std::uint32_t> ring(8);
    std::uint32_t next_in = 0, next_out = 0;
    testutil::Rng rng(7);
    for (int lap = 0; lap < 20000; ++lap) {
        const std::uint32_t burst = 1 + rng.below(8);
        for (std::uint32_t i = 0; i < burst; ++i) {
            if (ring.try_push(next_in)) ++next_in;
        }
        const std::uint32_t drain = 1 + rng.below(8);
        for (std::uint32_t i = 0; i < drain; ++i) {
            std::uint32_t v = 0;
            if (ring.try_pop(v)) {
                REQUIRE(v == next_out);
                ++next_out;
            }
        }
    }
    CHECK(next_in > 20000u);
}

TEST_CASE("SpscRing: two-phase API constructs the element inside the slot") {
    struct Big {
        std::uint64_t id = 0;
        char payload[200] = {};
    };
    SpscRing<Big> ring(4);
    Big* slot = ring.try_begin_push();
    REQUIRE(slot != nullptr);
    CHECK(ring.front() == nullptr);  // not visible until committed
    slot->id = 42;
    slot->payload[199] = 'x';
    ring.commit_push();
    Big* front = ring.front();
    REQUIRE(front != nullptr);
    CHECK(front == slot);  // same memory: nothing was copied
    CHECK(front->id == 42);
    CHECK(front->payload[199] == 'x');
    ring.pop();
    CHECK(ring.front() == nullptr);
}

TEST_CASE("SpscRing: concurrent producer/consumer loses nothing and keeps order") {
    const std::uint64_t n = 3000000ull / static_cast<std::uint64_t>(testutil::kScale);
    SpscRing<std::uint64_t> ring(1024);
    std::atomic<bool> order_ok{true};
    std::uint64_t sum = 0;
    std::thread consumer([&] {
        std::uint64_t expected = 0;
        while (expected < n) {
            std::uint64_t v = 0;
            if (ring.try_pop(v)) {
                if (v != expected) order_ok.store(false);
                sum += v;
                ++expected;
            } else {
                std::this_thread::yield();
            }
        }
    });
    for (std::uint64_t i = 0; i < n; ++i) {
        while (!ring.try_push(i)) std::this_thread::yield();
    }
    consumer.join();
    CHECK(order_ok.load());
    CHECK(sum == n * (n - 1) / 2);
}

TEST_CASE("Signal: a parked consumer is woken promptly") {
    SpscRing<int> ring(16);
    Signal signal;
    std::atomic<bool> got{false};
    std::thread consumer([&] {
        signal.wait_for(std::chrono::seconds(10), [&] { return ring.front() != nullptr; });
        got.store(ring.front() != nullptr);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    const auto t0 = std::chrono::steady_clock::now();
    ring.try_push(1);
    signal.notify();
    consumer.join();
    const auto waited = std::chrono::steady_clock::now() - t0;
    CHECK(got.load());
    CHECK(waited < std::chrono::seconds(2));  // far below the 10 s timeout: it was a real wake-up
}

TEST_CASE("Signal: no lost wake-ups in a ping-pong stress") {
    // Each item is produced only after the previous one was consumed, so the consumer parks
    // before (almost) every item. A single lost wake-up would stall for the full 5 s timeout.
    const int rounds = 20000 / testutil::kScale;
    SpscRing<int> ring(4);
    Signal data_ready;
    std::atomic<int> consumed{0};
    std::thread consumer([&] {
        for (int i = 0; i < rounds; ++i) {
            int v = -1;
            while (!ring.try_pop(v)) {
                data_ready.wait_for(std::chrono::seconds(5), [&] { return ring.front() != nullptr; });
            }
            consumed.store(i + 1, std::memory_order_release);
        }
    });
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < rounds; ++i) {
        ring.try_push(i);
        data_ready.notify();
        while (consumed.load(std::memory_order_acquire) != i + 1) cpu_relax();
    }
    consumer.join();
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    CHECK(consumed.load() == rounds);
    CHECK(seconds < 4.5);
}

TEST_CASE("SeqLock: readers never observe a torn value") {
    struct Wide {
        std::uint64_t a;
        std::uint64_t not_a;
        std::uint64_t fill[14];
    };
    SeqLock<Wide> lock;
    Wide init{};
    init.a = 0;
    init.not_a = ~std::uint64_t{0};
    lock.store(init);

    std::atomic<bool> stop{false};
    std::atomic<bool> torn{false};
    std::atomic<std::uint64_t> reads{0};
    std::vector<std::thread> readers;
    for (int r = 0; r < 2; ++r) {
        readers.emplace_back([&] {
            std::uint64_t local = 0;
            while (!stop.load(std::memory_order_relaxed)) {
                const Wide w = lock.load();
                if (w.not_a != ~w.a || w.fill[13] != w.a) torn.store(true);
                ++local;
            }
            reads.fetch_add(local);
        });
    }
    const std::uint64_t writes = 400000ull / static_cast<std::uint64_t>(testutil::kScale);
    for (std::uint64_t i = 1; i <= writes; ++i) {
        Wide w{};
        w.a = i;
        w.not_a = ~i;
        for (auto& f : w.fill) f = i;
        lock.store(w);
    }
    stop.store(true);
    for (auto& t : readers) t.join();
    CHECK_FALSE(torn.load());
    CHECK(lock.version() == writes + 1);
    CHECK(lock.load().a == writes);
    CHECK(reads.load() > 0);
}

TEST_CASE("LatencyHistogram: bucket edges are consistent") {
    for (int b = 0; b + 1 < LatencyHistogram::kBuckets; ++b) {
        const std::uint64_t hi = LatencyHistogram::upper_edge(b);
        REQUIRE(LatencyHistogram::bucket_of(hi) == b);
        REQUIRE(LatencyHistogram::bucket_of(hi + 1) == b + 1);
    }
}

TEST_CASE("LatencyHistogram: percentiles stay within the documented 6.25 % error") {
    LatencyHistogram h;
    for (std::uint64_t v = 1; v <= 100000; ++v) h.record(v);
    CHECK(h.count() == 100000);
    CHECK(h.min() == 1);
    CHECK(h.max() == 100000);
    CHECK(h.mean() == doctest::Approx(50000.5));
    const auto within = [](std::uint64_t got, double expected) {
        return static_cast<double>(got) >= expected && static_cast<double>(got) <= expected * 1.0625 + 1.0;
    };
    CHECK(within(h.percentile(0.50), 50000.0));
    CHECK(within(h.percentile(0.99), 99000.0));
    CHECK(within(h.percentile(0.999), 99900.0));
    CHECK(h.percentile(1.0) == 100000);
    h.reset();
    CHECK(h.count() == 0);
    CHECK(h.percentile(0.5) == 0);
}
