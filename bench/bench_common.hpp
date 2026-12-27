#pragma once
// Small helpers shared by the benchmark programs. No external benchmark framework is used so the
// suite builds everywhere the library does; every number printed is measured on the machine that
// runs it.

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "te/sim/sim_vehicle.hpp"

namespace bench {

using Clock = std::chrono::steady_clock;

inline double seconds_since(Clock::time_point t0) {
    return std::chrono::duration<double>(Clock::now() - t0).count();
}

/// Keeps the optimiser from discarding a computed value.
template <typename T>
inline void do_not_optimize(const T& value) {
#if defined(__GNUC__) || defined(__clang__)
    asm volatile("" : : "g"(&value) : "memory");
#else
    volatile const T* p = &value;
    (void)p;
#endif
}

inline bool has_flag(int argc, char** argv, const char* flag) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], flag) == 0) return true;
    }
    return false;
}

inline const char* compiler_string() {
#if defined(__clang__)
    return "clang " __clang_version__;
#elif defined(__GNUC__)
    return "gcc " __VERSION__;
#elif defined(_MSC_VER)
    return "msvc";
#else
    return "unknown compiler";
#endif
}

inline std::string cpu_model() {
    std::string model = "unknown CPU";
#if defined(__linux__)
    if (std::FILE* f = std::fopen("/proc/cpuinfo", "r")) {
        char line[512];
        while (std::fgets(line, sizeof(line), f)) {
            if (std::strncmp(line, "model name", 10) == 0) {
                const char* colon = std::strchr(line, ':');
                if (colon != nullptr) {
                    model = colon + 2;
                    while (!model.empty() && (model.back() == '\n' || model.back() == ' ')) model.pop_back();
                }
                break;
            }
        }
        std::fclose(f);
    }
#endif
    return model;
}

inline void print_environment(const char* title) {
    std::printf("## %s\n\n", title);
    std::printf("Machine: %s, %u hardware threads. Compiler: %s.", cpu_model().c_str(),
                std::thread::hardware_concurrency(), compiler_string());
#ifdef NDEBUG
    std::printf(" Build: optimised.\n\n");
#else
    std::printf(" Build: **assertions enabled / unoptimised - numbers are not representative**.\n\n");
#endif
}

/// Runs `fn` `repeats` times and returns the best (smallest) wall time in seconds.
template <typename Fn>
inline double best_of(int repeats, Fn&& fn) {
    double best = 1e300;
    for (int i = 0; i < repeats; ++i) {
        const auto t0 = Clock::now();
        fn();
        best = std::min(best, seconds_since(t0));
    }
    return best;
}

/// A realistic telemetry byte stream: a copter flying a mission plus a loitering fixed-wing,
/// exactly what the ground station receives from two vehicles (about 116 frames per second).
inline std::vector<std::uint8_t> make_stream(double sim_seconds) {
    te::sim::SimWorld world;
    te::sim::SimConfig copter;
    world.add_vehicle(copter);
    te::sim::SimConfig plane;
    plane.sysid = 2;
    plane.airframe = te::sim::Airframe::Plane;
    plane.start_north_m = 250.0f;
    world.add_vehicle(plane);
    std::vector<std::uint8_t> stream, chunk;
    const int steps = static_cast<int>(sim_seconds * 50.0);
    for (int i = 0; i < steps; ++i) {
        world.step(0.02);
        world.drain(chunk);
        stream.insert(stream.end(), chunk.begin(), chunk.end());
    }
    return stream;
}

}  // namespace bench
