# mavlink-telemetry-engine

[![CI](https://github.com/D-L-Narayana/mavlink-telemetry-engine/actions/workflows/ci.yml/badge.svg)](https://github.com/D-L-Narayana/mavlink-telemetry-engine/actions/workflows/ci.yml)

A multithreaded MAVLink telemetry backend for ground control stations, written in portable C++17
with no dependencies beyond the standard library.

It takes raw bytes from a radio, UDP or TCP link and turns them into consistent, lock-free
snapshots of every vehicle on that link, plus the ground-station half of the protocol (commands,
guided flight, mission upload and download). It is the engine behind my Qt/QML ground station,
[mini-gcs](https://github.com/D-L-Narayana/mini-gcs), and is kept free of Qt so that it can be
tested, benchmarked and reused on its own.

```
 link thread          parser thread             dispatcher thread            logger thread
 -----------          -------------             -----------------            -------------
 recv() ──► chunk ring ──► framing + CRC ──► frame ring ──► vehicle registry      log ring ──► .tlog
            (SPSC)                           (SPSC)        message stats      ▲
                              └───────────────────────────── handlers ────────┘
                                                               │ SeqLock snapshots (lock-free)
                                                               ▼
                                                        UI thread / any reader
```

## Results at a glance

All figures are measured, on a shared 2-vCPU cloud VM (Intel Xeon 2.9 GHz, GCC 15.2, `-O3`).
Full output, method and caveats are in [docs/benchmarks.md](docs/benchmarks.md).

| What | Result |
|---|---|
| Parser, block input, zero-copy views | 72.8 M frames/s (13.7 ns per frame), **8.5x** the reference C library on the same stream |
| Parser, 1400-byte datagrams, copying into owned frames | 48.8 M frames/s, 5.7x the reference |
| Wait-free SPSC ring vs mutex + condition-variable queue | 140 M items/s vs 5.4 M items/s (**25.7x**) |
| Whole pipeline, bytes in to vehicle state updated | 14.4 M frames/s end to end, 0 frames lost |
| Latency at real telemetry rates, every frame measured | p50 29 µs, p99 98 µs (two parked-thread wake-ups; see the control experiment) |
| Correctness | 60 test cases / 97,789 assertions, plus 45 cross-validation cases against the reference library; clean under ASan, UBSan and TSan |
| Real autopilot | Flew a 13-item survey mission on ArduPilot SITL (ArduCopter 4.7.3): 37,803 frames, 0 CRC errors, 0 sequence gaps |

The multi-threaded numbers are pessimistic: two virtual cores shared with other tenants for a
load generator and two worker threads. The medians describe the pipeline, the tails describe the
scheduler, and the benchmark includes a control experiment that shows this.

## What is in the box

| Component | File | Purpose |
|---|---|---|
| `SpscRing<T>` | `include/te/spsc_ring.hpp` | Wait-free bounded queue, pre-allocated slots, in-place two-phase push/pop |
| `Signal` | `include/te/signal.hpp` | Park an idle thread without lost wake-ups (store-buffering pattern) |
| `SeqLock<T>` | `include/te/seqlock.hpp` | Wait-free writer, lock-free readers, well-defined under the C++ memory model |
| `mavlink::Parser` | `include/te/mavlink/parser.hpp` | Block-oriented MAVLink 1/2 framing with in-place validation and one-byte resync |
| CRC | `include/te/mavlink/crc.hpp` | CRC-16/MCRF4XX: shift, table and slicing-by-8, tables built at compile time |
| Message code | `tools/mavgen.py` → `include/te/mavlink/generated/` | Generated from the official XML: CRC table for 326 messages, 42 typed messages, enums |
| `Pipeline` | `include/te/pipeline.hpp` | The threaded path above, with explicit back-pressure and per-frame latency histogram |
| `VehicleRegistry` | `include/te/vehicle_state.hpp` | Up to 16 vehicles per link, state assembled from many messages, loss from sequence gaps |
| `CommandEncoder` | `include/te/gcs/command_encoder.hpp` | Arm, take-off, modes, guided targets, stream requests, mission messages |
| `MissionTransfer` | `include/te/gcs/mission_transfer.hpp` | Mission upload/download state machine with retries and read-back verification |
| `TlogWriter/Reader` | `include/te/tlog.hpp` | Telemetry logs compatible with Mission Planner, MAVProxy and QGroundControl |
| Flight-data structures | `include/te/{histogram,timeseries,quadtree,geo}.hpp` | Log-linear histogram, ring history + LTTB, quadtree, RDP, survey-grid planner, geodesy |
| `SimVehicle` | `include/te/sim/sim_vehicle.hpp` | Deterministic copter and fixed-wing simulator speaking real MAVLink with ArduPilot conventions |

The reasoning behind the concurrent parts (memory orderings, why a textbook seqlock is undefined
behaviour, the back-pressure policy) is written up in [docs/DESIGN.md](docs/DESIGN.md).

## Build and run

Requires CMake 3.16+ and a C++17 compiler (GCC, Clang or MSVC). CI builds Linux, macOS and Windows.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

Fly a complete mission with no hardware and no network (simulator → pipeline threads → mission
protocol → autonomous survey → landing), at 20x real time:

```bash
./build/examples/fly_mission
```

```
[    1.0 s] vehicle 1 online: multirotor, autopilot 3, mode STABILIZE, 14 satellites, battery 100 %
[    1.0 s] survey plan: 2.52 ha field, 10 waypoints, 1051 m of track
[    1.6 s]   vehicle: Flight plan received: 13 items
[    1.6 s] mission uploaded and acknowledged
[    2.3 s] mission read back: 13 items, identical
[    3.1 s] mode GUIDED
[    3.1 s]   vehicle: Arming motors
[    4.0 s] armed
[    4.1 s]   vehicle: Mission: 1 Takeoff
[    5.0 s] mission started (AUTO)
...
Flight complete
  flight time         233 s (simulated)
  distance flown      1452 m, max altitude 25.0 m
  mission             12 items, last item reported reached: #12, landed 0.0 m from home
  battery             86 % remaining
  vehicles on link    2
  telemetry           23258 frames, 889400 bytes, 0 CRC errors, 0 unknown ids, 0 dropped chunks
  sequence gaps       0 frames (0.000 %)
  ingress -> state    p50 41.0 us, p99 73.7 us, max 234.2 us
OK
```

The same program flies a real autopilot. With [ArduPilot SITL](https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html)
listening on its default TCP port:

```bash
./build/examples/fly_mission --connect tcp:127.0.0.1:5760 --confirm-fly
```

A transcript of that run, and of the lost-acknowledgement experiment, is in
[docs/sitl-acceptance.md](docs/sitl-acceptance.md).

Other tools:

```bash
./build/examples/mavdump udp:14550                  # headless ground station: fleet table, message inspector, latency
./build/examples/mavdump data/sitl_survey_flight.tlog   # replay a recorded flight as fast as possible
./build/examples/tlog_info data/sitl_survey_flight.tlog --csv track.csv
./build/examples/lost_ack_probe tcp:127.0.0.1:5760 --confirm-upload   # drop the final MISSION_ACK on purpose
```

Options: `-DTE_BUILD_XVAL=ON` (cross-validation tests and the reference baseline in the parser
benchmark; downloads `mavlink/c_library_v2`), `-DTE_SANITIZE=address|thread|undefined`,
`-DTE_BUILD_TESTS/BENCH/EXAMPLES=OFF`.

## Using it

```cmake
add_subdirectory(mavlink-telemetry-engine)          # or FetchContent
target_link_libraries(my_gcs PRIVATE te::telemetry_engine)
```

```cpp
#include "te/gcs/command_encoder.hpp"
#include "te/pipeline.hpp"

te::Pipeline pipeline;                       // parser + dispatcher threads
pipeline.subscribe([](const te::mavlink::Frame& f) { /* dispatcher thread: every valid frame */ });
pipeline.start();

// Link thread: receive straight into the pipeline, no intermediate copy.
if (te::Chunk* chunk = pipeline.begin_chunk()) {
    const auto n = recv(sock, chunk->data, te::Chunk::kCapacity, 0);
    if (n > 0) pipeline.commit_chunk(static_cast<std::size_t>(n));
}

// UI thread, at display rate: a consistent copy, without taking a lock.
for (std::size_t i = 0; i < pipeline.vehicles().count(); ++i) {
    const te::VehicleState v = pipeline.vehicles().snapshot(i);
    draw(v.lat_deg, v.lon_deg, v.heading_deg, te::flight_mode_name(v.autopilot, v.mav_type, v.custom_mode));
}

// Commands are plain byte vectors, ready for any transport.
te::gcs::CommandEncoder gcs;                 // system 255, like Mission Planner
send(sock, gcs.arm(1, true));
send(sock, gcs.takeoff(1, 20.0f));
```

`PipelineConfig::threaded = false` runs the same code with no threads at all (parse and dispatch
inside `push()`), which is how the WebAssembly build of the ground station uses it.

## How it was verified

* **Unit and stress tests** (`tests/`, doctest): the ring under concurrent load, lost-wake-up and
  torn-read stress for `Signal` and `SeqLock`, the parser fed a noisy stream split at every
  possible position and at random positions, corrupted lengths and checksums, the mission state
  machine over a link that drops 10 % and 30 % of frames in both directions.
* **Cross-validation against the reference implementation** (`tests/test_xval.cpp`,
  `-DTE_BUILD_XVAL=ON`): every typed message and every field is encoded here and decoded by
  `mavlink/c_library_v2` and the other way round, in MAVLink 1 and 2; the complete CRC table is
  compared; a long mixed stream must yield byte-identical frames from both parsers.
* **Sanitizers**: the whole suite, including the end-to-end flight, runs clean under
  AddressSanitizer + UndefinedBehaviorSanitizer and under ThreadSanitizer.
* **A real autopilot**: ArduPilot SITL (ArduCopter 4.7.3) from a cold boot: wait out the pre-arm
  checks, upload and read back a survey mission, arm, fly it, return and land.
* **End-to-end test in CI**: `fly_mission` against the built-in simulator is a CTest case, so the
  threaded pipeline, the mission protocol and the flight logic run on every platform.

Two things that testing against the real autopilot changed:

1. ArduPilot streams position messages with latitude = longitude = 0 until its estimator has an
   origin. The first cold-boot run reported 8,766 km flown. The registry now only accepts a
   position once it is real, and there is a test for it.
2. If the final `MISSION_ACK` of an upload is lost, the protocol's retry rule makes the ground
   station repeat the last item. ArduPilot answers that with `MAV_MISSION_ERROR` (PX4, going by
   its source, acknowledges again). `MissionTransfer` now resolves the ambiguity by reading the
   mission back and comparing it, instead of failing or guessing. Reproduce it on SITL with
   `lost_ack_probe`, which drops the acknowledgement on purpose.

## Limits

* MAVLink 2 signatures are framed correctly but not verified. No parameter or FTP protocol.
* One dialect (ardupilotmega, which includes common). Frames with an id outside it cannot be
  checksummed and are rejected and counted.
* One producer per `Pipeline`: use one pipeline per link.
* The simulator is kinematic (a rate-limited point mass), built for deterministic tests and demos,
  not for flight dynamics.
* Latency figures come from a small shared VM. I have not measured on a workstation or on an
  embedded target.

## Layout

```
include/te/        public headers (core, mavlink/, gcs/, sim/)
src/               library sources
tools/mavgen.py    code generator (official MAVLink XML → C++ and tests)
tests/             doctest suite, cross-validation, generated cases
bench/             parser, ring and pipeline benchmarks
examples/          fly_mission, mavdump, tlog_info, lost_ack_probe, a small POSIX/Winsock link
docs/              design notes, benchmark output, SITL acceptance transcript
data/              a telemetry log recorded from ArduPilot SITL
third_party/       MAVLink XML definitions (input of the generator)
```

## Licence

MIT. See [LICENSE](LICENSE) and [third_party/README.md](third_party/README.md).
