# Benchmarks

Everything below is the unedited output of the three programs in `bench/`, run one after another
on an otherwise idle machine. Reproduce with:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DTE_BUILD_XVAL=ON   # XVAL adds the reference-parser baseline
cmake --build build --parallel
./build/bench/bench_parser && ./build/bench/bench_ring && ./build/bench/bench_pipeline
```

## Read this first: the test machine

The numbers were taken on a **shared cloud VM with 2 virtual CPUs** (Intel Xeon @ 2.90 GHz,
GCC 15.2, `-O3`), not on a workstation. That matters in two ways:

* Single-threaded results (parser, CRC, decode) are representative of the code.
* Multi-threaded results are pessimistic. The pipeline benchmark runs a load generator plus two
  worker threads on two virtual cores that are shared with other tenants. Medians reflect the
  pipeline; the tail percentiles (p99.9, max) are the operating system and hypervisor
  time-slicing threads. The benchmark prints a control experiment (waking one parked thread with
  no pipeline involved) so that this can be checked rather than taken on trust: its tail is of
  the same order as the pipeline's.

No number here was extrapolated. Run the programs on your own hardware for your own numbers.

## MAVLink parser

Machine: Intel(R) Xeon(R) Processor @ 2.90GHz, 2 hardware threads. Compiler: gcc 15.2.0. Build: optimised.

Input: 1845376 bytes, 58440 frames (mean 31.6 bytes/frame), parsed 20 times per row, single thread.

| parser | throughput | frame rate | per frame | vs reference |
|---|---|---|---|---|
| reference C library (`mavlink_parse_char`, byte at a time) | 272 MB/s | 8.60 M frames/s | 116.2 ns | - |
| te::Parser, 64 KiB blocks, zero-copy views | 2300 MB/s | 72.83 M frames/s | 13.7 ns | 8.5x |
| te::Parser, 1400-byte datagrams, zero-copy views | 1769 MB/s | 56.03 M frames/s | 17.8 ns | 6.5x |
| te::Parser, 1400-byte datagrams, copy into owning Frame | 1539 MB/s | 48.75 M frames/s | 20.5 ns | 5.7x |
| te::Parser, 64-byte reads (serial port) | 837 MB/s | 26.52 M frames/s | 37.7 ns | 3.1x |
| te::Parser, 1 byte at a time (worst case) | 181 MB/s | 5.72 M frames/s | 174.9 ns | 0.7x |

Both parsers extracted the same 58440 frames with identical checksums: yes.

### CRC-16/MCRF4XX

| implementation | one long buffer | per 32-byte frame |
|---|---|---|
| shift/xor (reference formulation) | 395 MB/s | 71.2 ns |
| byte-wise lookup table | 423 MB/s | 44.7 ns |
| slicing-by-8 (default) | 3004 MB/s | 12.4 ns |

Results identical: yes.

### Typed decode

ATTITUDE / GLOBAL_POSITION_INT payload to struct: 6.3 ns per message.

### How the parser got here

The first version of this benchmark showed the block parser only 2.3x faster than the reference
library, at 52 ns per frame, so it was profiled instead of published:

| step | per frame (64 KiB blocks, views) | per frame (datagrams, copy to `Frame`) |
|---|---|---|
| byte-wise table CRC, `memcpy` for the frame copy | 52.3 ns | 95.5 ns |
| slicing-by-8 CRC | 14.1 ns | 44.2 ns |
| inlined block copy instead of variable-length `memcpy` | 13.7 ns | 20.5 ns |

* **CRC.** A byte-wise CRC has a loop-carried dependency (crc → xor → table load → xor → crc),
  about 7 cycles per byte regardless of how wide the core is. Slicing-by-8 pays that chain once
  per eight bytes: 423 MB/s → 3004 MB/s on a long buffer, 44.7 ns → 12.4 ns per 32-byte frame.
* **Copy.** For a 30 to 60 byte frame whose length is only known at run time, a general
  `memcpy` call cost about 27 ns here (call, size dispatch and `rep movsb` start-up) against
  about 2.5 ns for copying 16-byte blocks inline with an overlapping last block.
* **One byte at a time** remains slower than the reference state machine (0.7x). That is the
  deliberate trade-off of a block parser: links deliver datagrams and multi-byte serial reads,
  and at 5.7 million frames per second the worst case is still four orders of magnitude above
  what a fleet produces.

## Queue hand-off: wait-free SPSC ring vs mutex + condition_variable

Machine: Intel(R) Xeon(R) Processor @ 2.90GHz, 2 hardware threads. Compiler: gcc 15.2.0. Build: optimised.

One producer thread, one consumer thread, capacity 8192, best of 3 runs.

| element | SpscRing | mutex queue | speed-up | order verified |
|---|---|---|---|---|
| 8-byte item | 140.0 M/s (7 ns) | 5.4 M/s (184 ns) | 25.7x | yes |
| MAVLink Frame (304 bytes) | 98.3 M/s (10 ns) | 5.0 M/s (201 ns) | 19.8x | yes |

The ring constructs elements in place (two-phase push), so a frame is written once; the mutex
queue copies it in and out under the lock.

## Threaded pipeline (ingress -> parser thread -> dispatcher thread -> vehicle state)

Machine: Intel(R) Xeon(R) Processor @ 2.90GHz, 2 hardware threads. Compiler: gcc 15.2.0. Build: optimised.

### Saturation throughput (lossless, producer waits when the ingress ring is full)

| configuration | end-to-end rate | bytes | frames delivered | ingress drops | log drops |
|---|---|---|---|---|---|
| latency recording off | 14.36 M frames/s | 453 MB/s | 1753200 | 0 | 0 |
| per-frame latency recording on | 9.05 M frames/s | 286 MB/s | 1753200 | 0 | 0 |
| per-frame latency recording on, .tlog writer on | 5.51 M frames/s | 174 MB/s | 1753200 | 0 | 941292 |

### Ingress-to-dispatch latency under paced load (every frame measured, 10 s per row)

| load | frames/s | p50 (us) | p99 (us) | p99.9 (us) | max (us) | mean (us) | drops |
|---|---|---|---|---|---|---|---|
| 2 vehicles, real telemetry rate (50 datagrams/s) | 100 | 28.7 | 98.3 | 408.6 | 408.6 | 31.6 | 0 |
| 20 vehicles equivalent (500 datagrams/s) | 1000 | 25.6 | 139.3 | 1769.5 | 8178.1 | 37.1 | 0 |
| stress: 2,000 datagrams/s x 10 frames | 20000 | 12.8 | 983.0 | 7864.3 | 12040.1 | 58.3 | 0 |
| stress: 10,000 datagrams/s x 10 frames | 100000 | 8.7 | 1703.9 | 4194.3 | 7977.1 | 53.0 | 0 |
| 2 vehicles, workers busy-polling instead of parking | 100 | 3.3 | 720.9 | 4858.6 | 4858.6 | 28.1 | 0 |
| control: wake one parked thread (500/s), no pipeline | - | 11.8 | 53.2 | 688.1 | 2010.8 | 16.3 | - |

By default the workers spin briefly, then yield, then park on a condition variable, so an idle
link costs no CPU. At low rates they are parked between datagrams and the latency is the time
the OS needs to wake two threads in sequence (compare the control row). Busy-polling removes
that at the price of two cores at 100 %: a deployment choice (PipelineConfig::spin_iterations).

Note: this machine has 2 hardware threads for the benchmark's load generator plus two pipeline
workers, so the tail percentiles above are dominated by OS time-slicing, not by the pipeline.

### Reading the pipeline numbers

* **Throughput.** Around 14 million frames per second end to end on two virtual cores; a vehicle
  sends 50 to 60 frames per second, so capacity is not the constraint. Recording the latency of
  every frame costs a clock read per frame, which is why that row is lower.
* **Log drops under saturation.** With the `.tlog` writer on and input far beyond what the
  logger thread can write on this machine, log records are dropped (and counted) while telemetry
  keeps flowing: that is the policy in `docs/DESIGN.md`, section 5, working as intended. At real
  rates (first two latency rows) nothing is dropped.
* **Latency.** At real telemetry rates the workers are parked between datagrams, so the median
  (about 30 µs) is two thread wake-ups in sequence; the control row measures one (about 12 µs).
* **Busy-polling** brings the median to about 3 µs but needs a core per worker. On this
  two-core machine it starves the other threads and makes the tail worse, which the row shows.
