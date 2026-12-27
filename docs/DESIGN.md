# Design notes

This document explains the reasoning behind the concurrent parts of the engine: what each
primitive guarantees, why the chosen memory orderings are sufficient, and which trade-offs were
made deliberately. File references are relative to the repository root.

## 1. Threading model

```
 link thread          parser thread             dispatcher thread            logger thread
 -----------          -------------             -----------------            -------------
 recv() ──► chunk ring ──► framing + CRC ──► frame ring ──► VehicleRegistry      log ring ──► .tlog
            (SPSC)                           (SPSC)        MsgStats, handlers ▲
                              └────────────────────────────────────────────────┘
                                                               │ SeqLock snapshots
                                                               ▼
                                                          UI / any reader
```

Every arrow between threads is a single-producer/single-consumer queue. That is not an accident:
a pipeline of stages with exactly one writer and one reader per hop is the cheapest correct
topology, and it lets every queue be wait-free without compare-and-swap loops.

Why three stages instead of doing everything in the receive thread:

* **The receive thread must return to `recv()` quickly.** A UDP socket buffer that is not drained
  drops datagrams in the kernel, silently. Copying into a ring slot and returning is the smallest
  possible amount of work.
* **Subscribers must not be able to stall parsing or logging.** A slow handler only backs up the
  frame ring; the log (the flight's black box) is fed by the parser, before dispatch.
* **Disk latency must never reach telemetry.** The logger has its own ring and is the only thread
  that touches the file.

`PipelineConfig::threaded = false` removes all threads and runs parse + dispatch inside `push()`.
It exists for single-threaded targets (WebAssembly) and makes most tests deterministic.

## 2. `SpscRing<T>` (`include/te/spsc_ring.hpp`)

Bounded, wait-free, one producer and one consumer.

* `tail_` is written only by the producer, `head_` only by the consumer. Each side reads the
  other's index with `memory_order_acquire` and publishes its own with `memory_order_release`.
  That is enough: the release store of `tail_` happens-after the element was written into its
  slot, so a consumer that observes the new `tail_` also observes the element. Nothing here needs
  `seq_cst`.
* Indices are free-running `size_t` counters; the slot is `index & mask`. Unsigned wrap-around is
  well defined and `tail - head` is the fill level even across the wrap.
* Each side keeps a **cached copy of the other side's index** and only re-reads the shared atomic
  when the cache says "full" or "empty". In steady state a push touches no cache line the consumer
  writes, which removes the cache-line ping-pong that dominates a naive ring.
* `head_`/`tail_` (with their private caches) sit on separate 64-byte lines to avoid false sharing.
* Slots are constructed once. The **two-phase API** (`try_begin_push` → write in place →
  `commit_push`; `front` → read in place → `pop`) lets large elements be built inside the slot:
  the pipeline `recv()`s directly into a `Chunk` slot and parses frames directly out of it.

Measured against a bounded mutex + condition-variable queue: see `docs/benchmarks.md`.

## 3. `Signal` (`include/te/signal.hpp`): sleeping without lost wake-ups

A lock-free queue has no way to block. "Check the queue, then wait on a condition variable" is
wrong: the producer can publish between the check and the wait, and the consumer sleeps forever
(or until a timeout) with data in the queue.

`Signal` uses the classic store-buffering (Dekker) pattern:

```
consumer                                   producer
sleepers_ += 1                             publish element
full fence (seq_cst)                       full fence (seq_cst)
if (!ready()) cv.wait(lock)                if (sleepers_ != 0) { lock; unlock; notify }
```

With a sequentially consistent fence on both sides, at least one of the two loads observes the
other side's store: either the consumer sees the element (and does not sleep) or the producer sees
the sleeper (and notifies). The producer takes the mutex briefly before notifying so that the
notify cannot fall into the window between the consumer's predicate check and its `wait()`.
A producer that is faster than the consumer never touches the mutex: `notify()` is one fence and
one load.

Workers back off in three steps: spin (`pause`), `yield`, then park on the `Signal`. The parked
wait also has a timeout as defence in depth. The test `Signal: no lost wake-ups in a ping-pong
stress` forces the consumer to park before almost every one of 20,000 hand-offs, with a 5 s park
timeout, so a single lost wake-up would blow the test's time budget.

## 4. `SeqLock<T>` (`include/te/seqlock.hpp`): publishing state to readers

The dispatcher updates each vehicle's state hundreds of times per second; a UI reads it at
display rate. A mutex would let a reader that is descheduled while holding it stall telemetry.
With a seqlock the writer never waits and readers retry if a write raced with them.

The textbook version copies a plain struct while it may be concurrently written. Discarding the
torn copy does not make that legal: it is a data race, i.e. undefined behaviour in the C++ memory
model, and ThreadSanitizer rightly reports it. Here the payload is an array of
`std::atomic<uint64_t>` written and read with relaxed operations. The machine code is the same,
the program is well defined, and the TSan build is clean.

Ordering: the writer makes the sequence odd, issues a release fence, writes the words, then stores
the even sequence with release. The reader loads the sequence (acquire), copies the words, issues
an acquire fence and re-checks the sequence. If both reads returned the same even value no write
overlapped the copy.

`VehicleRegistry` keeps a writer-private working copy per vehicle and publishes it through a
`SeqLock` after each frame. Slots are claimed with a write-once atomic system id, so readers can
iterate the fleet without locks while vehicles appear.

## 5. Back-pressure and loss policy

Queues are bounded, so the policy when one fills up has to be explicit:

| Queue | When full | Why |
|---|---|---|
| frame ring (parser → dispatcher) | the parser waits | frames already validated are not thrown away; the stall propagates upstream |
| chunk ring (ingress → parser) | new input is dropped **and counted** at ingress | the cheapest place to drop, before any work was spent; the link thread never blocks |
| log ring (parser → logger) | the record is dropped **and counted** | a stalled disk must never delay live telemetry |

Every drop is visible in `PipelineStats` (`chunks_dropped`, `bytes_dropped`, `log_dropped`), and
per-vehicle sequence gaps are tracked from the MAVLink sequence numbers, so loss is never silent.

## 6. The parser (`include/te/mavlink/parser.hpp`)

* **Block oriented.** The reference C library is a byte-at-a-time state machine. Links deliver
  blocks (datagrams, serial reads), so this parser scans a block, validates each frame in place
  and hands out a non-owning `FrameView`. Frames that are complete inside the caller's buffer are
  never copied by the parser.
* **Carry buffer.** Only the tail of a block that ends mid-frame is kept (less than one frame).
  The parser remembers how many bytes that candidate still needs, so trickling input costs a
  compare and a byte store until the frame can be decided.
* **Resynchronisation.** A candidate that fails validation costs exactly one byte: scanning
  resumes at the next byte. A corrupted length field therefore cannot swallow the valid frames
  behind it (tests: `a corrupted frame is dropped ...`, `corrupting the length field ...`).
* **Stale candidates.** A stray start byte with a large bogus length would otherwise hold back
  real frames until enough bytes arrive; `flush_stale()` abandons it after the link has been idle.
* **Validation.** CRC-16/MCRF4XX seeded with the per-message `CRC_EXTRA`. A frame whose message id
  is not in the dialect table cannot be validated and is rejected, as are unknown incompat flags
  (as the specification requires). MAVLink 2 signatures are framed but not verified.

## 7. Generated message code (`tools/mavgen.py`)

`tools/mavgen.py` reads the official XML definitions and generates the `CRC_EXTRA`/length table
for all 326 messages of the ardupilotmega dialect, typed structs with `encode`/`decode` for the
messages a ground station uses, and the cross-validation tests. Wire order (fields sorted by type
size, extensions last), `CRC_EXTRA` derivation and MAVLink 2 zero-trimming follow the
specification; decoding reads trimmed fields as implicit zeros.

Nothing is taken on trust: `tests/test_xval.cpp` round-trips every typed message, every field,
in both directions against `mavlink/c_library_v2`, compares the full CRC table and feeds a long
mixed stream through both parsers.

## 8. `MissionTransfer` (`include/te/gcs/mission_transfer.hpp`)

The mission protocol as an explicit state machine, independent of transport and clock (the owner
passes frames, the time and a send function), which is what makes it testable against a lossy
link with a deterministic random generator.

The interesting case is a lost final `MISSION_ACK`. The vehicle has stored the mission and stops
talking; the ground station cannot distinguish that from a lost final item. The specification says
to repeat the last item. PX4 then acknowledges again (from its source, not run here). ArduPilot
(verified on SITL 4.7.3) answers `MAV_MISSION_ERROR`, because for it the transfer is over. That
reply is ambiguous, so the state machine reads the mission back and compares it with what it
sent: identical means success, anything else is a failure. It never reports success on a guess.

## 9. Data structures for flight data and maps

* `LatencyHistogram`: log-linear buckets (16 per power of two), fixed 5.5 KiB, at most 6.25 %
  relative error, record is a handful of instructions. Lets the pipeline measure every frame.
* `RingHistory<T>` + `lttb()`: fixed-capacity time series and Largest-Triangle-Three-Buckets
  downsampling, so a chart draws a few hundred points that still show every spike.
* `simplify_rdp()`: iterative Ramer-Douglas-Peucker for flight trails.
* `QuadTree<T>`: point quadtree with range and nearest-neighbour queries, for picking map objects.
* `survey_grid()`: lawn-mower coverage path for an arbitrary polygon (scan-line intersection in a
  rotated local frame).
* `geo`: haversine, bearing, destination, local tangent plane and Web-Mercator tile maths.

## 10. Things deliberately left out

* MAVLink 2 signature verification, parameter protocol, FTP, and dialects other than ardupilotmega.
* Multi-producer ingress: one `Pipeline` per link is the intended use.
* A futex-based wait: `std::condition_variable` is portable, and the fast path never reaches it.
