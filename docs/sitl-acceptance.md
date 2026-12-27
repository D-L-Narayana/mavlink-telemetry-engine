# Acceptance against a real autopilot

The built-in simulator is written by the same person as the engine, so it can only prove that the
two agree with each other. This document records the engine flying **ArduPilot's own flight code**
in software-in-the-loop (SITL): the unmodified ArduCopter firmware compiled for Linux, with a
physics model behind it.

* Autopilot: `ArduCopter V4.7.3` (git `d9c5097c`), the stable SITL binary published at
  `firmware.ardupilot.org/Copter/stable/SITL_x86_64_linux_gnu/`
* Parameters: ArduPilot's `Tools/autotest/default_params/copter.parm`
* Host: the same shared 2-vCPU Linux VM as the benchmarks, GCC 15.2

## Reproducing it

```bash
mkdir sitl && cd sitl
curl -fLO https://firmware.ardupilot.org/Copter/stable/SITL_x86_64_linux_gnu/arducopter
curl -fLO https://raw.githubusercontent.com/ArduPilot/ardupilot/master/Tools/autotest/default_params/copter.parm
chmod +x arducopter

# terminal 1: the autopilot. It waits for a TCP client on port 5760 before it boots.
./arducopter --model + --defaults copter.parm --home 17.5110,78.2752,545,0 --speedup 5

# terminal 2: the engine
./build/examples/fly_mission --connect tcp:127.0.0.1:5760 --confirm-fly
```

`--speedup 5` runs the physics five times faster than real time; `--speedup 1` is real time and
takes about five minutes. Delete `eeprom.bin` between runs for a cold boot with default parameters.

## A flight from a cold boot

`fly_mission` plans a lawnmower survey over a 2.5 ha field, uploads it, reads it back, waits for
the pre-arm checks, arms, flies the mission in AUTO, and follows the vehicle home. Lines starting
with `vehicle:` are the autopilot's own status texts. Unedited output, speed-up 5:

```text
[    0.0 s]   vehicle: RCInput: decoding UDP (Pulses)
[    0.0 s]   vehicle: Calibrating barometer
[    0.3 s]   vehicle: Barometer 1 calibration complete
[    0.3 s]   vehicle: Barometer 2 calibration complete
[    0.4 s]   vehicle: ArduPilot Ready
[    0.4 s]   vehicle: AHRS: DCM active
[    0.4 s]   vehicle: RC7: SaveWaypoint LOW
[    0.8 s]   vehicle: EKF3 IMU0 initialised
[    0.8 s]   vehicle: EKF3 IMU1 initialised
[    0.8 s]   vehicle: AHRS: EKF3 active
[    1.1 s]   vehicle: EKF3 IMU0 tilt alignment complete
[    1.1 s]   vehicle: EKF3 IMU1 tilt alignment complete
[    1.1 s]   vehicle: EKF3 IMU0 MAG0 initial yaw alignment complete
[    1.1 s]   vehicle: EKF3 IMU1 MAG0 initial yaw alignment complete
[    1.9 s]   vehicle: GPS 1: probing for u-blox at 230400 baud
[    1.9 s]   vehicle: GPS 1: detected u-blox
[    3.9 s] vehicle 1 online: multirotor, autopilot 3, mode STABILIZE, 10 satellites, battery 100 %
[    3.9 s] survey plan: 2.52 ha field, 10 waypoints, 1051 m of track
[    3.9 s]   vehicle: EKF3 IMU0 origin set
[    3.9 s]   vehicle: Field Elevation Set: 545m
[    3.9 s]   vehicle: EKF3 IMU1 origin set
[    4.0 s]   vehicle: Flight plan received
[    4.0 s] mission uploaded and acknowledged
[    4.0 s] mission read back: 13 items, identical
[    4.0 s] mode GUIDED
[    4.0 s]   vehicle: Arm: Gyros inconsistent
[    4.0 s]   vehicle: Arm: Need Position Estimate
[    6.0 s]   vehicle: PreArm: Need Position Estimate
[    6.0 s]   vehicle: Arm: Need Position Estimate
[    8.0 s]   vehicle: Arm: Need Position Estimate
[    8.2 s]   vehicle: EKF3 IMU0 is using GPS
[    8.2 s]   vehicle: EKF3 IMU1 is using GPS
[   10.1 s]   vehicle: Arming motors
[   10.1 s] armed
[   10.1 s] mission started (AUTO)
[   10.1 s]   vehicle: Mission: 1 Takeoff
[   10.1 s]   vehicle: Mission: 1 Takeoff
[   11.2 s]   vehicle: EKF3 IMU0 MAG0 in-flight yaw alignment complete
[   11.2 s]   vehicle: EKF3 IMU1 MAG0 in-flight yaw alignment complete
[   13.2 s]   vehicle: Mission: 2 WP
[   15.5 s]   vehicle: Reached command #2
[   15.5 s]   vehicle: Mission: 3 WP
[   18.5 s]   vehicle: Reached command #3
[   18.5 s]   vehicle: Mission: 4 WP
[   20.1 s]   vehicle: Reached command #4
[   20.1 s]   vehicle: Mission: 5 WP
[   24.5 s]   vehicle: Reached command #5
[   24.5 s]   vehicle: Mission: 6 WP
[   25.6 s]   vehicle: Reached command #6
[   25.6 s]   vehicle: Mission: 7 WP
[   30.1 s]   vehicle: Reached command #7
[   30.1 s]   vehicle: Mission: 8 WP
[   30.1 s]   AUTO   alt  25.0 m  speed  3.3 m/s  hdg  53  wp 8/12  dist-to-wp   29 m  batt 75 % (12.6 V)
[   31.2 s]   vehicle: Reached command #8
[   31.2 s]   vehicle: Mission: 9 WP
[   35.8 s]   vehicle: Reached command #9
[   35.8 s]   vehicle: Mission: 10 WP
[   37.5 s]   vehicle: Reached command #10
[   37.5 s]   vehicle: Mission: 11 WP
[   41.4 s]   vehicle: Reached command #11
[   41.4 s]   vehicle: Mission: 12 RTL
[   50.1 s]   AUTO   alt  24.9 m  speed  0.0 m/s  hdg  91  wp 12/12  dist-to-wp    0 m  batt 50 % (12.6 V)
[   56.2 s]   vehicle: SIM Hit ground at 0.500104 m/s
[   56.6 s]   vehicle: Disarming motors

Flight complete
  flight time         48 s (wall clock; a simulator may run faster than real time)
  distance flown      1406 m, max altitude 25.0 m
  mission             12 items, last item reported reached: #12, landed 0.0 m from home
  battery             43 % remaining
  vehicles on link    1
  telemetry           39122 frames, 1472694 bytes, 0 CRC errors, 0 unknown ids, 0 dropped chunks
  sequence gaps       0 frames (0.000 %)
  ingress -> state    p50 36.9 us, p99 172.0 us, max 21850.6 us
OK
```

What this run exercises:

* **Framing and checksums**: 39,122 frames from an implementation the engine has never seen,
  with 0 CRC errors, 0 unknown ids and 0 sequence gaps. The recorded flight below contains 41
  different message types.
* **Mission protocol**: 13 items uploaded (item 0 is the home position by ArduPilot convention)
  and read back identical. ArduPilot asks for items with the deprecated `MISSION_REQUEST`
  rather than `MISSION_REQUEST_INT`; the transfer accepts both.
* **Command protocol under refusal**: the first arming attempts are rejected (`Gyros inconsistent`,
  `Need Position Estimate`) because the estimator has not converged yet. The program keeps the
  refusals visible and retries until the vehicle accepts, six seconds later.
* **Flight state**: mode, waypoint index, distance to waypoint, battery and landing detection
  all come from the lock-free vehicle registry.

The same flight was repeated at speed-up 1 (real time) and 10. The real-time run is the one stored
in [`data/sitl_survey_flight.tlog`](../data/sitl_survey_flight.tlog): 37,803 frames over 277 s,
0 CRC errors, 0 sequence gaps. Replay it with `./build/examples/mavdump data/sitl_survey_flight.tlog`.

The maximum ingress-to-state latency above (21.9 ms) is one scheduling stall: the autopilot, its
physics at five times real time and the engine's three threads share two virtual cores. The
median was 36.9 µs. Latency on an idle machine is in [benchmarks.md](benchmarks.md).

## Losing the final acknowledgement on purpose

A mission upload ends with one `MISSION_ACK` from the vehicle. If the radio drops that packet, the
ground station cannot know whether the vehicle stored the mission. The protocol's answer is to
time out and repeat the last item. `lost_ack_probe` throws the first acknowledgement away and
prints what happens next:

```bash
./build/examples/lost_ack_probe tcp:127.0.0.1:5760 --confirm-upload
```

```text
uploading 9 items to vehicle 1
   GCS     -> MISSION_COUNT
   GCS     -> MISSION_ITEM_INT
   GCS     -> MISSION_ITEM_INT
   GCS     -> MISSION_ITEM_INT
   GCS     -> MISSION_ITEM_INT
   GCS     -> MISSION_ITEM_INT
   GCS     -> MISSION_ITEM_INT
   GCS     -> MISSION_ITEM_INT
   GCS     -> MISSION_ITEM_INT
   GCS     -> MISSION_ITEM_INT
   vehicle -> MISSION_ACK type 0      ** dropped on purpose **
   GCS     -> MISSION_ITEM_INT
   vehicle -> MISSION_ACK type 1 (MAV_MISSION_ERROR)
   GCS     -> MISSION_REQUEST_LIST
   GCS     -> MISSION_REQUEST_INT
   GCS     -> MISSION_REQUEST_INT
   GCS     -> MISSION_REQUEST_INT
   GCS     -> MISSION_REQUEST_INT
   GCS     -> MISSION_REQUEST_INT
   GCS     -> MISSION_REQUEST_INT
   GCS     -> MISSION_REQUEST_INT
   GCS     -> MISSION_REQUEST_INT
   GCS     -> MISSION_REQUEST_INT
   GCS     -> MISSION_ACK
result: DONE in 1.27 s, the mission stored on the vehicle is identical to the one sent
```

ArduPilot had already closed the transfer, so it answers the repeated item with
`MAV_MISSION_ERROR`. A ground station that takes that at face value reports "upload failed" for a
mission that is in fact stored correctly. `MissionTransfer` treats the error as "unknown", reads
the mission back, compares every field, and only then reports success or failure.

PX4 handles the same situation differently: its `mavlink_mission.cpp` recognises the repeated
final item as a duplicate and acknowledges again. That is from reading PX4's source; PX4 was not
run here. Both behaviours are covered by unit tests against the built-in simulator
(`tests/test_mission_transfer.cpp`, `SimConfig::reack_repeated_final_item`).

## What the real autopilot changed in the code

1. **Positions before the estimator has an origin.** ArduPilot streams `GLOBAL_POSITION_INT` with
   latitude = longitude = 0 for the first seconds after boot. The first cold-boot run reported
   8,766 km flown: the distance from 0° N 0° E, in the Gulf of Guinea, to the simulated field near
   Hyderabad. The registry now ignores a
   position until it is real, and there is a regression test.
2. **The lost acknowledgement** described above: read-back verification was added because of it.
3. **`HEARTBEAT.mavlink_version`**: found by the cross-validation tests rather than SITL, but in
   the same spirit. The reference library fills this field in for the caller; the generated
   encoder here now does the same.

## Not covered

* PX4, and ArduPilot vehicle types other than Copter, were not flown.
* A real radio link. Loss, duplication, reordering and corruption are simulated in the unit tests
  (`tests/test_parser.cpp`, `tests/test_mission_transfer.cpp`), not measured over the air.
