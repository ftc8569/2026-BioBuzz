# BioBuzz controller performance

Measured on December 29, 2026 on an Apple M1 Pro, macOS 26.6.2 arm64. The integrated Sideswipe controller at `ce4336d` is the baseline. The final desktop and JVM measurements use `fe8712e`. The Android controller now uses Kotlin throughout TeamCode. Converting the remaining 23 Java source files and consolidating shared logic kept all 25 named OpModes. The [Blood implementation](../../blood/README.md) runs locally as an independent desktop executable.

A separate Control Hub test observed a 5.8% shorter mean loop interval in the final Kotlin run with detailed telemetry enabled. [Control Hub comparison](control-hub.md)

## Results

These are per-frame **CPU workload timings on a development Mac**. A frame here is one iteration of the named calculation. SDK transactions, motors, real camera exposure and decoding, telemetry transmission, network latency and Android scheduling are outside the measurement. The workloads run at different rates and some are alternatives. Adding the rows would give a misleading estimate of loop time. See [loop profiling](../loop-profiling.md) for the separate interval and work metrics.

Each cell gives **median / batch p95 in nanoseconds per frame**. Time saved compares the two JVM medians.

| Workload | Original JVM | Blood | Final Kotlin | Kotlin time saved |
| --- | ---: | ---: | ---: | ---: |
| Match control | 116.37 / 129.23 | 98.63 / 103.52 | 75.85 / 82.84 | 34.8% |
| Autonomous shot gates | 85.12 / 92.61 | 18.23 / 19.04 | 56.80 / 58.43 | 33.3% |
| Mechanisms | 92.77 / 109.21 | 64.12 / 66.89 | 66.08 / 70.15 | 28.8% |
| HIVE fusion and aim | 239.10 / 323.40 | 272.13 / 282.55 | 89.03 / 101.40 | 62.8% |
| Auto Dog tracking | 4,047.77 / 4,769.37 | 1,797.20 / 1,870.28 | 2,207.52 / 2,364.26 | 45.5% |
| Raw-tag pose solver | 314,575.56 / 414,463.62 | 62,278.62 / 64,781.25 | 30,252.62 / 31,869.75 | 90.4% |

The final Kotlin implementation took less time on all six workloads. Blood was fastest on the autonomous shot checks, mechanisms and ball tracking. Its HIVE fusion median was 14% slower than the original. The largest Kotlin change was the raw-tag solver, which took 30.3 µs per solve, down from 314.6 µs. Moving its inner loop to reusable arrays cut allocation by 99.5%.

| JVM allocation per frame | Original | Final Kotlin | Reduction |
| --- | ---: | ---: | ---: |
| Match control | 150.75 B | 148.97 B | 1.2% |
| Autonomous shot gates | 5.13 B | 1.28 B | 75.0% |
| Mechanisms | 30.03 B | 1.63 B | 94.6% |
| HIVE fusion and aim | 345.66 B | 286.84 B | 17.0% |
| Auto Dog tracking | 17,560.03 B | 2,628.19 B | 85.0% |
| Raw-tag pose solver | 1,321,717.74 B | 6,043.24 B | 99.5% |

The baseline was captured before the port. A second five-process run of the original sources in an isolated worktree produced medians of 115.1, 84.8, 92.1, 230.0, 3,973.6 and 289,825.6 ns in table order. The solver took 7.9% less time in this repeat, the largest baseline variation. The final Kotlin version still improved all six medians against that run. The original measurements remain the reference.

The raw-tag solver is an alternate localization path. The regular match path consumes SnapScript packets and uses the HIVE fusion workload. Auto Dog starts at pixel detections. Its timing includes projection, track assignment, target selection and the drive law. Image segmentation is separate.

## What carried over from Blood

* The match controller owns one set of gamepad and wheel buffers. It samples inputs, runs one scheduler pass and commits outputs. Manual drive still has an early write path. Servo travel starts on a successful write. The feed pulse starts when the roller actually receives power.
* Flywheel feedback, voltage trim and the feed interlocks have explicit state. A single battery sample serves each frame. A failed shutdown write still allows the remaining ports to stop.
* HIVE fusion keeps an ordered, bounded pose history. The raw solver reuses numeric arrays throughout each fit. Fits have separate storage, so concurrent solves cannot overwrite one another. Small heading differences bypass trigonometric normalization.
* Each Auto Dog track owns its Kalman correction arrays. Projection and association reuse intermediate calculations. A tracker result is paired with the frame it consumed. Stale observations cannot extend the time a target may control the drive.
* Autonomous routes share geometry, command sequencing and guarded lifecycle transitions. Both collection routes retain their second shot. The Pedro tuning procedures keep static discovery methods. Their math is separately testable.

## Checks and interpretation

The control and match replays explicitly start at the original 3,240 RPM in both languages. Live match controls start at 1,642.5 RPM. Keep replay inputs fixed when tuning match presets so the recorded motor outputs remain comparable.

In the chassis replay, B is held on frames 56–60 with zero measured RPM.
The blocker stays at 0.0 while the trigger runs the intake. On frame 148
the encoder reaches 1,512 ticks/s (3,240 RPM) and the blocker moves to 0.92.
Feeding starts 28 × 25 ms frames later. Frame numbers start at zero.

The JVM runners use the [production TeamCode algorithms](../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode) and [fixed inputs](../../TeamCode/src/test/java/org/firstinspires/ftc/teamcode/bench). Blood independently implements those inputs and computations. Prefix checks compare the cumulative numeric result after each of 1,288 frame prefixes, with absolute tolerance 1e-8 and relative tolerance 1e-10. A checksum does not cover every intermediate value. Both final implementations passed. The largest absolute difference across all prefixes was 4.55e-13. The runner separately checks [recorded actuator values](actuators.json) from 220 control frames and one Stop frame in each of the two match modes. All 442 rows compare four drive motors, two flywheels, two intake motors and the blocker. Both implementations matched every recorded port. Camera tracking and turret motion have separate tests.

| Workload | Contents | Frames per batch | Warmup batches | Timed batches |
| --- | --- | ---: | ---: | ---: |
| control | Preset buttons, moving intercept, eligibility, blocker and roller commands | 256 | 32,000 | 10,000 |
| auto | Pose tolerance, interrupted feeding and autonomous shot timeout | 256 | 64,000 | 20,000 |
| mech | Flywheel LQR, trim, turret, four debounced beams and servo waypoints | 256 | 32,000 | 10,000 |
| hive | 100 Hz odometry with 25 Hz delayed camera packets, outages and aim changes | 256 | 18,000 | 8,000 |
| dog | 30 Hz observation stream with missed detections, reappearance and chase mode changes | 256 | 1,800 | 800 |
| solver | Four raw tags per solve, including an inconsistent tag in the last frame | 8 | 500 | 250 |

Each case runs in five fresh processes. Each process times full batches after warmup. The runner shuffles case order with the same five seeds in each implementation. The timer includes creating and resetting replay state and generating the inputs. Compilation, process startup, printing and cross-implementation verification are excluded. The table reports the median across the five process medians. The p95 column uses the median of the five batch p95 values divided by frames per batch. It cannot reveal individual loop stalls. Results are from one machine with normal OS activity. Interpret small differences cautiously.

The JVM used JetBrains Runtime 17.0.8.1 with a fixed 384 MiB heap. JVM allocation is measured on the benchmark thread with ThreadMXBean, including replay setup. Native Blood 0.0.26 used its release build. Native allocation counts were unavailable. [Baseline](baseline.json), [Blood](blood.json) and [Kotlin](kotlin.json) contain protocol, traces and individual process results, including p99 and mean.

## Simulator checks

The original JVM suite had one failure among 448 tests. The live-drive server accepted partial form submissions when a client disconnected. A focused reproduction demonstrated that a truncated drive command could move the simulated robot. The server now validates the complete request before replacing the gamepad state. Camera timestamps and odometry also use the same injected clock in the simulator. Both changes are covered by JVM tests.

The nominal red and blue collection routes finished in 15.6 simulated seconds and parked within 0.1 in of their respective targets. The tests supply centered turret calibration. Actual calibration is still required.

The optional collection stress check varies placement, battery voltage, flywheel performance, drive parameters, feed delay and other assumptions. Its 89 rows include 20 randomized red cases, the nominal case, 48 single-parameter changes and ten red/blue pairs. Among the 20 randomized cases every run finished and parked cleanly, but just 12 fired at least four balls. Six fired none, and two fired only two. Changing one assumption at a time exposed two sensitivities. At the low flywheel speed per volt the simulator fired no balls. With the longest feed delay it fired two. The rewrite keeps the existing calibration, feed interlocks and timeout.

In an initial two-worker run the original controller encountered a concurrent modification exception in INIT on one seed. With one worker and seed 1228, the original and final JVM controllers produced byte-identical [CSV output across all 89 runs](collection.csv). This simulator result does not establish real-world shot reliability.

Run the collection check from either worktree. The explicit output path keeps the checked-in replay fixture intact.

```sh
SIM_STRESS_THREADS=1 SIM_STRESS_ONLY=BioBuzzRed1_5 \
  SIM_STRESS_JSON="$PWD/TeamCode/build/sim/collection-stress.json" \
  tools/sim/stress.sh 20 1228
```

## Reproduce

The saved comparison covers the former continuous-rotation turret. Its
`mech` trace includes motor power and encoder feedback. Current controllers
emit servo position and timed readiness, so use a fresh JVM trace to verify
Blood. The saved comparison can still be printed with Python alone.

```sh
python3 tools/bench/report.py
export JAVA_HOME=$(/usr/libexec/java_home -v 17)
mkdir -p TeamCode/build/bench
python3 tools/bench/run.py jvm TeamCode/build/bench/final.json
python3 tools/bench/run.py blood TeamCode/build/bench/native.json --reference TeamCode/build/bench/final.json
```

To measure the original controller, use a separate worktree at `6e257e2`. That commit adds the benchmark and actuator fixtures to the unchanged `ce4336d` production sources. Configure the same SDK path there, then run the original JVM harness with the same JDK. Keep the reference files separate from new output.

```sh
git worktree add --detach ../BioBuzz-benchmark-base 6e257e2
(
  cd ../BioBuzz-benchmark-base
  python3 tools/bench/run.py jvm TeamCode/build/bench/original.json --reference docs/performance/baseline.json
)
python3 tools/bench/report.py --baseline ../BioBuzz-benchmark-base/TeamCode/build/bench/original.json
```

Scope includes the team's match logic, autonomous routes, diagnostic modes, calibration calculations, sensing and actuator decisions. The Robot Controller template, FTC runtime, third-party libraries, web UI, Python utilities and simulator stay in their host languages. Blood consumes recorded hardware and follower observations. The desktop comparison makes no claim about a deployable native Android port or a measured Control Hub loop rate.
