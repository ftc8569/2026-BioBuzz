# BioBuzzTeleOp loop timing

`BioBuzzTeleOp` measures every call to the major loop sections using a monotonic
nanosecond clock. Quiet mode is the default. Driver Station telemetry refreshes at up to
5 Hz and displays the current loop interval and a one-second summary with
average, p95, p99, and maximum. Pollen occupancy and automatic match status
stay visible.

Click **Gamepad 1's right stick** to show detailed per-stage timing, shooter
and vision readings, and the Panels field plot. Driver Station and Panels update at up to
10 Hz. The field plot runs on separate frames at up to 5 Hz and retains 45
samples per trail. Slow loops skip missed updates. Detailed timing reports go to
the `BioBuzzLoop` Robot Controller log once per second. Only stages that ran
during the window are listed. Click again to return to quiet mode.

The synchronous NextFTC TeleOp commits joystick drive before polling sensors in automatic mode. Pinpoint
and vision fusion update at up to 50 Hz while the shoot request is idle and on
each control frame while aiming or chasing. The chassis-aim mode updates pose every frame.
Drive encoder deltas are sampled for chassis-aim details only. Active LQR
samples the primary flywheel every frame. Beam and turret reads share the hub
cache with any required motor feedback.

## BioBuzz Async SDK TeleOp

This experimental OpMode shares the NextFTC commands, telemetry and actuator
outputs. The APK on this branch excludes BlazeFTC. After the starting pose is
set, the OpMode primes the hub inputs once and starts a single SDK polling
thread. Each poll takes one bulk packet per hub. Digital beams use the
configured SDK 12 digital ports directly in those packets, avoiding separate
pin-direction queries. The turret uses raw ticks. The flywheel uses the
magnitude of the driveFL velocity. Debounce and LQR use the sample clock so
repeating a frame does not manufacture new evidence of readiness.

Pinpoint is polled at intervals of at least 15 ms. A bad status, failed read,
nonfinite state or expired pose disables pose assistance. Failed reads back off
for 100 ms, then a fresh READY sample can restore assistance. A fake hub
response or bulk data older than 50 ms ends the OpMode and runs normal output
shutdown. The age budget starts before the first transaction. A prolonged
I2C stall can therefore also stop the OpMode. Both limits are experimental.
Writes, telemetry and contention for the SDK transport can still delay a loop.

In quiet and detailed modes, capture the one-second `BioBuzzSdk` lines.
Compare window mean, tail p95 and maximum interval, then difference the
cumulative frame, complete bulk poll, valid pose, rejected pose and unavailable
frame counters. The percentiles cover the latest 1,024 intervals per window.
A fast controller can reuse many snapshots. The foreground bulk and Pinpoint
timings measure access to snapshots, not bus latency. Keep quiet and detailed
runs separate, and compare identical driver inputs and camera availability.
A 0.3 ms interval is an unverified target.

The standard TeleOp tolerates short hub dropouts instead. It never decodes a
fake packet. Until a good read, it holds the last sensor values, keeps driving,
and stops the turret and automatic feed. It ends the OpMode after at least three
consecutive failures spanning 500 ms.

### Isolating communication failures

The [previous runs](performance/control-hub.md) recorded two different links
failing. The logs do not establish one cause. With robot power off, change
one item at a time and compare the same short, secured test.

1. For `I2C_TIMEOUT_SDA_STUCK`, inspect the Pinpoint connection on Control Hub
   173 bus 1. Reseat both ends and try a known-good four-pin cable. If the
   fault persists, isolate the port by moving to another available external
   I2C bus and updating the active configuration to match. Check for a stable
   READY status and increasing pose counts. A failed bus can require a full
   power cycle. See the [FTC I2C discussion](https://ftc-community.firstinspires.org/t/i2c-timeout-sda-stuck-error/1068).
2. For module 3 timeouts, inspect both ends of the three-pin RS485 link and
   the Expansion Hub power connection. Substitute known-good cables one at a
   time. Check for timeouts during driving and again during Stop. See
   [REV's hub troubleshooting guide](https://docs.revrobotics.com/duo-control/troubleshooting-the-control-system/expansion-hub-troubleshooting).
3. A missing webcam is a separate failure. Verify the active configuration
   matches the connected webcam serial before including vision in a benchmark.

## Scheduler and total-loop measurement

BioBuzzTeleOp works around duplicate scheduling in the pinned NextFTC 1.0.0:
its base OpMode explicitly runs the command manager before `onUpdate`, while its
default manager component would run it again in `postUpdate`. TeleOp wraps that
component to suppress only the second `postUpdate` pass. Other manager lifecycle
hooks, including initialization and shutdown, remain delegated to NextFTC.

The total timer is the first component: it starts before other pre-update hooks
and ends after the reverse-order post-update hooks, including bulk-cache clearing.
Driver and mechanism callback counts should now roughly match the loop count,
rather than being double it. Counts can differ by one at a reporting-window
boundary because the snapshot occurs before the current loop has completed.
A local regression runs the real NextFTC lifecycle with fake command durations
and checks both single execution and the full measured total. Recheck this
workaround if the NextFTC dependency is upgraded.

## What is measured

| Section | Includes |
| --- | --- |
| Loop interval | Time between successive loop starts, including between-loop scheduling delays |
| Loop work total | Work between the NextFTC pre-update and post-update hooks, including reporting and bulk-cache clearing |
| Drive total | The entire driver-control callback, including its nested sections |
| Hub cache refresh and explicit bulk reads | Clear hub caches and prime them for required motor feedback |
| Pollen beam and turret reads | Beam and turret reads, including on-demand hub transactions |
| Drive encoder reads | Four cached drive encoder reads and delta calculations on detailed display frames |
| Pinpoint location read | Normal Pinpoint update and pose conversion |
| Pinpoint initial pose write | Starting-pose write when the OpMode starts |
| Vision and odometry estimates | Cached camera frame, field coordinates, and vision fusion or aim projection |
| Pedro hold update | Shooting hold setup, calculation, or release from the current Pinpoint snapshot |
| Drive motor output commit | Changed drive motor commands from the current frame |
| Drive telemetry build | Drive and aim telemetry entries on detailed display frames |
| Mechanisms total | The entire shooter/intake callback, including nested sections |
| Shooter control total | Shooter mode selection and shooting/off/reverse update |
| Shooter encoder and velocity reads | Primary velocity for LQR, plus both positions and secondary velocity on detailed display frames |
| Shooter LQR calculation | Voltage feedback from the primary flywheel |
| Shooter motor output commit | Changed flywheel motor commands from the current frame |
| Blocker servo output commit | Changed blocker servo commands from the current frame |
| Intake motor writes | Both intake power setters |
| Main telemetry build and getters | Main telemetry entries, their getters/formatting, and timing reporting |
| Field plot build and publish | Panels field trails and position markers on detailed display frames |
| Telemetry update both outputs | JoinedTelemetry update call |
| Driver Station telemetry update | Driver Station delegate update call |
| Panels telemetry update | Panels delegate update call |
| Timing report overhead | Statistics snapshot, report formatting/logging when due, and adding timing telemetry rows |
| Async voltage sensor poll (background) | All voltage-sensor reads on the background worker |

Totals include their child measurements: do **not** add every row together.
Telemetry update measures the API call, not end-to-end radio/network delivery.
TeleOp measures hub bulk fetches separately from cached encoder reads. Voltage polling runs
concurrently, so its duration is **not** part of the main loop's measured work,
although shared hub communication can still delay main-thread hardware calls.

The profiler holds its counter lock only while recording or copying statistics,
never while accessing hardware. It is enabled by TeleOp; other OpModes retain
their existing behavior without per-section profiling.
