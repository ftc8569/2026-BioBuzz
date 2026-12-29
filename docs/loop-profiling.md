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

Automatic match mode commits joystick drive before polling sensors. Pinpoint
and vision fusion update at up to 50 Hz while the shoot request is idle and on
each control frame while aiming or chasing. The chassis-aim mode updates pose every frame.
Drive encoder deltas are sampled for chassis-aim details only. Active LQR
samples the primary flywheel every frame. Beam and turret reads share the hub
cache with any required motor feedback.

## BioBuzz Blaze TeleOp

Blaze streams Pinpoint and one bulk request at a time per hub. The loop
installs one snapshot per hub before reading the beam, turret and motor
inputs. Missing or older-than-20-ms bulk packets trigger a synchronous SDK
refresh on that hub. A failed refresh stops the OpMode. Pinpoint samples
are checked every frame and stale poses disable assisted control.

Detailed logging adds cumulative `BioBuzzBlaze` counts for frames, unavailable
poses, distinct packets used per hub and SDK fallbacks. The hub count is
the number of snapshots consumed, not the packet rate on the wire.
The raw callback keys and 34-byte Lynx payload depend on BlazeFTC 0.1.68t
and SDK 12. Check both when changing either dependency.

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
