# BioBuzzTeleOp loop timing

`BioBuzzTeleOp` measures every call to the major loop sections using a monotonic
nanosecond clock. It publishes one-second windows in milliseconds:

- Driver Station and Panels telemetry: rows beginning with `Timing:`.
- Robot Controller logs: tag `BioBuzzLoop`, one report per second.

Each row contains `avg`, `max`, and `n` (number of calls in that window). The maximum
retains occasional stalls that an average would hide. A section that did not run
is marked `not called in this window`; it is not counted as a zero-duration call.
The first report appears after one second of active operation. Formatting is done
once per report, and telemetry reuses those strings between reports.

## Toggle detailed logging

Click **Gamepad 1's right stick** to toggle detailed diagnostics. Detailed logging
starts enabled. Release and click again to switch back.

When disabled, Driver Station and Panels still display `Loop interval (ms)` and
all `Timing:` rows. Section profiling and `BioBuzzLoop` reports continue without
resetting the measurement window. Quiet mode skips detailed telemetry, the
Panels field plot, and diagnostics-only motor reads. Turning details back on
starts fresh drive encoder deltas and field trails.

Detailed telemetry samples drive encoders and diagnostic shooter readings at
the display cadence (at most 20 frames per second). Drive encoder deltas
represent travel since the preceding display sample. Active LQR reads shooter
1 velocity on every control frame. Hub bulk reads run once for each hub needed
in that frame. Robot controls, Pinpoint localization, and background voltage
polling run on their normal schedules in both display modes.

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
| Hub bulk read transactions | Explicit bulk fetch from each hub needed for control or detailed telemetry |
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
