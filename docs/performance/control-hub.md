# Control Hub TeleOp comparison

Two driver-operated runs on December 29, 2026 compared the final Kotlin TeamCode from `fd6b52d` with the pre-Blood TeamCode from `ce4336d`. The final Kotlin run used the full roundtrip APK. For the baseline run, Sloth loaded the original TeamCode over that APK. Both runs used detailed telemetry. The `cam` webcam failed to open in both runs.

| Metric | Pre-Blood TeamCode | Final Kotlin | Difference |
| --- | ---: | ---: | ---: |
| Profiled loops | 5,571 | 3,408 | |
| Mean loop interval | 14.04 ms | 13.23 ms | 0.81 ms less (5.8%) |
| Median one-second window p95 | 50.58 ms | 46.59 ms | 3.99 ms less (7.9%) |
| Longest observed loop interval | 93.08 ms | 86.27 ms | 6.81 ms less |
| Mean loop work | 14.00 ms | 13.20 ms | 0.81 ms less |
| Mean control compute per loop | 0.136 ms | 0.111 ms | 0.025 ms less (18%) |
| Mean input read phase per loop | 7.44 ms | 7.16 ms | 0.28 ms less |
| Mean Pinpoint read per call | 5.41 ms | 5.41 ms | |
| Mean telemetry update per call | 13.42 ms | 13.77 ms | 0.35 ms more |
| Mean field plot per publish | 8.19 ms | 6.81 ms | 1.38 ms less |
| Mean vision and odometry computation per call | 0.140 ms | 0.062 ms | 0.079 ms less (56%) |

The rewrite's run had a shorter mean interval. On the hub, control computation accounted for about 1% of the average loop interval in either run. Input reads and detailed telemetry were much larger costs. The telemetry update, field plot, and Pinpoint rows are averages per invocation. They ran on a subset of loops, and some stages contain other stages.

These were separate driver-operated sessions of different lengths with no synchronized replay of gamepad inputs. The differences describe the observed runs. They do not isolate TeamCode as the cause of the full-loop difference. Auto Dog camera processing was unavailable in both runs. The Control Hub reported no fatal app error during the monitored runs.

The baseline capture contains 76 reported windows from 13:09:48.885 through 13:11:06.072 on the hub clock. The roundtrip capture contains 44 windows from 13:05:40.902 through 13:06:24.991. The mean interval weights each window mean by its loop count. The p95 row is the median of the reported window p95 values. The maximum is the largest reported window maximum. [Per-window timing data](control-hub.csv)

## Experimental BlazeFTC comparison

The figures above predate BlazeFTC. **BioBuzz Blaze TeleOp** runs the same match commands with [BlazeFTC 0.1.68t](https://github.com/owenpmckenna/blaze_ftc) sampling Pinpoint in the background. **BioBuzz NextFTC Kotlin TeleOp** retains synchronous reads. Both use the existing motor, servo and manual bulk-cache paths. The native library and package-private callback bridge require a full APK for the first installation. A TeamCode-only reload cannot supply them.

Pedro configures and zeros Pinpoint before streaming starts. The bridge reads the READY word from the same packet as pose and velocity because BlazeFTC's standard PositionData omits it. Verify the callback property, 40-byte packet prefix and READY bit before upgrading BlazeFTC. A missing, faulted, nonfinite or older-than-20-ms sample makes pose unavailable to assisted controls. Age starts at callback receipt, so it excludes any upstream transport delay.

For a hardware comparison, first verify READY, axis directions, stop and repeated INIT on a secured robot. Compare equal driving and aiming intervals with the same camera state and logging level. Check loop p95 and worst interval alongside mean work. In Blaze mode the Pinpoint timing measures snapshot access only. It cannot measure physical I2C latency or establish an end-to-end speedup on its own.

### Blaze run on December 29, 2026

The full APK from `bced798` loaded the Blaze native library and cleared the older Sloth overlay. Rust logged Pinpoint packets. The webcam permission request failed again. The OpMode and Blaze callback thread stopped cleanly. The [capture](control-hub.csv) includes 39 detailed windows from 13:58:47.191 through 13:59:26.333, including the transition into detailed logging. Earlier light-logging frames have no timing records.

| Metric | Roundtrip | Blaze |
| --- | ---: | ---: |
| Profiled loops | 3,408 | 2,602 |
| Mean interval | 13.23 ms | 15.43 ms |
| Median window p95 | 46.59 ms | 60.42 ms |
| Longest interval | 86.27 ms | 108.05 ms |
| Mean input read phase | 7.16 ms | 7.35 ms |
| Mean Pinpoint access | 5.41 ms | 0.014 ms |
| Mean field plot per publish | 6.81 ms | 10.10 ms |
| Mean telemetry update per publish | 13.77 ms | 15.06 ms |

Blaze reduced time spent waiting for pose in the foreground. The measured mean loop interval increased by 16.6%. The slowest window included a 68.73 ms field plot and a 35.18 ms telemetry update. Window summaries cannot tell whether those peaks occurred on the same frame. Driver inputs differed and the logs do not report the proportion of fresh READY packets. Compare with identical inputs and lightweight loop logging before using Blaze for matches.

### Bulk stream failure on December 29, 2026

Build `61c9446` started Blaze TeleOp at 14:11:30. After repeated RS485 timeouts,
the SDK abandoned a digital channel direction query on Expansion Hub 3 at
14:11:50.013 and reported a reconnect 4 ms later. The webcam permission request
also failed. Detailed logging began after the stream failure, so the timing
data cannot establish when or why the callbacks stopped delivering fresh data.

Across all 63 reports, the consumed packet counts stayed at 6,680 for hub 173
and 3,465 for hub 3. Between the first and last reports both fallback counts
and the Pinpoint unavailable count each increased by 6,136 over 6,136 frames.
The 6,266 loops in the [blaze-fallback windows](control-hub.csv) averaged
10.51 ms, with a median window p95 of 28.23 ms and a maximum of 70.62 ms.
Field plotting averaged 3.71 ms per publish and telemetry updates 16.28 ms.
These are degraded operation figures. Do not use them to claim a speedup
from asynchronous bulk reads.

Stop arrived at 14:13:00.905. The native workers exited but the SDK reported
an uncaught bulk read failure on hub 173 during shutdown. The local fix
abandons an incomplete frame on Stop while preserving genuine active faults.
Stream recovery remains unverified.

### Non-Blaze TeleOp with staggered telemetry on December 29, 2026

Build `ed852ee` recorded 5,634 loops over 55 detailed windows from 14:19:53.637
through 14:20:51.009. The [sdk-staggered rows](control-hub.csv) averaged 10.37 ms
per loop, with a 29.16 ms median window p95 and 59.32 ms maximum. Control
computation averaged 0.121 ms per loop. The 1,719 synchronous Pinpoint reads
averaged 8.79 ms per call. The webcam failed to open. Before detailed logging,
the SDK reported I2C_TIMEOUT_SDA_STUCK for Pinpoint on Control Hub bus 1.
Valid pose recovery was not logged. After Stop, Expansion Hub 3 timed out on
a status request and reconnected 253 ms after being marked unresponsive.
There was no uncaught OpMode exception. These observations do not establish
a common cause with the earlier Blaze failure.

For context, the preceding Blaze run started streaming at 14:11:31.523.
By 14:11:55.186 the first detailed report counted 46,346 control frames,
6,680 distinct Control Hub snapshots and 3,465 Expansion Hub snapshots.
This implies roughly 0.51 ms per control frame across that mixed interval,
including the stall and fallback. No detailed pre-stall timing window was
recorded. Frames could reuse recent sensor packets across multiple iterations.

### Synchronous baseline on the SDK-only APK

On December 29, 2026, build `8cea7d5` ran **BioBuzz NextFTC Kotlin TeleOp**
with the original shooter preset. The [sdk-sync-8cea7d5 windows](control-hub.csv)
span 14:45:35.151 through 14:47:09.558. The 91 detailed windows covered
8,313 loops with an 11.49 ms mean, 31.19 ms median window p95 and 60.02 ms
maximum. The webcam failed to open. The log showed no Pinpoint timeout,
hub disconnect or uncaught exception through Stop. This run did not exercise
the asynchronous reader or the subsequent 1,850 RPM default.
