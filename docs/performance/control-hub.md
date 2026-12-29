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
