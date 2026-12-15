# SnapScript robot integration and Panels comparison

Use the existing workspace and preserve unrelated in-progress shooter changes.
The camera hardware name is `limelight`; current SnapScript pipeline is 8.

1. Add SDK-independent protocol decoding and delayed complementary fusion, with
   tests for native validity=false, padded outputs, visibility masks, mount offset,
   frozen frames, duplicate vision samples, latency and heading wrap.
2. Promote the tested monotonic clock bridge into TeamCode. Add a Limelight
   service with worker-thread network writes, receive/capture timestamps, stale
   frame rejection, optional externally supplied field-aligned gyro samples,
   periodic sync, timeout recovery and shutdown cleanup.
3. Wire into BioBuzzTeleOp's existing input/telemetry/stop lifecycle. Plot raw
   odometry, Limelight robot pose, and fused pose in separate colors with bounded
   trails. Preserve odometry as the drive controller's input; fusion is displayed
   for validation. Camera XY offsets are nominal zero until measured. Expose
   odometry starting-field transform and fusion gain in Panels Configurables.
4. Run local unit tests and assembleDebug only. No robot installs, launches, Sloth
   deployments, or OpModes. Document setup and plotting legends/limitations.

Completed locally: protocol, clock bridge, worker input recovery, camera-to-robot
conversion, corrected shared geometry, delayed display-only fusion, TeleOp wiring,
and three independent Panels traces. Preserved the preexisting shooter edits.
Review identified stale-frame handling bypassing sync timeouts; fixed via a pure
input scheduler with frozen-reply/failed-ack regression tests.
Validation: 110 robot JVM tests passed, 22 Python tests passed, assembleDebug
passed. No robot deployment or execution, camera writes, live robot validation,
Git commit, or PR in this task.
