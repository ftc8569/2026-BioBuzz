# On-camera HIVE localization

`hive_snapscript.py` is a **single standalone file** for Limelight Python SnapScript.
It imports only OpenCV, NumPy, Python standard modules, and the camera's bundled
`apriltag` detector. It does not import our desktop solver or SciPy, query the
native results, or perform localization on the Hub. The PC monitor only displays
results and performs clock exchanges.

## Test and saved camera profiles

`hive_snapscript.py` targets the turret-mounted pipeline 8. Keep the 40° tilt
from vertical and upright (0°) roll fixed. The Hub subtracts the committed turret yaw
from the camera heading. The detector retries dark images with median-based gain
if no HIVE ID was found. Pipeline 9 remains a separate upward-facing test
profile (0° tilt and roll). The November export in `camera-config/current`
predates adaptive detection.

## Setup and status

TeleOp defaults to **pipeline 8**. The first proof of concept ran in pipeline 9,
and the native desktop reader uses AprilTag pipeline 0. The saved pipeline 8
configuration and standalone source from the camera are documented under
[camera-config/current](camera-config/current/README.md).

1. Select pipeline 8 in the camera dashboard for the installed match script.
2. For another camera, create a Python SnapScript pipeline and paste/upload
   `hive_snapscript.py`. Match `CAMERA_MATRIX`, `DISTORTION`, and `CALIBRATION_SIZE`
   to that camera's selected calibration from `/hwreport`. The embedded values
   came from this camera's default 1280x960 calibration.
3. Keep the image passed into Python unmodified, use the full sensor aspect ratio,
   and avoid cropped/rescaled images whose origin differs from that calibration.
   The dashboard Stream Orientation setting is applied after processing and may
   be flipped for viewing without changing the physical mount rotation. Resolution
   scaling with the same field of view is supported. `TAG_SIZE_M = 0.08255`.
4. The pipeline 8 script is calibrated for 40 degrees from vertical and 0 degrees
   of physical roll. Image +X points right and +Y down. Field +X points toward blue,
   +Y away from the audience, +Z up.
   Field yaw of the image is estimated, as are camera X/Y/Z and both visible
   hive angles. Height is not fixed. Solver errors reject the frame.
5. Run the **display-only** host monitor:

```sh
python3 tools/hive_camera/snapscript_monitor.py
# finite JSON capture, useful to inspect timestamps:
python3 tools/hive_camera/snapscript_monitor.py --frames 30 --json
```

The monitor sends clock probes and acknowledges replies via `/update-pythoninputs`.
It doesn't change pipelines. Don't run it alongside a Hub sending Python inputs;
there must be one owner of the input channel. The original `localize.py` reader
continues to serve native AprilTag pipeline 0. Use the monitor for pipeline 8.

The November 2026 camera snapshot uses `DETECTOR_SCALE = 1.0`. The repository's
development script uses `DETECTOR_SCALE = .5`; PnP uses full-resolution coordinates. Local tests include projected corners, both hives, native
pose fixtures, gyro interpolation, and clock behavior. Live on-camera output was
observed with both hives, around 15 FPS in the tested scene. Performance is scene
and resolution dependent. Physical field calibration remains experimental.

## Historical restore only

The November backup assumes an inverted camera. On the current robot use
`hive_snapscript.py` for the upright camera and adaptive detector. The steps
below restore the earlier setup only.

1. On disk, verify the snapshot with
   `(cd tools/hive_camera/camera-config/current && shasum -a 256 -c SHA256SUMS)`.
2. In the Limelight dashboard, back up the destination pipeline and its Python
   source. Import `camera-config/current/pipeline-8.vpr` into slot 8 and paste
   the complete `camera-config/current/snapscript.py` into that slot's Python
   editor. Save the pipeline and the Python source.
3. Check that slot 8 reports Python SnapScript, 1280x960 at 40 FPS, exposure
   12.24 ms and gain 20.2. The live dashboard capture differed at 24.54 ms and
   gain 19.9. Those values are preserved in `pipeline-8.dashboard.json` for a
   deliberate restore of the dashboard-held exposure and gain.
4. For standalone camera verification, select slot 8 in the camera dashboard
   and run the host monitor above with the HIVE tags in view. Verify that it
   reports a pose and identifies the visible hive. This restores the camera
   snapshot. Field alignment and shot calibration are configured separately
   on the Hub as described in [the TeleOp vision guide](../../docs/hive-vision.md).

## Eight-value output protocol

Read **`LLResult.getPythonOutput()`**, regardless of `LLResult.isValid()`.
SDK 12 pads this array to 32 elements; only the first eight are our protocol.
The camera reported `v: 0` while returning valid Python localization; the native
validity bit is not this script's validity bit. Never treat zero-filled angles as
an observation of an unseen hive.

Normal output:

| Index | Meaning |
|---|---|
| 0 | Flags: bit 0 valid pose, bit 1 red visible, bit 2 blue visible, bit 3 gyro used |
| 1–3 | Camera optical-center field X/Y/Z, meters |
| 4 | Image/optical X-axis yaw about field Z, degrees, not robot heading |
| 5 | Red hive delta from the existing CAD reference, degrees; only if bit 1 |
| 6 | Blue hive delta from CAD, degrees; only if bit 2 |
| 7 | Python callback **entry** time, camera `time.monotonic()` milliseconds |

A missing/invalid pose emits flags 0 and fresh callback time, not a held pose.
At near-vertical optical X, yaw is poorly defined; the gyro constrains the actual
rotation internally. The mounted camera has a horizontal image X axis. Tip direction
is derived by comparing the transformed audience and opposite cell heights; the
monitor displays that classification. Red and blue signs use the current CAD
reference and are not interchangeable absolute tilt signs.

**Timing is associated with each image, but slot 7 is not an exposure timestamp.**
SnapScript's documented callback has no capture-time argument. Pair slot 7 with
`getCaptureLatency()` **from the same LLResult**, giving the estimate:

```
robot capture time ≈ camera callback entry − capture latency + clock offset
```

Do not also subtract targeting latency: callback entry was recorded before
Python detection/solving. Native envelope `ts` is useful as a frame identifier;
its epoch must not be assumed identical to Python's clock. The first image after
a pipeline switch may have mismatched/transient metadata; allow warmup.

## Future Hub orientation inputs (13 doubles, protocol version 1)

FTC SDK 12 `updatePythonInputs(double[])` accepts up to 32 values. The current
camera was tested receiving all 13. No gyro is required for the mounted camera.

| Index | Meaning |
|---|---|
| 0 | Protocol version: 1 |
| 1 | Mode: 0 normal, 1 clock probe |
| 2 | Probe sequence number |
| 3 | Probe send time on robot monotonic clock, milliseconds |
| 4–6 | Robot yaw/pitch/roll in degrees, already converted to our field axes |
| 7 | IMU sample acquisition time on the SAME robot monotonic clock |
| 8 | 1 to request gyro, 0 for the fixed mount |
| 9 | Clock offset: robot monotonic ms minus camera monotonic ms |
| 10 | Clock-offset uncertainty, ms |
| 11 | 1 when clock estimate is current, 0 when unavailable/expired |
| 12 | Last measured capture latency, ms, used for gyro-history lookup |

Rotation is `Rz(yaw) Ry(pitch) Rx(roll) CAMERA_TO_ROBOT`. Configure
`CAMERA_TO_ROBOT` with the measured optical-camera mounting rotation before robot
use; its current value is the zero-turret mount. Raw REV IMU angles must
first be corrected for Hub mounting, heading zero and our field axis convention.
An unreferenced gyro yaw is not field yaw. This is the **SnapScript input channel**;
`updateRobotOrientation()` affects native MegaTag2 and does not feed this solver.

The script stores up to 64 sample rotations and interpolates rotation matrices
at estimated image capture time (including across yaw wrap). It permits at most
100 ms between bracketing samples. If not bracketed, a sample must be no more than
25 ms old or 5 ms newer. Clock uncertainty must be ≤50 ms (configurable). Missing,
expired, or stale gyro inputs cause an invalid pose while gyro is requested;
the script does not silently revert to a fixed mount. Bracket quality and
clock uncertainty limit orientation accuracy; a moving robot needs physical
latency validation. Exact IMU/sensor synchronization has not been demonstrated.

## Clock alignment and precision

There is no documented FTC USB mechanism that makes the Hub's monotonic clock
and SnapScript's Python clock identical. JSON `ts_nt` is a NetworkTables-server
timestamp, not proof of FTC Hub synchronization. This implementation exchanges:

1. Hub records `t0` before sending a new probe sequence in mode 1.
2. Camera records `t1` on first seeing it and `t2` when returning a sync reply.
3. Hub records `t3` when it first receives that reply.

Sync output is `[-1, sequence, t0, t1, t2, frameSequence, entryTime, 1]`.
The camera repeats it until the Hub acknowledges by sending mode 0; this prevents
the SDK's result polling from missing a single short-lived reply. A probe pauses
pose output, so typically request only once per second, not every frame. The Hub
must not overwrite an outstanding probe with a normal orientation input before
receiving a reply. After reply or timeout, resume normal inputs immediately.

```
offset(robot − camera) = ((t0 − t1) + (t3 − t2)) / 2
transport uncertainty ≈ ((t3 − t0) − (t2 − t1)) / 2
```

The helper prefers low-delay exchanges in a rolling window, refreshes after
5 seconds, expires after 10, rejects malformed replies/duplicates, detects camera
clock rollback, and adds a 50 ppm drift allowance. Periodic new probes recover
after camera restart; never retain a mapping across Hub restart.

**The tested firmware converts Python outputs to float precision.** The helper
quantizes echoed probe time consistently and adds a float-rounding allowance.
The Java clock starts relative to an app-local `System.nanoTime()` origin to keep
robot timestamps small. Camera uptime still affects precision. Don't transmit
Unix epoch milliseconds or raw nanoseconds through Python outputs.

The clock exchange was tested with the attached camera and all 25 sampled pose
frames had a clock mapping. An initial run reported roughly 27 ms clock-offset
uncertainty. After resolving the `.local` address once before clock probes, the
latest run mapped 29 of 30 pose frames (the first arrived before synchronization)
and the last sample reported roughly 12.5 ms uncertainty. This is not microsecond synchronization. The capture estimate has
additional unknown callback-dispatch/sensor-latency error; a configurable dispatch
allowance is a budget, not a proven upper bound. Do not advertise the sum as a
validated exposure-time accuracy. A rolling-shutter image has no single exact
capture instant for all pixels.

## Java bridge for later integration (no OpMode installed)

`hub/SnapScriptBridge.java` is dependency-free and locally compiled/tested.
Copy it into the appropriate package only when integrating. Use
`SnapScriptBridge.monotonicMillis()` for the entire timing path; convert a
compatible `System.nanoTime()` acquisition value with `fromNanoTime(nanos)`.

Integration outline:

```java
// Create once. Read output regardless of result.isValid().
SnapScriptBridge bridge = new SnapScriptBridge();
// At ~1 Hz, pause normal input sends until a matching sync reply or timeout:
limelight.updatePythonInputs(bridge.syncProbe(SnapScriptBridge.monotonicMillis()));
// On each new LLResult:
double[] output = result.getPythonOutput();
double received = SnapScriptBridge.monotonicMillis();
if (bridge.accept(output, received)) {
    if (output[0] == -1) {
        // Acknowledge by resuming mode-0 inputs (gyro false for bench testing).
        limelight.updatePythonInputs(bridge.orientationInput(
            0, 0, 0, received, received, result.getCaptureLatency(), false));
    } else if (((int) output[0] & 1) != 0) {
        double[] capture = bridge.captureTime(output,
            result.getCaptureLatency(), received, 2.0 /* unvalidated dispatch budget */);
        // capture[0]: estimated time on bridge clock; capture[1]: estimated uncertainty.
        // Empty until synchronized. Store poses by this time for odometry history lookup.
    }
}
// During normal operation send orientationInput(...) with measured YPR, sample
// acquisition time, current bridge time, last capture latency, and useGyro=true.
// On updatePythonInputs failure, retry; do not assume the camera got the sample.
```

Do not subtract `getControlHubTimeStampNanos()` from `System.nanoTime()`.
Inspection of the cached FTC SDK **12.0.0 source** shows that field originates
from `System.currentTimeMillis()` when the result is constructed; the nanosecond
getter just multiplies by 1,000,000. It is a wall-clock receive/parse timestamp,
not a synchronized capture clock. Native Limelight timestamps, Python monotonic
time, Hub wall-clock time and bridge monotonic time are separate domains.

## Local checks

```sh
python3 -m unittest discover -s tools/hive_camera
mkdir -p /tmp/biobuzz-bridge-test
javac -d /tmp/biobuzz-bridge-test tools/hive_camera/hub/SnapScriptBridge*.java
java -ea -cp /tmp/biobuzz-bridge-test SnapScriptBridgeTest
```

Sources:
- https://docs.limelightvision.io/docs/docs-limelight/pipeline-python/snapscript-pipelines
- https://github.com/LimelightVision/limelight-examples/blob/master/python-snapscript/apriltag.py
- https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming
- https://docs.limelightvision.io/docs/docs-limelight/apis/json-results-specification
- FTC Hardware 12.0.0 sources: `Limelight3A.updatePythonInputs`, `LLResult` constructor,
  `getControlHubTimeStampNanos`, `getCaptureLatency`, `getTimestamp`.


## Monitor diagnostics

The monitor now clears old sync requests on startup and best-effort on exit,
and displays sync replies rather than silently suppressing them. A flags-zero
frame with a detected contour is reported as a geometry/mount fit rejection.
This is separate from network availability and separate from stream display
orientation. Treat flags 0 as invalid even with a visible contour. Changing
Stream Orientation only changes the display. Keep the upright physical mount
at zero roll in both the Hub and SnapScript.


## Geometry correction and monochrome stream

The current development script and native desktop solver now convert the STEP
sticker **corner** origin to the cluster center before placing individual tags.
The center is `(8.5, 2.75)` inches in sticker coordinates. Tag horizontal offsets
from the cluster center are `+6.5, +2.75, -2.75, -6.5` inches, giving corner-relative
X coordinates `15, 11.25, 5.75, 2` inches. Previously the corner was mistakenly
used as the center, and uniform 4.5-inch spacing was assumed. Opposite cells then
implied camera positions separated by roughly 44 cm. A view confined to fewer
cells could fit with a biased position, but a wider view exposed the inconsistency.
The Kotlin robot model has not been updated in this task.

The bundled Limelight AprilTag detector's original PnP corner convention is
retained. OpenCV ArUco debugging observations require their own frame conversion;
that conversion must not be applied to the camera's bundled detector. Both
reconstructed raw-image and directly sampled bundled-detector fixtures are tested.

The script now returns a grayscale image converted to three equal BGR channels
for the camera stream, with white annotations. Detection already used grayscale.
In that historical test tilt was 40 degrees from vertical and roll was 180 degrees;
the dashboard stream flip can remain enabled. The corrected script was uploaded
to active pipeline 8 after backing up its previous source/settings. All 50
non-sync frames in the final live check produced poses for both hives. This is
functional validation, not a measured absolute-position accuracy claim.

Sync replies have a 250 ms lease: if the client disappears, the same old request
no longer pauses localization indefinitely. The desktop monitor still explicitly
acknowledges probes and clears input mode on startup and exit.
