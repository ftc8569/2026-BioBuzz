# On-camera HIVE localization and Panels comparison

`BioBuzz NextFTC Kotlin TeleOp` now reads the on-camera SnapScript from the USB
Limelight hardware device named **`limelight`**, pipeline **8** by default.
The existing native AprilTag solver is retained for reference; TeleOp uses the
SnapScript output instead. Camera solving stays on the Limelight; periodic clock
and input writes run on a worker thread, not the drive/shooter control loop.

## Camera and mount

Use the current `tools/hive_camera/hive_snapscript.py` in pipeline 8. The script
has corrected sticker-corner origins and nonuniform tag spacing, monochrome
output, a 40-degree tilt from vertical, and 180-degree physical roll. The dashboard
stream can be flipped independently for viewing. Changing `HiveCameraMount` on the
Hub does NOT rewrite the Python mount constants: keep both configurations aligned.
See `tools/hive_camera/SNAPSCRIPT.md` for calibration and the complete protocol.

In Panels Configurables, `HiveCameraMount` supplies the measured camera optical
center relative to the robot tracking point: forward/left/height in inches, yaw
left, pitch up, and roll in degrees. Defaults match pitch **50° above horizontal**
and roll **180°**, with nominal zero forward/left offsets. Until measured, telemetry
explicitly labels the offsets nominal (`configured=false`). Set `configured=true`
after measurement. The plotted Limelight robot XY subtracts the rotated camera
forward/left offset; heading is derived from image-axis yaw and the mount rotation.
Height is available in the raw camera pose but does not enter this planar XY
conversion. Significant robot pitch/roll requires a full 3D lever-arm conversion;
the current robot-position adapter assumes a level robot.

## Panels dashboard

Open Panels **Field** and **Telemetry** widgets. The field is center-origin in
inches, +X toward the blue HIVE, +Y away from the audience, with CCW-positive
heading. It uses a simple schematic boundary/axes instead of another season's
background image. Three independent bounded trails and concentric heading markers:

- **Cyan — odometry**: the existing Pinpoint/Pedro pose, mapped into field axes.
- **Magenta — Limelight**: the newest valid camera-derived robot pose. Its current
  marker disappears after missing/stale vision; historical trail remains.
- **Green — fused**: odometry propagation with a complementary vision correction.

Click Gamepad 1's right stick to enable detailed telemetry and Field plot
updates. The plot starts with fresh trails each time you enable it. Use the
HIVE and Pinpoint Diagnostic for camera timing, geometry, and HIVE tip readings.

Before starting, set `HiveVisionTuning.odometryStartXInches`,
`odometryStartYInches`, and `odometryStartHeadingDegrees` to the field pose of
Pedro's zero. TeleOp still zeros Pedro on Start; this separate transform aligns
its plotted zero with the center-origin vision coordinate frame. Default is
field center, heading 0. Incorrect starting-field alignment makes raw traces
disagree and must not be mistaken for odometry drift. Configure before Start;
changing frames mid-run invalidates the stored odometry history.

Other `HiveVisionTuning` fields:

- `pipeline`: defaults to 8; captured when vision starts in OpMode INIT.
- `fusionGain`: defaults to 0.15, clamped to [0,1], applied once per NEW vision
  observation, not once per robot loop. 0 means pure odometry.
- `maxClockUncertaintyMs`: defaults to 50; less certain/unsynchronized vision is
  still displayed raw and is excluded from fusion and aiming.
- `maxPositionErrorMeters` and `maxHeadingErrorDegrees` default to 0.30 m
  and 10 degrees. Both are loaded when TeleOp initializes. A capture must agree
  with the field-aligned odometry prediction at capture time within both limits.
  This applies to the first observation as well, so calibrate the starting field
  pose and camera mount before relying on fusion or aiming.

## Fusion and time

Fusion stores at most two seconds/1024 samples of odometry. For each new timed
vision frame, it interpolates odometry at capture time and blends the predicted
capture pose toward vision. It then maintains a field-from-odometry rigid
transform: both position and all subsequent XY displacement rotate by the
heading alignment. Heading corrections are anchored at the capture position,
so changing orientation does not rotate the robot's position around the origin.
Delayed observations therefore also rotate movement since capture correctly.
The control loop stamps Pinpoint immediately after acquisition and uses the same
monotonic clock as the camera estimates. Capture estimates older than 250 ms,
ahead of their receive time by more than their clock uncertainty, outside
odometry history, or out of order are excluded from fusion and aim. A timestamp
inside the uncertainty bound still needs odometry samples covering its estimated
capture time. A duplicate accepted observation can support aim until it expires
and contributes only one fusion correction. Rejected captures remain visible
on the raw trace while they are still being received, with the rejection shown
in telemetry. During a camera dropout, the existing transform continues to
align valid odometry. When Pinpoint is unready or returns nonfinite pose values,
the displayed estimates hold their last values, aiming is unavailable, and
fusion restarts with new history once valid odometry returns.
Pinpoint itself is not reset; cyan remains independent nominal odometry while
green is the corrected field pose. The configured fusion gain controls how
quickly alignment converges; gain 1 fully aligns each accepted capture. This is
a simple complementary estimator, not an uncertainty-weighted Kalman filter.
Drive control retains the existing local odometry input while field accuracy
is validated.

`SnapScriptBridge` uses a Hub app-relative monotonic clock and four-timestamp
clock probes about once/sec. Estimated capture time is Python callback entry
minus same-frame capture latency, mapped to that clock. The SDK's
`getControlHubTimeStampNanos()` is wall-clock receive time, so it is never mixed
with `System.nanoTime()`. Native `isValid` is not used to reject Python results;
validity and hive visibility are in PythonOut's first value. SDK-padded 32-element
arrays are decoded from their first eight entries.

Clock mapping expires, includes a float-precision/transport/drift allowance, and
recovers after camera time rollback. Probe replies are explicitly acknowledged,
time out, and are cleared on shutdown. Frozen Python frame timestamps and missing
camera updates invalidate the current pose after 250 ms. Capture time remains an
**estimate**: the Python callback has no exact sensor-exposure timestamp, and
callback dispatch/capture latency have not been physically calibrated. The 2 ms
additional dispatch budget is not a proven bound. Stop the desktop
`snapscript_monitor.py` before running the robot; only one process should own
Python inputs.

## Future REV Hub gyro adapter

`SnapScriptVision.setFieldOrientation(FieldGyroSample(...))` opts into sending
field-aligned yaw/pitch/roll and acquisition time to the camera. Use
`SnapScriptBridge.monotonicMillis()` or `fromNanoTime(imuAcquisitionNanos)` for
sample times. Convert REV Hub mounting axes and yaw zero to the defined FIELD
axes first. Call with null to return to the configured fixed camera mount.
No raw reset-to-zero heading or assumed Hub mounting orientation is sent by
TeleOp; this interface is ready for a calibrated IMU adapter but disabled by
default. Native `updateRobotOrientation()` is a MegaTag2 input and does not feed
this custom solver. The SnapScript buffers/interpolates gyro samples near capture
and rejects stale or unsynchronized requests.

## Local validation and robot restriction

Local checks:

```sh
./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
python3 -m unittest discover -s tools/hive_camera
```

These compile and run on the development computer. No installation, Sloth
application, robot app launch, or OpMode execution is authorized. Hardware
coordinate accuracy, gyro mounting, and live Panels appearance still require
future robot-side validation after the user explicitly authorizes execution.

## Moving HIVE heading lock

In `BioBuzz NextFTC Kotlin TeleOp`:

- **G1 D-pad right** toggles HIVE tracking (starts off).
- **G1 D-pad left** switches the selected **BLUE / RED** hive (starts BLUE).
- **G1 left stick** keeps robot-centric forward/strafe control during tracking.
- **G1 right stick rotation** cancels tracking and takes manual control. If firing,
  stationary shooting hold stays suppressed until the current shot is released.
- The existing **G1 X save / G2 Y aim at saved point** remains available; G2 Y
  cancels the moving-hive tracker.

Pedro 3.0.1 `ManualDrive.headingLock` computes the heading correction from the
shared snapshot localizer, using a proportional controller. It does not hold an
XY point, take an additional hardware sample, or write motors separately. Its
CCW turn output is converted to the existing driver's clockwise-positive mixer.
Forward/strafe remain the driver's values; wheel normalization can reduce all
components together when power saturates. While tracking is armed, its moving
heading mode supersedes the previous stationary shooting hold, including when
firing or temporarily waiting for vision. Turning tracking off with D-pad right
restores the usual stationary hold behavior when shooting.

For the selected hive's fresh angle, the model compares the two cell center
heights and targets the higher cell's XY center. It changes cells as the hive tips.
At a height difference under 3 cm it pauses automatic rotation instead of choosing
an ambiguous cell. This center is the modeled **tag-cluster/cell-center proxy**,
not a calibrated opening aim point or a ballistic shooting solution. No shooter
speed, elevation, or projectile lead control is added here.

Aim projects the accepted vision pose only while the driver requests shooting in
automatic mode, or while the legacy heading lock is armed (including the toggle
frame). Aim uses a fresh synchronized vision pose propagated from its estimated capture
time using relative odometry, with odometry axes aligned to the vision heading.
This preserves local odometry's independent origin and avoids aiming from a
camera pose delayed by transport. It does not feed the displayed fused estimate
into drivetrain control. Missing/stale selected-hive vision, missing clock/history,
or an ambiguous mid-tip target pauses auto-turn; tracking remains armed and
resumes when a valid target returns. Manual translation remains available while
paused. Telemetry reports the selected color, armed state and tracking/wait status.

Panels Configurables > `HiveAimTuning`:

- `headingGain`: 1.5 by default, Pedro proportional heading response.
- `maxTurnPower`: 0.35 by default, constrained to at most 0.5.
- `headingToleranceDegrees`: 2 degrees by default; tracking remains armed inside
  the deadband and corrects again as the driver translates.
- `shooterYawLeftDegrees`: shooter launch direction relative to robot forward;
  default 0, set 180 for a rear-facing shooter or the measured offset otherwise.

Measure camera offsets and verify shooter direction/sign before future hardware
validation. All implementation tests and builds run locally; no robot execution
or deployment was performed.

## Pinpoint heading direction on this robot

The observed device heading decreases during a physical counterclockwise turn.
`Constants.PINPOINT_HEADING_DIRECTION = -1.0` normalizes that convention through
`PinpointHeadingLocalizer`: heading and angular velocity are both inverted, while
XY and translational velocity are retained. Setting a pose converts the requested
robot heading back to the sensor convention, including angle wrap.

TeleOp, the standard Pedro follower factory, and the Foresight/test tuner factories
use this convention. The dedicated Pinpoint calibration procedures intentionally
retain raw sensor access. No dashboard-only
negation or negative hardware yaw calibration scalar is applied. If the physical
mount/firmware convention is later corrected, set this one direction constant
back to +1 rather than adding a second sign change downstream. This software
change has only been validated with local tests; it has not been run on the robot.

## Limelight heading direction on this robot

Native vision heading also decreases during a physical counterclockwise turn.
`HiveVisionTuning.limelightHeadingDirection = -1.0` normalizes the robot heading
after subtracting the optical-axis mount yaw.
`HiveVisionTuning.limelightHeadingOffsetDegrees = -90.0` then applies a clockwise
zero calibration. The previous +90-degree calibration made the reported
quarter-turn error a half-turn, so its sign was corrected.
The corrected heading is used for
the camera-to-robot XY offset, fusion, plotting and hive aiming. Camera position,
hive tip angles and the on-camera 3D solver remain in their existing field frame.

Future field-aligned, CCW-positive gyro inputs bypass both this native sign correction and zero offset
when the SnapScript gyro-used flag is present.
Because `HiveVisionTuning` is pinned, Sloth preserves its existing live values;
set `limelightHeadingOffsetDegrees` to -90 in Panels Configurables if the
previous +90 value is still active after a hot reload. If the native convention changes,
set the configurable direction to +1; only +1 and -1 are accepted. This correction
has been checked locally and has not been deployed or physically validated.
