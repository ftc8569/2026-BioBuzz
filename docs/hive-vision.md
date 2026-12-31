# On-camera HIVE localization and Panels comparison

`BioBuzz NextFTC Kotlin TeleOp` now reads the on-camera SnapScript from the USB
Limelight hardware device named **`limelight`**, pipeline **8** by default.
The existing native AprilTag solver is retained for reference; TeleOp uses the
SnapScript output instead. Camera solving stays on the Limelight; periodic clock
and input writes run on a worker thread, not the drive/shooter control loop.

## Turret motion

After a new turret position reaches both servos, TeleOp pauses camera pose
corrections for the [estimated travel time](../README.md#positional-turret).
Pinpoint continues to advance the last fused pose. Live red and blue tip
angles remain visible during travel. New steering corrections wait for settling. The first trusted
capture must fall after the settling deadline, including clock uncertainty.
A buffered frame received after travel can still be too early. TeleOp feeding depends on RPM and blocker
travel even while localization is paused.

## Camera and mount

Use the current `tools/hive_camera/hive_snapscript.py` in pipeline 8. The script
has corrected sticker-corner origins and nonuniform tag spacing, monochrome
output, a 40-degree tilt from vertical, and 0-degree physical roll. The dashboard
stream can be flipped independently for viewing. Keep the Hub and Python
constants aligned. A change in Panels does not update the camera script.
See `tools/hive_camera/SNAPSCRIPT.md` for calibration and the complete protocol.

### Wheelbase and rotating mount

Take intake-forward as +X on the robot and left as +Y. The forward pod is
24 mm right (3 × 8 mm), and the strafe pod is 126 mm aft (15.75 × 8 mm).
The December 30, 2026 straight moves gave about 10.2 inches on sensor Y
for intake-first travel and 10.6 inches on sensor X for robot-left travel
with the old X forward, Y reversed configuration. The raw gyro is CCW positive.
Reverse the X encoder as well so Pinpoint integrates a right-handed frame
with +X right and +Y forward. In those axes the strafe pod is at Y = −126 mm
and the forward pod at X = +24 mm. Pass (−126, +24) mm to Pinpoint.

The rough half-turn gave 17.6 inches of apparent travel. Replaying the
translation increments with the historical Pedro tune (+47.82, −139.01) mm
and old directions predicts 15.1 inches. Reversing X and using the measured
hole counts predicts about 1.6 inches. These are estimates from rounded
dashboard samples, not a precision calibration.

Measurements from the December 30, 2026 `Top Level.step` assembly, in mm:

| Reference | STEP X | STEP Y |
|---|---:|---:|
| Wheelbase midpoint (axle Y values 57.000 and 275.698) | −158.350 | 166.349 |
| Turret bearing axis | −158.350 | 142.248 |
| Limelight 3A front lens ring center, as exported | −150.125 | 252.231 |

The intake points along STEP −Y. The pivot is 24.101 mm forward of the
wheelbase midpoint. Use the horizontal distance from pivot to lens (110.290 mm)
as the forward radius at turret zero, ignoring the exported turret angle.
The front lens ring is an optical-center estimate. Its STEP Z is 299.853 mm.
The planar solve uses XY only. If the estimated lens is more than 20 mm below
the floor, the Hub rejects the position and heading and reports the mount error.
The HIVE tip rows still follow the independent visibility bits.
Pipeline 8 uses the fixed 134.391 mm zero-angle offset and upright image X
axis directly. The mutable forward and roll settings apply to legacy profiles
so a retained inverted mount cannot reverse the field heading. The 24.101 mm pivot offset stays fixed to the
chassis while the remaining offset rotates with the turret.

Automatic TeleOp derives turret yaw from the last successful servo command.
Once field alignment is established, Pinpoint supplies chassis heading changes
whenever the turret is off center. Settled camera observations can still
correct XY. With the turret centered, vision can also correct heading.
An unpowered turret has unknown yaw, so only Pinpoint updates the position.

Automatic TeleOp uses a single aiming calculation regardless of field fusion
status. The tip selects the raised CELL. The turret targets the midpoint of
its front (lower) lip at the raised stop, 19.27 inches outward from the pivot
and 53.5 inches above the floor. This keeps small tip fluctuations from moving
the target. It transforms the lens-to-lip vector into Pinpoint coordinates
at capture time, accounting for turret yaw and the lens and pivot offsets.
When capture timing is unavailable, allow 250 ms after settling for buffered
frames to drain and use receipt-time odometry. The independent field pose
continues to use the stricter clock and outlier checks.

Acquisition requires two settled images within 500 ms that agree on the
raised side and target position within 10 cm. A target outside ±45° of the
camera axis is ignored. Changes of 8 cm or more require confirmation again.
Each accepted update blends 25% of the new measurement into the tracked point.
Pinpoint updates the bearing between images, including during turret motion.
Direction changes are filtered with a 55 ms time constant and limited to
150°/s. Chassis counter-rotation and steering lead bypass that filter.

After START the turret centers to establish its initial yaw. With Pinpoint
ready and no target or field alignment, it searches in 15° increments at up
to 60°/s, waiting 700 ms after settling at each view. With field alignment
but no confirmed upper cell, it uses the center for acquisition only. When the red HIVE
leaves view, the turret keeps following the last confirmed lip position
using Pinpoint, including during strafing. Telemetry marks this as Pinpoint
only. The estimate can drift or become stale if the HIVE tips out of view.
A visible transition, side change, release, reset or Pinpoint outage clears
the point immediately. G1 A releases PWM.

Center the turret by hand for the standalone diagnostic and fixed-camera mode.
Both TeleOp and the diagnostic show separate red and blue HIVE rows. Each
shows the lowered side, or marks the tip missing or in transition and lists
the last definite side this run. Tip memory alone cannot acquire a target.
The rows use receipt freshness independently of the stricter capture-time
checks for pose corrections.

### Recorded-frame check

On December 30, 2026 the 12 captured red-HIVE images all produced poses in a
desktop replay using the pupil-apriltags detector. Median estimated camera
height changed from −138 mm with the old inverted roll to +214 mm with upright
roll. That is still about 86 mm below the CAD ring Z. Check known positions
on a regulation field before relying on absolute accuracy. The replay only
checks the camera solve and does not exercise the physical pods.

## Panels dashboard

Open Panels **Field** and **Telemetry** widgets. The field is center-origin in
inches, +X toward the blue HIVE, +Y away from the audience, with CCW-positive
heading. It uses a simple schematic boundary/axes instead of another season's
background image. Three independent bounded trails and concentric heading markers:

- **Cyan — odometry**: the existing Pinpoint/Pedro pose, mapped into field axes.
- **Magenta — Limelight**: the newest valid camera-derived robot pose. Its current
  marker disappears during turret travel, unknown yaw, below-floor solves and
  missing or stale vision. The historical trail remains.
- **Green — fused**: the long arrow points along the chassis toward the intake.
  Short cyan and magenta rays show individual sensor headings.

Click Gamepad 1's right stick to enable detailed telemetry and Field plot
updates. The plot starts with fresh trails each time you enable it. Use the
HIVE and Pinpoint Diagnostic for camera timing, geometry, and HIVE tip readings.

To supply a known starting pose, set `HiveVisionTuning.odometryStartXInches`,
`odometryStartYInches`, and `odometryStartHeadingDegrees` to the field pose of
Pedro's zero. TeleOp still zeros Pedro on Start; this separate transform aligns
its plotted zero with the center-origin vision coordinate frame. With all three settings zero, a distant first
fix needs confirmation from another capture within 750 ms. The two must agree
within 80 mm and 4° after applying the intervening Pinpoint motion, or
within the configured gates if those are tighter. The second fix then establishes
field alignment. A nonzero preset always enforces the configured gates. Incorrect starting-field alignment makes raw traces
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
  A confirmed initial alignment with no preset is the exception described above.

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
and contributes only one fusion correction. Rejected poses stay off the magenta trace. Detailed telemetry shows
the rejection reason. During a camera dropout, the existing transform continues to
align valid odometry. When Pinpoint is unready or returns nonfinite pose values,
the displayed estimates hold their last values, aiming is unavailable, and
fusion starts a new interpolation history using the preset if supplied or the acquired field alignment otherwise
once valid odometry returns.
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

## Moving HIVE chassis heading lock

These controls apply when `MatchTeleOpTuning.enabled` is false. Automatic
TeleOp uses the red turret tracking described above.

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

Verify the optical center and shooter direction against measured field positions.

## Pinpoint heading direction on this robot

On December 30, 2026 a physical left turn moved the old displayed heading
from +15.9° to −21.3°. The old wrapper negated the device yaw.
Keep `PINPOINT_HEADING_DIRECTION = 1.0` for both heading and angular rate.
Map Pinpoint position and velocity to Pedro as (Y, −X) and apply the inverse
on pose reset. The dedicated Pinpoint calibration procedures read raw axes.

During that turn the servo command increased by about 29° while camera yaw
increased about 7°. Increasing servo position turns the paired servos clockwise.
Automatic TeleOp mirrors the final servo command and keeps the logical turret
angle CCW positive for chassis compensation. Manual servo diagnostics and
preset autonomous positions retain their existing command conventions.

## Limelight heading direction on this robot

Pipeline 8 returns the field yaw of image +X in slot 4. With upright roll (0°) and
50° elevation the image +X axis points right at turret zero. A forward-facing
turret at field heading 0° therefore reports −90°. Subtract that mount yaw
and the committed turret yaw exactly once to recover chassis heading. The
legacy native direction and quarter-turn offset settings apply only to other
profiles. SnapScript solves the fixed pitch and roll, while the Hub handles
the moving yaw and rotating position offset.

Validate by leaving the chassis stationary and comparing settled readings at
several turret angles. The fused wheelbase center and heading should stay
fixed. Then rotate the chassis counterclockwise to check that both Pinpoint
and corrected vision headings increase. A sign mismatch requires checking
the physical servo direction and camera mounting before use.
