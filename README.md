# BioBuzz robot code

FTC team 8569's 2026–27 robot controller. The project uses FTC SDK 12.0, NextFTC 1.0.0, Pedro Pathing 3.0.2, and Panels. The [upstream FTC SDK repository](https://github.com/FIRST-Tech-Challenge/FtcRobotController) hosts the release notes and sample OpModes.

The default match setup is [Sideswipe](TeamCode/robot-configs/Sideswipe.xml). It uses the
`driveFL` jack for the primary flywheel encoder. Set `MatchTeleOpTuning.enabled=false`
before INIT for chassis aim on the same wiring. Both modes support [Auto Dog](docs/autodog.md#in-the-main-teleop).
Hold G2 A to chase with the `cam` webcam. The sticks or a shot take priority.
TeleOp closes the blocker at START automatically. Hold G1 RB to shoot.
Feeding starts at speed after the blocker opens, even without a vision target.

## Local verification

```sh
./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
python3 -m unittest discover -s tools/hive_camera
python3 -m unittest discover -s tools/flywheel
./gradlew :TeamCode:lintDebug --max-workers=1
```

If JetBrains Runtime 17.0.8.1 crashes in the lint Kotlin analyzer on Apple
Silicon, rerun lint with the following JVM workaround.

```sh
./gradlew :TeamCode:lintDebug --max-workers=1 \
  '-Dorg.gradle.jvmargs=-Xmx2048M -XX:TieredStopAtLevel=1'
```

The camera tests use the packages in [tools/hive_camera/requirements.txt](tools/hive_camera/requirements.txt). These checks run on the development computer. The unit tests include a simulation of every autonomous routine and the match TeleOp. `tools/sim/replay.sh` shows those runs in a browser and `tools/sim/drive.sh` lets you drive the simulated robot. See [Simulation](docs/simulation.md) for what it models and what it cannot tell you. See [AGENTS.md](AGENTS.md) for the robot access restrictions.

The [desktop performance report](docs/performance/README.md) compares the integrated controller, the [Blood desktop port](blood/README.md), and the Kotlin rewrite with identical replay inputs. Run `python3 tools/bench/report.py` to check the saved traces and print the tables.

## Code map

| Path | Responsibility |
| --- | --- |
| [TeleOp](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop) | Match OpMode composition and sampled-frame scheduling |
| [TeleOp commands](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/commands) | Driver and shooter/intake command logic |
| [TeleOp controls](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/controls) | Input snapshots and control state |
| [TeleOp vision](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/vision) | HIVE aiming, heading lock, and camera integration |
| [Commands](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/commands) | Reusable shooting and path-following commands |
| [Subsystems](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems) | Drive, shooter, intake, and battery-voltage behavior |
| [Hardware](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hardware) | Sampled inputs, buffered output writes, and hub caching |
| [Diagnostics](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/diagnostics) | Loop timing and telemetry cadence |
| [TeleOp diagnostics](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/diagnostics) | Diagnostic OpModes and match telemetry formatting |
| [Autonomous](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autos) | Preload close/far, auto dog test, and timed-move routines, with shared guarded lifecycle |
| [Backup tip autos](docs/simulation.md#backup-tip-autos) | Two set routes for two TIPS without the auto dog, red and blue |
| [Older autonomous routes](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autos/old) | Basic red/blue, collection, and backup routes |
| [Pedro](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro) | Pinpoint localization, path following, and tuning |
| [Vision](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/vision) | Limelight SnapScript input, clock synchronization, and pose estimation |
| [Simulator](TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim) | The real OpModes on simulated hardware, with a replay page and a page to drive from |
| [Camera tools](tools/hive_camera) | SnapScript source, camera configuration snapshots, desktop tools, and test fixtures |

Automatic Match TeleOp applies joystick drive before polling mechanism sensors or odometry. An active chase uses the current frame’s pose and beam readings. The rest of the frame samples feedback, executes one NextFTC command pass, and commits changed mechanism outputs. In chassis-aim mode the drive command uses the same sampled pose as the mechanisms. Match telemetry refreshes at up to 5 Hz. Click G1 right stick to enable detailed diagnostics. [Loop profiling](docs/loop-profiling.md) describes the timing rows and how to read them. [Shooter LQR](docs/control/shooter-lqr.md) describes the voltage controller and RPM feedback. The blocker stays at its existing position during INIT. For a shooting auto
or a diagnostic that controls the blocker, physically verify that the blocker is closed, then tap
**G2 Y in INIT** to confirm that starting position. The servo uses a 500–2500 µs
PWM range and commands the endpoints directly. After opening, TeleOp waits
700 ms before feeding and autonomous waits 200 ms.

Autonomous routines compose the same NextFTC command interface into route sequences. The guarded autonomous loop owns the root command and cancels it on Stop or failure. Pedro routes check Pinpoint health and bound path travel. For shooting autos, set the route's **AutoShotTuning** angle relative to servo center and verify it with the chassis at the shot pose. Shot angles default unset. Feed waits for the estimated turret travel time at the expected chassis pose. Match autos skip a shot if seven seconds elapse before feeding begins. The autonomous error display identifies the phase when a device or controller fails. Backup autos hold the park pose until Stop.

The [collection routes](docs/simulation.md#collection-routes) now return toward their starting side for the second feed. Measure the second turret angle at the revised shot pose before using those autos.

[HIVE vision and aiming](docs/hive-vision.md) describes the optional Limelight pipeline, moving heading lock, and Panels pose traces. The older [BioBuzz configuration](TeamCode/robot-configs/BioBuzz.xml) omits the Limelight and ball camera. HIVE vision requires a device named `limelight`, with SnapScript pipeline 8 by default.

## Match TeleOp hardware names

Use the names and ports in `Sideswipe.xml`. The local copy omits a duplicate Limelight name attribute from the hub export.

| Robot Config name | Device | Assignment |
| --- | --- | --- |
| `intake1`, `intake2` | DC motors | Both motors drive the same linked intake and transfer mechanism. Give them one logical roller command. |
| `turretLeft`, `turretRight` | Positional Servo | Control Hub ports 3 and 5. Both Axon MK2s use Servo Mode and 500–2500 µs PWM. |
| `pollen1` | Digital input | Storage position nearest the flywheel feed point. |
| `pollen2`, `pollen3` | Digital inputs | The next two storage positions in order toward the intake mouth. |
| `pollen4` | Digital input, optional | Storage position farthest from the flywheel feed point. Treat a missing or unverified reading as unknown. |
| `shooter1`, `shooter2` | DC motors | Existing flywheels. Connect the 28-count primary flywheel encoder to the `driveFL` encoder jack. Leave the front-left drive motor power leads on `driveFL`. |
| `blocker`, `hood` | Positional servos | Blocker on Expansion Hub port 5 and hood on Control Hub port 1. |
| `flowerLeft`, `flowerRight` | Positional servos | Expansion Hub ports 2 and 0, respectively. |
| `cam` | Webcam | Auto Dog ball detection. Older configurations may use `globalShutter`. |
| `limelight` | Limelight 3A | HIVE vision on SnapScript pipeline 8. |
| `pinpoint` | goBILDA Pinpoint | Odometry. |

## Positional turret

The pair moves in the same direction by default. Align both servo centers
mechanically with the turret facing forward. The ±90° limits use an estimated
412.07° per servo unit (416.7 × 89/90), based on a measured 89° at a nominal
90°. Center stays at 0.5. Autonomous targets outside the limits are rejected.

Keep the robot stationary during TeleOp INIT for Pinpoint calibration.
Automatic TeleOp searches for the red HIVE after START, even with the shooter
off. It uses the HIVE center for acquisition when localized. After two consistent
observations it tracks the midpoint of the raised red CELL’s front lip. Pinpoint follows that
point when the tags leave view. A visible transition clears the cell target.
It turns opposite chassis yaw up to ±90°. The turret anticipates manual turns
using the scaled drive command and Pinpoint yaw rate. The initial 70 ms lookahead
and 20° lead cap are estimates. Detailed telemetry shows the lead in degrees.
G1 A releases the turret while held.
See the [Axon MK2 firmware finding](docs/control/axon-mk2.md) for endpoint wraparound.

There is no turret encoder. `MatchTeleOpTuning.turretFullTravelMillis` is the
estimated time for a full stroke, initially 1000 ms. Measure it under load
and re-init after tuning. A move from 0.5 to 0.75 budgets 250 ms at that
setting. The first command budgets from the farther endpoint. Retargeting
adds any unfinished travel, capped at one full stroke. A repeated command
does not restart the timer. This estimate cannot detect a stall.

Heading hold ignores corrections within 0.25° except at center and the limits. Limelight localization waits for a fresh
[post-motion frame](docs/hive-vision.md#turret-motion). Feeding is independent
of turret motion. G1 A or Stop disables both turret PWM channels.

## Manual hood control

Both match TeleOps start at **0.60** and **1,642.5 RPM**. On G2, tap D-pad left/right
to adjust by 0.01 or LB/RB to adjust by 0.05. Left moves toward vertical
(0.40), right toward horizontal (0.82). X returns to 0.40. Telemetry shows
the commanded position. D-pad up/down still changes the flywheel preset.
Hood adjustments do not change the solver's launch calibration.

## Hood Position Diagnostic

Select **Test → Hood Position Diagnostic** and press START. The hood stays
unpowered while you preview a target, initially 0.60. On G1, tap D-pad
left/right for −/+0.01 or LB/RB for −/+0.05. Press A to command the target.
Further taps move the hood immediately. X returns to 0.40. B or STOP releases PWM.

The displayed value is the commanded position. The diagnostic uses the same
0.40–0.82 limits as TeleOp with a 500–2500 µs PWM range. Check linkage clearance before applying a target and
use small steps near mechanical limits. Match modes do not save or apply
the diagnostic setting.

## Flower descorer

Configure both positional servos as `flowerLeft` and `flowerRight`. TeleOp
assumes both flowers are physically retracted and commands them up at Start.
Tap **G1 Back/Share** to toggle between down/deployed (left at 0.508, right
at 0.492) and up/retracted (left at 0.80, right at 0.20).
`PositionalServoTuning.flowerStepMillis` controls the interval between commands
and defaults to 150 ms.

## Match TeleOp bring-up

Automatic mode is on by default. In Panels, use `MatchTeleOpTuning` and
re-init after changing `enabled`, `dryAim`, `useFourthBeam`, the flywheel trim
gain, or the turret timing and servo calibration settings. Set
`enabled=false` for the previous chassis-aim mode. Use this sequence.

1. **Intake and Pollen Diagnostic**. Block each beam individually from the
   flywheel end toward the intake. A blocked active-low beam should read
   `raw=true` and settle to `stable=true`. Hold RB or LB to check forward or
   reverse at low power. The two linked motors should turn the mechanism in
   the same logical direction. The fourth slot uses a longer debounce and
   stays disabled in match mode until you set `useFourthBeam=true`. With the
   fourth slot disabled, automatic intake stops when the first three are full.
2. **Turret Position Diagnostic**. Check mechanical clearance and wire slack.
   X commands center. Each bumper press steps 5°, and the D-pad commands ±15°.
   Confirm both servos move together and positive diagnostic angles turn clockwise
   from above. Use `turretMinDegrees` and `turretMaxDegrees` to restrict travel
   without changing the angle scale. Telemetry shows commanded position only.
3. **Flywheel RPM Hold Diagnostic**. Keep the path clear. Set an exact target
   in Panels under `FlywheelTrialTuning`. Let both wheels come to rest and
   hold RB to start a timed step using the match controller with its tuning
   frozen for that trial. Release RB or press A to stop. The blocker stays
   closed and the trace is exported for offline scoring.
   See [Shooter LQR and trial workflow](docs/control/shooter-lqr.md).
4. **HIVE and Pinpoint Diagnostic**. Center the turret and check the
   [camera and pod offsets](docs/hive-vision.md#wheelbase-and-rotating-mount). Move the robot by hand and
   compare the Pinpoint, fused, and capture-time-corrected Limelight poses.
   Tip each HIVE and check that the reported upper cell changes. This
   diagnostic has no actuator outputs.
5. **BioBuzz NextFTC Kotlin TeleOp**. Set `dryAim=true` for turret tracking with the flywheel and feed disabled.
   Click G1 right stick for detailed telemetry. Check that the green arrow
   follows the intake as the chassis turns and the turret tracks the raised
   red CELL. Set `dryAim=false` and re-init to shoot.

### TeleOp shooting

Hold **G1 RB** to spin up and feed. In chassis mode, G1 Y uses manual
flywheel power with the same RPM check. D-pad up/down changes the target.
The blocker stays closed (0.00) until measured speed is within 60 RPM of the
target, capped at 7.5% for presets below 800 RPM. Once the 0.92 open command succeeds, the rollers
wait 700 ms and then run continuously without a trigger press. Release the
shoot control to stop feeding and close the blocker.

A speed dip during a shot keeps the feed running. Releasing the shot,
changing presets or modes, or losing valid RPM feedback resets readiness.
G1 A cancels feeding. Vision, aim, range and pollen detection do not gate
TeleOp shots. Check aim before holding RB.

**G1 right trigger** sets proportional intake power above 5% travel, including
while shooting. Release it during a ready RB shot to resume full automatic feed.
The rollers pause during opening. Automatic mode stops ordinary collection
at full storage unless shooting. G1 left trigger reverses when idle.

### Moving-shot model (inactive during red CELL tracking)

Each frame, the controller picks the upper cell of the selected HIVE and
rotates Pinpoint's translation velocity into the fused Limelight/Pinpoint
field frame. It projects the chassis position and yaw through the blocker
and roller delay to find where the turret pivot will be at ball release.

Dividing the measured distance by flight time gives an effective horizontal
launch speed at the calibrated RPM and hood setting. The solver subtracts
the velocity the pollen inherits from the chassis and rotating pivot. It
solves for the flight time and turret bearing that take the pollen to the
cell. Telemetry shows the predicted flight time and distance.

The model assumes constant chassis velocity and yaw rate over the shot.
Elevation and RPM use the calibrated hood setting and selected preset.
Validate shot grouping, voltage headroom, and loop timing before widening
the distance or drive-speed limits.
