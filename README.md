# BioBuzz robot code

FTC team 8569's 2026–27 robot controller. The project uses FTC SDK 12.0, NextFTC 1.0.0, Pedro Pathing 3.0.2, and Panels. The [upstream FTC SDK repository](https://github.com/FIRST-Tech-Challenge/FtcRobotController) hosts the release notes and sample OpModes.

The default match setup is [Sideswipe](TeamCode/robot-configs/Sideswipe.xml). It uses the
`driveFL` jack for the primary flywheel encoder. Set `MatchTeleOpTuning.enabled=false`
before INIT for chassis aim on the same wiring. Both modes support [Auto Dog](docs/autodog.md#in-the-main-teleop).
Hold G2 A to chase with the `cam` webcam. The sticks or a shot take priority.
During INIT, leave G2 Y released, verify that the blocker is closed, then press G2 Y.
Holding Y through INIT leaves blocker movement and the shooter motor diagnostic disabled.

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
| [Older autonomous routes](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autos/old) | Basic red/blue, collection, and backup routes |
| [Pedro](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro) | Pinpoint localization, path following, and tuning |
| [Vision](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/vision) | Limelight SnapScript input, clock synchronization, and pose estimation |
| [Simulator](TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim) | The real OpModes on simulated hardware, with a replay page and a page to drive from |
| [Camera tools](tools/hive_camera) | SnapScript source, camera configuration snapshots, desktop tools, and test fixtures |

Automatic Match TeleOp applies joystick drive before polling mechanism sensors or odometry. An active chase uses the current frame’s pose and beam readings. The rest of the frame samples feedback, executes one NextFTC command pass, and commits changed mechanism outputs. In chassis-aim mode the drive command uses the same sampled pose as the mechanisms. Match telemetry refreshes at up to 5 Hz. Click G1 right stick to enable detailed diagnostics. [Loop profiling](docs/loop-profiling.md) describes the timing rows and how to read them. [Shooter LQR](docs/control/shooter-lqr.md) describes the voltage controller and RPM feedback. The blocker stays at its existing position during INIT. For a shooting OpMode
or blocker diagnostic, physically verify that the blocker is closed, then tap
**G2 Y in INIT** to confirm that starting position. The servo uses a 500–2500 µs
PWM range and issues at most 25% of that range per waypoint. Set
`PositionalServoTuning.blockerStepMillis` in Panels to adjust the interval
between waypoints (150 ms by default). Feeding waits for the final open
command and its existing travel delay.

Autonomous routines compose the same NextFTC command interface into route sequences. The guarded autonomous loop owns the root command and cancels it on Stop or failure. Pedro routes check Pinpoint health and bound path travel. For shooting autos, physically center the turret and tap **G2 X in INIT**. Set the route's **AutoShotTuning** angle relative to that center and verify it with the chassis at the shot pose. Shot angles default unset. Feed requires a referenced and aligned turret at the expected chassis pose. Match autos skip a shot if seven seconds elapse before feeding begins. The autonomous error display identifies the phase when a device or controller fails. Backup autos hold the park pose until Stop.

The [collection routes](docs/simulation.md#collection-routes) now return toward their starting side for the second feed. Measure the second turret angle at the revised shot pose before using those autos.

[HIVE vision and aiming](docs/hive-vision.md) describes the optional Limelight pipeline, moving heading lock, and Panels pose traces. The older [BioBuzz configuration](TeamCode/robot-configs/BioBuzz.xml) omits the Limelight and ball camera. HIVE vision requires a device named `limelight`, with SnapScript pipeline 8 by default.

## Match TeleOp hardware names

Use the names and ports in `Sideswipe.xml`. The optional flower servos are absent from that file.

| Robot Config name | Device | Assignment |
| --- | --- | --- |
| `intake1`, `intake2` | DC motors | Both motors drive the same linked intake and transfer mechanism. Give them one logical roller command. |
| `turretLeft`, `turretRight` | Continuous Rotation Servo | The two turret servos. Verify their directions together during low-power jog testing. |
| `intake1` encoder jack | Through-bore encoder, A/B quadrature | Turret angle feedback. Connect the turret encoder to the encoder jack paired with `intake1` and use the existing `intake1` motor name to read its position. Leave the intake motor's own encoder disconnected from this jack. |
| `pollen1` | Digital input | Storage position nearest the flywheel feed point. |
| `pollen2`, `pollen3` | Digital inputs | The next two storage positions in order toward the intake mouth. |
| `pollen4` | Digital input, optional | Storage position farthest from the flywheel feed point. Treat a missing or unverified reading as unknown. |
| `shooter1`, `shooter2` | DC motors | Existing flywheels. Connect the 28-count primary flywheel encoder to the `driveFL` encoder jack. Leave the front-left drive motor power leads on `driveFL`. |
| `blocker`, `hood` | Positional servos | Existing blocker and hood. |
| `flowerLeft`, `flowerRight` | Positional servos | Optional flower descorer pair. |
| `cam` | Webcam | Auto Dog ball detection. Older configurations may use `globalShutter`. |
| `limelight` | Limelight 3A | HIVE vision on SnapScript pipeline 8. |
| `pinpoint` | goBILDA Pinpoint | Odometry. |

The turret uses relative feedback from the REV through-bore encoder, so the
turret needs a known center reference each time the OpMode initializes before
automatic aiming. The `intake1` encoder jack is assigned to the turret because
the shared rollers use open-loop power and the existing hub layout occupies all
eight motor channels. The old `turretEncoder` analog entry can be left unused.
See [REV's Through Bore Encoder FTC connection notes](https://docs.revrobotics.com/duo-control/sensors/encoders/through-bore-encoder).

## Flower descorer

Configure both positional servos as `flowerLeft` and `flowerRight`. TeleOp
assumes both flowers are physically retracted and commands them up at Start.
Tap **G1 Back/Share** to toggle between down/deployed (left at 0.5125, right
at 0.4875) and up/retracted (left at 0.80, right at 0.20).
`PositionalServoTuning.flowerStepMillis` controls the interval between commands
and defaults to 150 ms.

## Match TeleOp bring-up

Automatic mode is on by default. In Panels, use `MatchTeleOpTuning` and
re-init after changing `enabled`, `dryAim`, `useFourthBeam`, the flywheel trim
gain, or the turret feedback and servo calibration settings. Set
`enabled=false` for the previous chassis-aim mode. Use this sequence.

1. **Intake and Pollen Diagnostic**. Block each beam individually from the
   flywheel end toward the intake. A blocked active-low beam should read
   `raw=true` and settle to `stable=true`. Hold RB or LB to check forward or
   reverse at low power. The two linked motors should turn the mechanism in
   the same logical direction. The fourth slot uses a longer debounce and
   stays disabled in match mode until you set `useFourthBeam=true`. With the
   fourth slot disabled, automatic intake stops when the first three are full.
2. **Turret Encoder and Jog Diagnostic**. Check that unpowered hand rotation
   gives consistent encoder counts. Measure ticks over a known angle to
   determine `turretTicksPerTurn` at the turret output. Set servo signs so both
   act together and use hand movement to set `turretEncoderSign` so increasing
   angle is counterclockwise when viewed from above. Set `turretMinDegrees` and
   `turretMaxDegrees` inside the physical travel. Tap X at the physical center.
   After calibration and centering, bumpers jog in short pulses and D-pad
   holds a ±15° test target. Releasing the control sets zero power. A stalled or wrong-direction encoder latches a fault
   during closed-loop tracking and X clears it after you correct the cause.
   A stationary encoder cannot prove cable continuity while already on target.
3. **Flywheel RPM Hold Diagnostic**. Keep the path clear. Set an exact target
   in Panels under `FlywheelTrialTuning`. Let both wheels come to rest and
   hold RB to start a timed step using the match controller with its tuning
   frozen for that trial. Release RB or press A to stop. The blocker stays
   closed and the trace is exported for offline scoring.
   See [Shooter LQR and trial workflow](docs/control/shooter-lqr.md).
4. **HIVE and Pinpoint Diagnostic**. Configure the Limelight mount and start
   pose using [HIVE vision](docs/hive-vision.md). Move the robot by hand and
   compare the Pinpoint, fused, and capture-time-corrected Limelight poses.
   Tip each HIVE and check that the reported upper cell changes. This
   diagnostic has no actuator outputs.
5. **BioBuzz NextFTC Kotlin TeleOp**. Set `dryAim=true` for turret tracking with the flywheel and feed disabled.
   Center the turret by hand, then tap G2 X while the shoot button is
   released. Use G1 D-pad left to choose the HIVE (starts BLUE).
   Click G1 right stick for detailed telemetry. Hold RB while driving and
   compare the turret target and actual angle. Verify aiming from both sides of center and at both HIVE tips.
6. **Stationary shots, then moving shots**. Set the launcher pivot and yaw
   offsets and set `shotCalibrationRpm` to the G1 preset used to measure
   the flight and range (default 3240 RPM). Set
   `minShotDistanceInches`/`maxShotDistanceInches` to a range verified at
   that preset and hood position. Feed waits for the selected preset to match
   the calibrated RPM. Set `dryAim=false` and re-init. The
   controller can aim at rest without a flight measurement. For motion,
   measure a successful stationary shot's `flightReferenceDistanceInches`
   from the turret pivot to the cell in the field plane and the matching
   `flightSeconds` from ball exit to the cell. Measure `releaseSeconds`
   from roller motion to ball release. This sets the indexed feed pulse
   length. The controller adds any remaining blocker travel delay and starts
   the pulse timer when roller power is committed. The initial limits are 6 in/s translation and 15°/s
   turn rate. Verify lead before raising them.

In automatic match mode, hold **G1 right trigger** to collect or **G1 right
bumper** to shoot. Hold both to collect while waiting for a shot. Collection
pauses when the blocker is moving. Holding both controls overrides the
storage-full cutoff while waiting for a shot, and timed feeding takes
over when the shot qualifies. Both sticks remain available while shooting. G1 A cancels
mechanism output while held. G1 left trigger reverses the rollers when a shot
isn't requested. Both match TeleOps start at **1,850 RPM**. D-pad up/down
adjusts the flywheel preset, and G2 X confirms turret center. The extra
1,850 RPM step sits between 1,845 and 1,867.5 RPM. In chassis-aim mode,
manual Y uses the same fraction of 4,500 RPM (about 41% power initially).
The automatic feed gate still requires the calibrated RPM, initially 3,240. The shot gate requires detected pollen, a fresh synchronized
HIVE observation, a ready Pinpoint, agreement with the fused pose, a reachable turret angle
inside the calibrated shot range, and live flywheel RPM. Aim and RPM must
hold for 100 ms before feeding. Each new pulse requires a committed close command
and a current beam reading. A short gap between beams can only extend a pulse
already in progress.
Each timed pulse closes the blocker and starts a fresh readiness check.
Forward collection waits for the blocker to close after a shot. Verify that
one pulse transfers one piece on the actual mechanism.

### How shooting on the move works

Each frame, the controller picks the upper cell of the selected HIVE and
rotates Pinpoint's translation velocity into the fused Limelight/Pinpoint
field frame. It projects the chassis position and yaw through the blocker
and roller delay to find where the turret pivot will be at ball release.

Dividing the measured distance by flight time gives an effective horizontal
launch speed at the calibrated RPM and hood setting. The solver subtracts
the velocity the pollen inherits from the chassis and rotating pivot. It
solves for the flight time and turret bearing that take the pollen to the
cell, and checks the resulting launch-relative distance against the shot
band. Telemetry shows the predicted flight time and distance.

The model assumes constant chassis velocity and yaw rate over the shot.
Elevation and RPM use the calibrated hood setting and selected preset.
Validate shot grouping, voltage headroom, and loop timing before widening
the distance or drive-speed limits.
