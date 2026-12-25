# BioBuzz robot code

FTC team 8569's 2026–27 robot controller. The project uses FTC SDK 12.0, NextFTC 1.0.0, Pedro Pathing 3.0.2, and Panels. The [upstream FTC SDK repository](https://github.com/FIRST-Tech-Challenge/FtcRobotController) hosts the release notes and sample OpModes.

## Local verification

```sh
./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
python3 -m unittest discover -s tools/hive_camera
```

The camera tests use the packages in [tools/hive_camera/requirements.txt](tools/hive_camera/requirements.txt). Both commands run on the development computer. The unit tests include a simulation of every autonomous routine and the match TeleOp. `tools/sim/replay.sh` shows those runs in a browser and `tools/sim/drive.sh` lets you drive the simulated robot. See [Simulation](docs/simulation.md) for what it models and what it cannot tell you. See [AGENTS.md](AGENTS.md) for the robot access restrictions.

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

Match TeleOp samples hardware once, executes one NextFTC command pass, and commits changed outputs once per frame. Drive and shooter/intake commands have explicit subsystem requirements. Diagnostics sample at their own cadence. [Loop profiling](docs/loop-profiling.md) describes the timing rows and how to read them. [Shooter LQR](docs/control/shooter-lqr.md) describes the voltage controller and RPM feedback. The blocker stays at its existing position during INIT and is controlled after START.

Autonomous routines compose the same NextFTC command interface into route sequences. The guarded autonomous loop owns the root command and cancels it on Stop or failure. Match autos that shoot skip a shot if seven seconds elapse before feeding begins. They continue the route, preserving the full feed duration for a shot that is already transferring. The autonomous error display identifies the phase when a device or controller fails. Backup autos hold the park pose until Stop.

[HIVE vision and aiming](docs/hive-vision.md) describes the optional Limelight pipeline, moving heading lock, and Panels pose traces. The checked-in [robot configuration](TeamCode/robot-configs/BioBuzz.xml) omits the Limelight entry. HIVE vision requires a device named `limelight`, with SnapScript pipeline 8 by default.
