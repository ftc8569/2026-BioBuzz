# BioBuzz robot code

FTC team 8569's 2026–27 robot controller. The project uses FTC SDK 12.0, NextFTC 1.0.0, Pedro Pathing 3.0.1, and Panels. The [upstream FTC SDK repository](https://github.com/FIRST-Tech-Challenge/FtcRobotController) hosts the release notes and sample OpModes.

## Local verification

```sh
./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
python3 -m unittest discover -s tools/hive_camera
```

The camera tests use the packages in [tools/hive_camera/requirements.txt](tools/hive_camera/requirements.txt). Both commands run on the development computer. See [AGENTS.md](AGENTS.md) for the robot access restrictions.

## Code map

| Path | Responsibility |
| --- | --- |
| [TeleOp](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop) | Driver controls, frame scheduling, hardware I/O, and match telemetry |
| [Autonomous](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autos) | Basic, collection, preload-and-park, backup, and timed-move routines |
| [Pedro](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro) | Pinpoint localization, path following, and tuning |
| [Vision](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/vision) | Limelight SnapScript input, clock synchronization, and pose estimation |
| [Camera tools](tools/hive_camera) | SnapScript source, camera configuration snapshots, desktop tools, and test fixtures |

Match TeleOp reads hardware before computing and committing outputs, and samples diagnostics at the telemetry cadence. [Loop profiling](docs/loop-profiling.md) describes the timing rows and how to read them. [Shooter LQR](docs/control/shooter-lqr.md) describes the voltage controller and RPM feedback. The blocker stays at its existing position during INIT and is controlled after START.

Match autos that shoot skip a shot if seven seconds elapse before feeding begins. They continue the route, preserving the full feed duration for a shot that is already transferring. The autonomous error display identifies the phase when a device or controller fails. Backup autos hold the park pose until Stop.

[HIVE vision and aiming](docs/hive-vision.md) describes the optional Limelight pipeline, moving heading lock, and Panels pose traces. The checked-in [robot configuration](TeamCode/robot-configs/BioBuzz.xml) omits the Limelight entry. HIVE vision requires a device named `limelight`, with SnapScript pipeline 8 by default.
