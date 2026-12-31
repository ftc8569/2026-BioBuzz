# Robot checklist

One practice session, safest first. It gets the numbers that matter most in the simulator's random runs (see [Simulation](simulation.md)). Stop at the first step that surprises you. Someone keeps a hand on STOP from step 3 on.

Write the results in the form at the end. Coordinates are Pedro's: inches from the FIELD corner to the robot's center.

## 1. Robot off (10 minutes)

- [ ] Measure length, width, and the wheel spacing: left to right and front to back, center to center.
- [ ] Measure the ball camera: height, distance ahead of and left of the robot's center, downward tilt.
- [ ] **Which side do balls leave from, front or rear?** The autos and the TeleOp's aim setting disagree.
- [ ] Check the `cam` webcam in `Sideswipe.xml` and the primary flywheel encoder on the `driveFL` jack.
- [ ] Does the robot fit between its center and the wall it starts against? Longest that fits: preload park close and Auto Dog TEST 13.2 in, backups 15.6 in, preload park far 18.0 in. If it is longer, correct the start pose first.

## 2. Blocker (5 minutes)

Sideswipe uses 0.78 closed and 0.65 open over the 500–2500 µs PWM range.
The blocker and shooter motor diagnostics require confirmation on every INIT.

- [ ] Remove all balls. Release G2 Y during INIT, verify the blocker is physically closed, then press G2 Y.
- [ ] In Blocker Diagnostic, START commands closed. G1 B requests open and G1 A requests closed. Check for binding. Stop cancels pending commands.

## 3. Wheels off the floor (5 minutes)

- [ ] Each stick direction turns the wheels the right way. Everything stops on STOP.
- [ ] Hold gamepad 2 A with a ball on the left, then on the right: the wheels turn toward it. Touch a gamepad 1 stick: the chase stops at once.

## 4. Shooter at a net (20 minutes): the most useful numbers

For this chassis-aim test, set `MatchTeleOpTuning.enabled=false` before INIT. TeleOp closes the blocker automatically at START. Restore automatic mode for turret testing. Click gamepad 1's right stick for detailed telemetry. Film the shots from the side.

- [ ] **Feed time.** Load 4 balls and hold the right bumper. From the film: seconds from the first ball to the last, divided by 3.
- [ ] **Speed per volt.** Hold the right bumper until the speed is steady. Write down the requested voltage and flywheel 1's RPM. `kV` = volts / RPM. Skip it if motor power reads 1.00.
- [ ] **Spin-up.** Hold Y from rest and film the RPM: seconds to 63% of the final speed. `kA` = that time x `kV`.
- [ ] **The gate.** With the right bumper the blocker should open within about 2 s. If it opens late or never, the autos will keep their balls: put in the new `kV` and `kA` and try again before any auto.
- [ ] RPM just before and just after a ball.

## 5. Floor, empty FIELD (15 minutes)

- [ ] TeleOp at half stick, then Pedro's "Localization Test": drive 48 in along a tape. The pose agrees within 1 in.
- [ ] Film a start from rest at a fixed stick next to the tape. Once the speed is steady, note time t, distance d and speed v. Speed-up time = t - d/v.
- [ ] Set the auto dog's start pose, then chase one ball 1 m ahead. Cover the camera: the robot stops within about half a second.

## 6. Autos, in this order (15 minutes)

For shooting autos, verify that 0.5 faces forward, set the route angle and check `turretFullTravelMillis` against measured travel. In INIT confirm the closed blocker with G2 Y. Measure from the walls to the robot's center after each run. Within 1 in is good.

| Auto | Red stops at x, y | Blue stops at x, y |
| --- | --- | --- |
| 1. Preload park far | 12.4, 117.2 | 129.1, 24.3 |
| 2. Backups | 12.7, 106.0 | 128.8, 35.5 |
| 3. Preload park close | 11.3, 94.2 | 130.2, 47.3 |
| 4. Auto Dog TEST | 11.3, 94.2 | 130.2, 47.3 |
| 5. BioBuzzRed1.5 / BioBuzz Auto Blue | 14.5, 108.0 | 127.0, 33.5 |

- [ ] Preload exactly 4 POLLEN. Count how many are fired and how many go in.
- [ ] Set the robot down square, against something straight: 2 degrees crooked can miss the far LOADING ZONE.
- [ ] Preload park close: watch the corner near the wall and the end of the HIVE bar.
- [ ] Auto Dog TEST: note the time from the end of the shot to the first ball seen. It must be under 4 s (`autoNoBallS`).
- [ ] For the collection routes, recalibrate the second turret angle at the revised shot pose, in inches and degrees. Red is (58.5, 12.0, −90°) and blue is (83.0, 129.5, 90°). The original far-wall calibration no longer applies. Check clearance and both transfer windows in the [desktop replay](simulation.md#collection-routes).
- [ ] **Do not run BasicRed or BasicBlue.** In the simulator they hit the HIVE frame at about 50 in/s. Their paths must change first.

## Form

Date: ____________  Battery: ______ V  Filled in by: ____________

| What | Guess now | Measured | Goes into |
| --- | --- | --- | --- |
| **Feed time per ball, right bumper** | about 0.5 s | | `feedSecondsPerBall` = this x 0.7; `PRELOAD` time in `ShootCommand` |
| **Volts / RPM (`kV`)** | 0.00240 | | `ShooterLqrTuning.kV`; `shooterRpmPerVolt` = 1 / kV |
| **Flywheel spin-up to 63%** | 0.6 s | | `shooterTau`; `kA` = this x kV |
| **Balls leave from** | rear | | `HiveAimTuning.shooterYawLeftDegrees`: 0 front, 180 rear |
| RPM before / after a ball | 10% drop | | `shotDropFraction` |
| Robot length, width | 18, 18 in | | `length`, `width`; `ROBOT_LENGTH_IN` in `BioBuzzBackupAuto` |
| Wheel spacing: (side + front) / 2 | 14 in | | `turnRadius` |
| Speed-up time | 0.22 s | | `driveTau` |
| Camera height, ahead, tilt | 0.28 m, 0.15 m, 28° | | `cam...` in `AutoDogTuning` |
| Blocker closed, open | 0.0, 0.92 | | `ShooterSubsystem` |
| Balls fired / scored, park far | 4 / 3 | | |
| Stops at x, y: far | see step 6 | | |
| Stops at x, y: backup | see step 6 | | |
| Stops at x, y: close | see step 6 | | |
| Stops at x, y: Auto Dog TEST | see step 6 | | |

Names without a file are in `SimParams` (`SimWorld.kt`). Leave the other guesses alone: in 200 random runs none of them had a clear effect. After filling them in, run `tools/sim/replay.sh` and `tools/sim/stress.sh`. A check that fails with measured values is a real warning about the robot.
