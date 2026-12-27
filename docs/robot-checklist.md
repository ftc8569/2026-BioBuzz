# Robot checklist

What the simulator could not tell us, safest first. Stop at the first step that surprises you: the later steps rely on it. Someone keeps a hand on STOP in every step from 3 on.

Coordinates are Pedro's: inches from the FIELD corner to the robot's center.

## 1. Robot off: tape measure

- [ ] Length and width, with everything that sticks out.
- [ ] Wheel spacing: track (left to right) and wheelbase (front to back), center to center.
- [ ] Ball camera: height, distance ahead of and left of the robot's center, and downward tilt. The values in `AutoDogTuning` are placeholders.
- [ ] How many balls you preload and how many fit.
- [ ] **Compare the length with the start poses.** The robot must fit between its center and the wall it faces.

| Autos | Start distance from the wall | Longest robot that fits |
| --- | --- | --- |
| Preload park close, Auto Dog TEST | 6.6 in | 13.2 in |
| Backups | 7.8 in | 15.6 in |
| Preload park far, BioBuzzRed1.5, BioBuzz Auto Blue | 9.0 in | 18.0 in |

If the robot is longer, correct the start pose first. The robot must really stand where the code says it does.

## 2. Confirm the blocker positions

"Blocker Diagnostic" and "Shooter Motor Diagnostic" do not move the blocker until this is done, and say so on the Driver Station. They used 0.24 closed and 0.45 open; the match code has used 0.78 and 0.65 since October 17.

- [ ] Take the horn off the blocker servo and every ball out of the robot. Wheels off the floor.
- [ ] Start the match TeleOp. The servo goes to 0.78. Fit the horn so that the blocker is closed.
- [ ] Hold Y, wait 3 s for the timed feed (the flywheels and the intake run: hands clear), or hold Y and B to open at once. It goes to 0.65. The blocker must be fully open and nothing may bind or buzz.
- [ ] If that is right, set `CONFIRMED_BLOCKER_POSITIONS` in `BlockerDiagnosticTeleOp.kt` to `BlockerPositions(closed = 0.78, open = 0.65)`. If not, correct `ShooterSubsystem` first and use its values in both places.

## 3. No motors: "Auto Dog Diagnostics"

This OpMode never opens a motor. It needs the `globalShutter` webcam in the robot configuration. The checked-in `BioBuzz.xml` does not list it (nor the Limelight), so add it on the robot first; without it nothing chases. Open `http://192.168.43.1:8570`.

- [ ] Push the robot by hand: forward, left, then a counterclockwise turn. The pose on the page follows, with the right signs.
- [ ] Put a ball at a taped spot 1 m, then 2 m away. The page shows it there. If it is too near or too far, correct the tilt first.
- [ ] Under your lights every ball is circled and nothing else is.

## 4. Wheels off the floor, no balls

- [ ] TeleOp: each stick direction turns the wheels the right way. Everything stops on STOP.
- [ ] TeleOp: hold gamepad 1 right bumper. Both flywheels spin the same way as in a shot, and the blocker opens only at speed.
- [ ] TeleOp: hold gamepad 2 A with a ball in view to the left, then to the right. The wheels turn toward it. Touch a gamepad 1 stick: the chase stops at once.
- [ ] Auto Dog TEST: after the shot the wheels turn the robot counterclockwise to search. Then press STOP. The robot cannot finish this one in the air.

## 5. On the floor, empty FIELD, slow

- [ ] "MoveForwardLeft": moves forward and left for a quarter of a second.
- [ ] TeleOp at half stick, then the Pedro "Localization Test": drive 48 in along a tape. The pose agrees within 1 in.
- [ ] Measure speed-up and turning (table below).

## 6. Shooter, aimed at a net

- [ ] Measure the flywheels and the feed (table below), with detailed logging on (click gamepad 1's right stick).
- [ ] **Do this before any auto:** hold the right bumper. The blocker should open within about 2 s. The autos give up after 7 s and keep their balls. If it opens late or never, the flywheels probably turn more than about 7% slower per volt than the code assumes. Measure `kV` and `kA` and try again.
- [ ] The RPM settles on the target. The controller cannot remove a steady error by itself: if one stays, `kV` is wrong.

## 7. Chase in TeleOp

Leave the speed caps in `AutoDogTuning` as they are.

- [ ] Set `startXInches`, `startYInches` and `startHeadingDeg` to where the robot stands. They count from the center of the FIELD, and without them the FLOWER zones are in the wrong place.
- [ ] One ball, 1 m ahead. Then three balls. Then one near a FLOWER, which it must leave alone.
- [ ] Cover the camera during a chase: the robot stops within about half a second.

## 8. Autos, one at a time, in this order

Measure from the walls to the robot's center after each run. In the simulator they stop within 0.3 in; within 1 in is good.

| Order | Auto | Red stops at x, y | Blue stops at x, y |
| --- | --- | --- | --- |
| 1 | Preload park far | 12.4, 117.2 | 129.1, 24.3 |
| 2 | Backups | 12.7, 106.0 | 128.8, 35.5 |
| 3 | Preload park close | 11.3, 94.2 | 130.2, 47.3 |
| 4 | Auto Dog TEST | 11.3, 94.2 | 130.2, 47.3 |

- [ ] Preload park far: note whether it stops short. We raised Pedro's settle time to 1 s for this (`timeoutConstraint` in `pedro/Constants`).
- [ ] Preload park close: watch the corner near the wall as the robot turns away.
- [ ] Auto Dog TEST: the slow turn away from the wall may stall. Note how long it takes to see the first ball. It must be less than `autoNoBallS` (4 s).
- [ ] **Leave BasicRed, BasicBlue, BioBuzzRed1.5 and BioBuzz Auto Blue for last**, or change their paths first. In the simulator they reach a wall at 12 to 24 in/s.

## Measurements that replace the guesses

Put each result into `SimParams` (in `SimWorld.kt`), and into the robot code where one is named. The top rows matter most.

| Measure | How | Guess now | Goes into |
| --- | --- | --- | --- |
| Robot length, width | Step 1 | 18, 18 in | `length`, `width`; `ROBOT_LENGTH_IN` in `BioBuzzBackupAuto` |
| Ball camera mount | Step 1, corrected in step 3 | 0.28 m high, 0.15 m ahead, 28° down | `cam...` in `AutoDogTuning` |
| Speed-up time | Film a start from rest at a fixed stick, next to a tape. Once the speed is steady, note time t, distance d and speed v: **t − d/v** | 0.22 s | `driveTau` |
| Search turn | Time one full turn during the search in Auto Dog TEST, clear of the wall | About 5 s per turn at 0.25 power | Check `autoNoBallS`; adjust `turnRadius` until the simulator agrees |
| Flywheel speed per volt | Hold the right bumper until the speed is steady: **kV = volts / RPM** (requested voltage and flywheel 1 RPM in telemetry; not when motor power reads 1.00) | 0.00240 | `kV` in `ShooterLqrTuning`; `shooterRpmPerVolt` = 1/kV |
| Flywheel spin-up | Hold Y (fixed power) from rest and record the RPM: **time to 63% of the final speed** | 0.6 s; the controller assumes 0.06 s | `shooterTau`; `kA` = that time × kV |
| Feed rate | Film a full hopper being shot: seconds between balls | 0.35 s | `feedSecondsPerBall` |
| Speed lost per ball | RPM just before and just after a ball: **drop / before** | 10% | `shotDropFraction` |
| Preload, hopper size | Step 1 | 3, 5 balls | `preload`, `hopperCapacity` |
| Turn radius (first value) | (track + wheelbase) / 2 | 14 in | `turnRadius` |
| Blocker travel | Film it opening | 0.15 s | `servoSeconds` |

Turn speed-up, grip, friction and battery resistance have small effects. Leave those guesses alone.

The feed rate also decides whether an auto empties the hopper: preload shots feed for 2 s, the older shoot-collect-shoot autos for only 1 s per shot.

Then run `tools/sim/replay.sh`. If a check fails with the measured values, that is a real warning about the robot. See [Simulation](simulation.md).
