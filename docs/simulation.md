# Simulation

Runs the team's real OpModes on a simulated robot, on the development computer. Nothing is sent to a robot.

```sh
tools/sim/replay.sh       # every scenario, then opens the replay page
tools/sim/drive.sh        # drive the match TeleOp yourself at http://localhost:8569
tools/sim/stress.sh       # 200 random runs of each auto; takes 5 to 15 minutes
```

`replay.sh` writes one self-contained page, `TeamCode/build/sim/replay.html`: the field from above, a time slider, shooter speed, events, the checks of each run and the last stress result. The same scenarios are part of the normal unit tests, so an auto that no longer ends at the parking spot written in the test fails the build. The robot is always set down where the OpMode says it starts, so a wrong start pose is not caught.

`drive.sh 10` stays up for 10 minutes; Ctrl+C stops it. The page takes a keyboard or real gamepads and lists the keys. `SimLivePageTest` checks its server in every test run.

## Sideswipe assumptions

The simulated flywheel encoder is connected to `driveFL`. The simulator confirms
a closed blocker for shooting autos. It uses zero-degree route angles and
the positional turret travel timer for those tests. It cannot verify real
turret travel, angle calibration or moving-shot accuracy. Production route angles
stay unset until calibrated.

The INIT suite exercises the default automatic TeleOp. The Sideswipe chase replay
uses active-low beams derived from the simulated hopper. The live drive page
and the original driving and shooting scenarios select chassis aim with no beams,
so they can also test manual shots and the camera-only push timeout.

## Collection routes

`BioBuzzRed1.5` and `BioBuzz Auto Blue` now collect in the near corner, return to the same side of the HIVE for their second feed and pass outside the HIVE frame to park. The blue path rotates the red one 180° about the center of the 141.5-inch field. The first shot and the two-inch, three-degree aiming window are unchanged.

| Pose | Red x, y, heading | Blue x, y, heading |
| --- | --- | --- |
| Pickup | 13.5, 13.5, −165° | 128.0, 128.0, 15° |
| Second feed | 58.5, 12.0, −90° | 83.0, 129.5, 90° |
| Park | 14.5, 108.0, 4.39° | 127.0, 33.5, 184.39° |

Only these two routes cap Pedro's requested velocity at 28 in/s to reduce corner overshoot. Each segment waits for Pedro to settle and checks its endpoint. Both nominal replays run two one-second transfers, collect two balls, fire four and park in about 15.6 seconds without contact. Three shots score in the model. The fourth goes long after the HIVE tips. The second turret angle needs a new measurement at the revised pose.

With seed 1228, all 200 randomized red runs finished and parked without hitting a HIVE or FLOWER. Eleven touched the wall, with a peak hit of 10.4 in/s. In 114 runs the robot fired at least four balls. In 43 runs it never fired. The simulation varies the flywheel and transfer behavior as well as the drive, and the RPM interlock remains active. All ten paired blue checks matched red on completion, parking, shot count and tipping.

To repeat just this check without replacing the historical all-route data, run the following from the project root.

```sh
SIM_STRESS_ONLY=BioBuzzRed1_5 SIM_STRESS_JSON="$PWD/TeamCode/build/sim/collection-stress.json" tools/sim/stress.sh 200 1228
```

## Backup tip autos

Four OpModes in the group **Backup**, for a match day without the auto dog. Nothing here has run on a robot.

| OpMode | Route |
| --- | --- |
| Backup A RED / BLUE | Launch 4, garden, launch, rear FLOWER, launch, (alliance-wall FLOWER, launch), park |
| Backup B RED / BLUE | Launch 4, alliance-wall FLOWER, launch, rear FLOWER, launch, (garden, launch), park |

The step in brackets runs only if there is time. From START to the end `HiveTracker` keeps the turret on the raised CELL: by the robot's pose, optionally corrected by the Limelight by up to `cameraCorrectionDegrees` (0, off, by default). No turret angles have to be measured.

Before the first run:

1. Place the robot with its **back** flat on the audience wall (blue: the far wall) and the intake toward the HIVE. The other shooting autos start the other way round.
2. Turret facing the intake at servo center, flower descorer bar up, blocker closed and confirmed with G2 Y. INIT telemetry says what is missing.
3. Check the values in `TipAutoTuning`: `shooterRpm` 2500, `hoodPosition` 0.60, `feedS`, `startY`.

`TipAutoSimTest` runs them with assumptions of its own: 2500 RPM scores from both spots, balls leave to the front, and a FLOWER gives one ball every 0.3 s with the bar down.

## What is real and what is simulated

Real: every match autonomous OpMode, the match TeleOp from INIT to STOP, their commands and subsystems, Pedro's follower and path math, the shooter controller, the ball detector and tracker, the ball camera's exposure lock, and the chase. Simulated: the motors, the blocker servo, the Pinpoint, the battery, the hub, the cameras' pictures, the balls, the FIELD, and the clock (also Pedro's).

Not run: the SDK's own OpMode thread, the Driver Station link, opening a real camera, Panels, the standalone Auto Dog TeleOps, and the diagnostic OpModes.

Not modelled: other robots, balls that roll or bounce, lighting, and walls that resist turning (a real robot rubs and may stall).

The code is in [`TeamCode/src/test/java/.../sim`](../TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim). `SimWorld` is the physics, `SimField` the FIELD, `SimOpModes` starts the OpModes, `SimulationTest` holds the scenarios and `SimStress` the random runs.

## The FIELD

Sizes come from the *2026-2027 FIRST Tech Challenge Competition Manual, BIOBUZZ, version TU15* ([manual](https://ftc-resources.firstinspires.org/ftc/game/manual)).

| From the manual | Value |
| --- | --- |
| HIVE base (9.6.1, figure 9-8) | 49.46 x 38.95 in. Two floor bars along y; a robot can drive between them, not across them |
| Raised CELL opening | 53.5 to 65.6 in high, HIVEs 25.5 in apart |
| HIVE tips at | 8 POLLEN, or 3 NECTAR and 3 POLLEN. Each raised CELL starts with 3 NECTAR |
| LOADING ZONE | 23 x 11 in |
| Balls | Exactly 4 POLLEN preloaded (10.3.4), at most 4 on board (G407) |
| Points used (table 10-2) | LEAVE 3, PARK 5, TIP 20 |

The manual does not give the thickness of a HIVE bar (we use 2 in) or how far a FLOWER stands out from the wall (4.7 in). Those are guesses. The robot code's `HiveFrame` and the simulator share the same bar sizes.

## What was guessed

Top speeds and coasting come from the tuned values in `pedro/Constants`. Everything marked `GUESS` in `SimParams` was never measured on the robot. The [robot checklist](robot-checklist.md) says how to measure what matters.

| Value | Assumed |
| --- | --- |
| Robot outline | 18 x 18 in |
| Speed-up time, turn radius | 0.22 s, 14 in |
| Grip before the wheels slip | see `gripAccel`; turning and strafing share it |
| Flywheel spin-up and drop per ball | 0.6 s, 10% |
| Feed | 0.35 s per ball at full intake power, slower at less |
| Control loop | 15 ms per pass; stalls can be added |
| Ball camera delay | 0.06 s |
| Which way the shooter points | Out of the rear |
| Launch height and angle | 14 in, 65° |

**Where a shot lands is an estimate.** The ball speed is not measured: it is set so that the team's preset scores from the far-park start. So "in the HIVE" tests the direction, the time and the order of the shots, not whether the preset is right.

Shooter speed per volt is also the team's own estimate, so the simulated flywheel agrees with the controller by construction.

## How sure are the autos?

`stress.sh` runs each auto 200 times. Every run changes all the guesses at once, within the ranges on the replay page: where the robot is set down (1 in, 2 degrees), battery, flywheel strength and spin-up, feed time, grip, wheel strength, loop time and stalls, camera delay and tilt, and so on. The same seed gives the same runs for a given version.

These results were recorded on 28 December 2026 before the Sideswipe merge.
They describe the earlier controller. In the current simulator a stop caused
by an endpoint check counts as a failure, even if the command has ended.

| Auto (red) | Finished | Parked | Fired all 4 | Tipped a HIVE | No hard hit |
| --- | --- | --- | --- | --- | --- |
| Preload park close | 100% | 100% | 30% | 44% | 58% |
| Preload park far | 100% | 97% | 30% | 42% | 78% |
| Auto Dog TEST | 100% | 100% | 30% | 44% | 94% |
| Backup | 100% | 100% | no shot | 0% | 100% |
| Old shoot, collect, shoot | 73% | 73% | 47% | 18% | 5% |
| Old basic red | 100% | 100% | 30% | 0% | 12% |
| Old basic blue | 98% | 98% | 30% | 43% | 1% |

With 200 runs a rate is good to about 7 points either way. A hard hit is a wall above 15 in/s, or the HIVE frame or a FLOWER above 5 in/s. The rates depend on how wide the ranges are: they show what is fragile, not how often it will work at an event.

**Driving is solid; shooting is not.** Two unknowns decide it:

1. **Feed time per ball.** The preload shot feeds for 2 s with the intake at 72%. Four balls fit only if one takes 0.36 s or less at full intake power, and the guess is 0.35 s. With a slower intake the robot parks with balls still on board.
2. **Flywheel speed per volt.** In 24% of the runs nothing was fired. Most of those flywheels gave at least 4% less speed per volt than `kV` says; a few gave much more.

Feeding for 4 s instead of 2 s, tried on the same 200 runs of preload park far:

| `PRELOAD` time in `ShootCommand` | Fired all 4 | Tipped a HIVE | Latest finish |
| --- | --- | --- | --- |
| 2 s (now) | 30% | 42% | 11.0 s |
| 4 s | 77% | 62% | 11.3 s |

The code still has 2 s: it is a tuning value, for the team to change.

The original collection path could jam against the HIVE frame or a FLOWER. The [revised routes](#collection-routes) avoid that crossing.

To look at one run again, take its number from `TeamCode/build/sim/stress-runs.csv`. `SIM_STRESS_ONLY=RedPreloadParkFar tools/sim/stress.sh 26` repeats runs 0 to 25 of that auto; it also overwrites `stress.json`, so restore that afterwards.

## What it found

Changed in the code:

- **Autos stopped 2 to 3 in short, in the simulator.** Pedro reported a path as done before the robot had arrived. `timeoutConstraint` in `pedro/Constants` is now 1000 ms. Autos then stop within 0.3 in and take up to 1 s longer.
- **The auto dog autos collected nothing.** The chase gave up before its turn brought a ball into view. `AutoDogTuning.autoNoBallS` is now 4 s.
- **The auto dog drove into the HIVE frame** at 19 to 25 in/s and could stay stuck there until the end. It now ignores balls behind a bar, parks around the bars, and stops when it is blocked. See [Auto dog](autodog.md).
- **A full robot pushed the next ball to the wall.** Sideswipe stops the chase when the storage beams report full. If the beams are absent or a ball jams, TeleOp also stops when the same ball stays in front for 2 s (`pushStopS`). Release G2 A to reset the timeout.
- **A missing ball camera was silent.** The TeleOp now says so when the driver holds gamepad 2 A.

Left alone, for the team to decide:

- **Which way does the shooter point?** Every shooting auto starts with its rear toward its own HIVE, so the simulator shoots out of the rear. `HiveAimTuning.shooterYawLeftDegrees` is 0, which means out of the front. One of them is wrong. If the shooter fires backward, set it to 180.
- **The basic red auto (`BioBuzzAuto`) starts facing the wrong way.** It starts at 90° but its path holds 270°, and its blue twin starts with the rear to the HIVE. In the simulator all its shots leave the FIELD.
- **The 4th preload ball misses.** Three POLLEN and the 3 NECTAR already there tip the HIVE, so the 4th arrives when the other side is up.
- **The old basic autos hit the HIVE frame.** Basic red and blue meet the frame at about 50 in/s. Keep them off the robot until their paths change.
- **Close-park autos start at y = 6.6 in facing the wall.** That fits only a robot up to 13.2 in long. An 18 in robot also grazes the end of a HIVE bar.
- **The shooter may refuse to fire.** Autonomous requires measured RPM within 1% of target. TeleOp uses a window of up to 60 RPM. With flywheels that give 8% fewer RPM per volt than `kV` says, every auto waits 7 s, keeps its balls and parks. With `kA` set from the real spin-up time, the same flywheels shoot. In chassis-aim mode, both the right bumper and G1 Y require measured RPM. TeleOp feeds after the blocker delay even without a turret solution or detected pollen.
- **Being set down 2 degrees crooked** moves the far parking spot about 3 in, sometimes out of the LOADING ZONE.

Do not raise `kA` without measuring: a value too large for the real flywheel can make the controller overreact.

## Adding a scenario

Copy a one-line `auto(...)` test in `SimulationTest`, or a `teleOp(...)` test for a script of stick movements. An auto needs a constructor that takes a `LongSupplier` clock, as the others have, so that its timers follow simulated time.
