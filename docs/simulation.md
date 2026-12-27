# Simulation

Runs the team's real OpModes on a simulated robot, on the development computer. Nothing is sent to a robot.

```sh
tools/sim/replay.sh       # every OpMode below, then opens the replay page
tools/sim/drive.sh        # drive the match TeleOp yourself at http://localhost:8569
```

`replay.sh` writes one self-contained page, `TeamCode/build/sim/replay.html`: the field from above, a time slider, shooter speed, events, and the checks of each run. The same runs are part of the normal unit tests, so an auto that no longer ends at the parking spot written in the test fails the build. The robot is always set down where the OpMode says it starts, so a wrong start pose is not caught. `drive.sh 10` stays up for 10 minutes; Ctrl+C stops it. The page takes a keyboard or real gamepads and lists the keys.

## What is real and what is simulated

Real: every autonomous OpMode, the match TeleOp's loop, their commands and subsystems, Pedro's follower and path math, the shooter controller, the ball detector and tracker, and the chase. Simulated: the motors, the blocker servo, the Pinpoint, the battery, the hub, the cameras' pictures, the balls, and the clock (also Pedro's).

Not run at all: the TeleOp's own INIT, opening and locking the ball camera, frame time stamps, the standalone Auto Dog TeleOps, and the diagnostic OpModes.

The code is in [`TeamCode/src/test/java/.../sim`](../TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim). `SimWorld` is the physics, `SimOpModes` starts the OpModes, `SimulationTest` holds the scenarios.

Not modelled: other robots, the HIVE and FLOWERS as obstacles, where a shot lands, balls that roll or bounce, lighting, wheel slip in turns, walls that resist turning (a real robot rubs and may stall), a slow loop (each pass takes 15 ms), and device failures other than a stopped ball camera. **A shot in the simulator means a ball left the shooter, not that it scored.**

## What was guessed

Top speeds and coasting come from the tuned values in `pedro/Constants`. These were never measured on the robot. They are marked `GUESS` in `SimParams`; replace them as they are measured. The [robot checklist](robot-checklist.md) says how to measure them.

| Value | Assumed | Matters for |
| --- | --- | --- |
| Robot outline | 18 x 18 in | Every wall contact |
| Speed-up time, turn radius | 0.22 s, 14 in | Path overshoot, how long the chase searches |
| Flywheel spin-up time constant and drop per ball | 0.6 s, 10% | Time of the first shot, speed between shots |
| Feed rate, preload, hopper | 0.35 s per ball, 3, 5 | Balls per shot |
| Battery resistance, blocker travel, stiction, grip | see `SimParams` | Small effects |

Shooter speed per volt is the team's own estimate, so the simulated flywheel agrees with the controller by construction. It says nothing about the real shooter's accuracy.

## What it found

Changed in the code:

- **Autos stopped 2 to 3 in short, in the simulator.** Pedro starts holding the end pose at 97.5% of a path and, after its default 100 ms, reports that it is done whether or not the robot has arrived. The autos then cut the motors. `timeoutConstraint` in `pedro/Constants` is now 1000 ms. Current autos then stop within 0.3 in and take up to 1 s longer. The distances depend on the guessed speed-up time: a quicker robot was hardly short before. The longer hold was better for every value tried (0.08 to 0.5 s), so check the size of the gain on the robot, not whether it helps. The Foresight tuner prints this line too, so that pasting new values keeps it.
- **The auto dog autos collected nothing.** The robot shoots facing the wall and the chase gave up after 2 s without a ball, just before the turn brought one into view. `AutoDogTuning.autoNoBallS` is now 4 s, and all 3 balls are collected. The turn speed is partly a guess, so check this one on the robot.

Left alone, for the team to decide:

- **The shooter may refuse to fire.** The blocker opens only within 1% of the target speed, and the controller cannot remove a steady error. With the present estimates, flywheels that give 8% fewer RPM per volt than `kV` says never get there: every auto that shoots waits 7 s, keeps its balls and parks. TeleOp's right bumper has the same gate (Y does not). Measuring `kV` and the spin-up time fixes it.
- **Close-park autos start at y = 6.6 in facing the wall.** That fits only a robot up to 13.2 in long, and any robot rubs a corner on the wall as it turns away. In the auto dog autos that turn is at quarter power and may stall. The far-park autos use 9.04 in.
- **The basic red and blue autos end 8.97 in from the wall**, 0.03 in less than half of an 18 in robot, and reach it at 12 to 14 in/s.
- **The shoot-collect-shoot autos** turn `holdEnd` off, so each path ends while the robot is moving: they reach the corner at 24 in/s and stop about 3 in past the last pose.
- **Being set down 2 degrees crooked** moves the far parking spot about 3 in and into the wall.
- **A full hopper.** With 5 balls on board the auto dog in TeleOp pushes the next ball ahead of it instead of stopping.

### How much the shooter's spin-up matters

The controller's settings imply 0.06 s and the simulator assumes 0.6 s. For the preload park far auto:

| Real spin-up (time to 63%) | First shot | Balls fired | Auto finished |
| --- | --- | --- | --- |
| 0.06 s | 0.95 s | 3 of 3 | 5.6 s |
| 0.6 s | 1.4 s | 3 of 3 | 6.1 s |
| 1.5 s | 2.5 s | 3 of 3 | 7.2 s |
| 3 s | 4.4 s | 3 of 3 | 9.1 s |

The preload auto dog and shoot-collect-shoot autos behave the same way. So the autos barely depend on the real spin-up time, but they do depend on the controller knowing it. A `kA` that is too small makes a weak controller:

| Flywheels, RPM per volt | `kA` 0.00015 (now) | `kA` set from the real 0.6 s |
| --- | --- | --- |
| As estimated | 3 of 3 | 3 of 3 |
| 7% weaker | 3 of 3 | 3 of 3 |
| 8 to 20% weaker | **0 of 3** | 3 of 3 |
| 10% stronger | 3 of 3, 2% too fast | 3 of 3 |

Do not raise `kA` without measuring: a value too large for the real flywheel can make the controller overreact.

## Adding a scenario

Copy a one-line `auto(...)` test in `SimulationTest`, or a `teleOp(...)` test for a script of stick movements. An auto needs a constructor that takes a `LongSupplier` clock, as the others have, so that its timers follow simulated time.
