# Simulation

Runs the team's real OpModes on a simulated robot, on the development computer. Nothing is sent to a robot.

```sh
tools/sim/replay.sh       # every OpMode below, then opens the replay page
tools/sim/drive.sh        # drive the match TeleOp yourself at http://localhost:8569
```

`replay.sh` writes one self-contained page, `TeamCode/build/sim/replay.html`: the field from above, a time slider, shooter speed, events, and the checks of each run. The same runs are part of the normal unit tests, so a change that makes an auto park in the wrong place fails the build. `drive.sh 10` stays up for 10 minutes; Ctrl+C stops it. The page takes a keyboard or real gamepads and lists the keys.

## What is real and what is simulated

Real: every OpMode, command and subsystem, Pedro's follower and path math, the shooter controller, the ball detector and tracker, and the chase. Simulated: the motors, the blocker servo, the Pinpoint, the battery, the hub, the cameras' pictures, the balls, and the clock.

The code is in [`TeamCode/src/test/java/.../sim`](../TeamCode/src/test/java/org/firstinspires/ftc/teamcode/sim). `SimWorld` is the physics, `SimOpModes` starts the OpModes, `SimulationTest` holds the scenarios.

Not modelled: other robots, the HIVE and FLOWERS as obstacles, where a shot lands, balls that roll or bounce, lighting, wheel slip in turns, a slow loop (each pass takes 15 ms), and device failures other than a stopped ball camera. **A shot in the simulator means a ball left the shooter, not that it scored.**

## What was guessed

Top speeds and coasting come from the tuned values in `pedro/Constants`. These were never measured on the robot. They are marked `GUESS` in `SimParams`; replace them as they are measured.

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

- **Autos stopped 2 to 3 in short.** Pedro starts holding the end pose at 97.5% of a path and, after its default 100 ms, reports that it is done whether or not the robot has arrived. The autos then cut the motors. `timeoutConstraint` in `pedro/Constants` is now 1000 ms. Current autos stop within 0.3 in and take up to 1 s longer.
- **The auto dog autos collected nothing.** The robot shoots facing the wall and the chase gave up after 2 s without a ball, just before the turn brought one into view. `AutoDogTuning.autoNoBallS` is now 4 s, and all 3 balls are collected. The turn speed is partly a guess, so check this one on the robot.

Left alone, for the team to decide:

- **Close-park autos start at y = 6.6 in facing the wall.** That fits only a robot up to 13.2 in long. The far-park autos use 9.04 in.
- **The basic red and blue autos end 8.97 in from the wall**, 0.03 in less than half of an 18 in robot, and reach it at 12 to 14 in/s.
- **The shoot-collect-shoot autos** turn `holdEnd` off, so each path ends while the robot is moving: they touch walls and stop about 3 in past the last pose.
- **Being set down 2 degrees crooked** moves the far parking spot about 3 in and into the wall.
- **A full hopper.** With 5 balls on board the auto dog in TeleOp pushes the next ball ahead of it instead of stopping.

## Adding a scenario

Copy a one-line `auto(...)` test in `SimulationTest`, or a `teleOp(...)` test for a script of stick movements. An auto needs a constructor that takes a `LongSupplier` clock, as the others have, so that its timers follow simulated time.
