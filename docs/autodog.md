# Auto Dog: chase POLLEN and NECTAR

The robot drives itself onto the nearest ball while a driver holds A. Everything runs on
the robot: a wide global shutter webcam on the Control Hub finds the balls, a tracker
follows each one in field coordinates using Pinpoint odometry, and a controller drives the
intake onto the nearest.

```
global shutter webcam --USB--> Control Hub
  BallVisionProcessor   camera thread: yellow / red / blue round blobs, per frame
  BallTracker           OpMode loop: pixel -> field projection, one Kalman filter per ball
  ChaseDriver           turn toward the target, then drive onto it with the intake on
```

The tracker is a Kotlin port of [ftc8569/BioBuzzAutoDog](https://github.com/ftc8569/BioBuzzAutoDog)
(`python/autodog/`), which also has the design doc, the simulator and the reasons behind
each tuning default.

## Files (`TeamCode/.../teamcode/autodog/`)

- `AutoDogChaseTeleOp.kt`: the "Auto Dog Chase" TeleOp (group Test)
- `BallVision.kt`: `BallDetector` (HSV blobs with a roundness check) and the
  `BallVisionProcessor` that runs it on the VisionPortal camera thread
- `BallTracker.kt`, `BallTrack.kt`, `Projector.kt`, `TrackerConfig.kt`: the tracker
- `FrameMath.kt`: frame time stamps and pixel bookkeeping
- `ChaseController.kt`: the control law. `AutoDogTuning.kt`: every tunable, and `ChaseDriver`
- `AutoDogLaptopChaseTeleOp.kt`, `AutoDogLink.kt`: the laptop-tracker debugging setup (below)

Tests are in `TeamCode/src/test/.../autodog/`:

- `BallTrackerGoldenTest` replays a simulated chase recorded from the Python tracker
  (`src/test/resources/autodog/tracker_golden.txt`) and checks the Kotlin tracker produces
  the same tracks and targets on every frame.
- `BallDetectorTest` runs the real detector on drawn camera frames using desktop OpenCV
  (`org.openpnp:opencv`, a test-only dependency), including a camera frame to chase target
  run with the camera upright and upside down.
- `OnRobotTrackerTest` and `AutoDogTest` cover projection, the pose buffer, the driver
  interface, the controller and the laptop link.

## Hardware configuration

- A webcam named **`cam`** on the Control Hub. The older name `globalShutter` is accepted when `cam` is absent.
- `pinpoint`, the drive motors and `intake1` / `intake2`, as in the other OpModes.

The camera runs at 1280x720 MJPEG. The built-in intrinsics (`CameraIntrinsics.GLOBAL_SHUTTER_720P`)
come from the chessboard calibration in BioBuzzAutoDog, about 117 degrees wide.

## Controls (gamepad 1)

| Input | Action |
| --- | --- |
| Hold A | Chase the target with the intake on. With no target the robot stops. Releasing A is the dead-man switch. |
| Hold A + B | Same, but spin slowly while there is no target |
| Sticks, A released | Normal manual drive |

A target expires 250 ms after image capture by default (`maxTargetAgeS`). Processing an old frame cannot extend its lifetime. Laptop targets need both a recent capture timestamp and a recent local packet receipt. Future timestamps and nonfinite predictions are ignored.
The speed caps start low (forward 0.35, turn 0.40).

## Running it

1. Measure the camera on the robot and set these in Panels Configurables, under
   `AutoDogTuning`: `camForwardM`, `camLeftM`, `camHeightM` (lens position from the robot
   center and the floor), `camPitchDownDeg`, and `camUpsideDown` if it is mounted inverted.
   They are read when START is pressed. The defaults are placeholders.
2. Keep the robot still during init: the Pinpoint localizer (`Constants.createPinpointLocalizer`, the one the team TeleOp uses) is set up then. Set
   `startXInches`, `startYInches` and `startHeadingDeg` to the robot's starting pose in the
   team's center-origin frame. Off a real field, leave them at 0 and set `gateField` to
   false, so balls "outside the field" are kept.
3. Init "Auto Dog Chase". During init the telemetry shows the camera state and how many
   yellow, red and blue balls it sees, and the Driver Station camera stream circles each
   detection. Check both before pressing START.
4. Press START, then hold A. Dpad left and right change what it chases (telemetry line
   "Chasing"): `ball` (closest of any kind), `pollen`, `nectar`, `group` (closest group of
   any balls), `pollen_group`, `nectar_group`. `AutoDogTuning.chaseMode` sets the mode at
   START, and `nectarColors` ("RB", "R" or "B") limits NECTAR to one alliance.

## What it chases (`Targeting.kt`)

- **Ball map.** The tracker drops a ball a few frames after the camera loses it. `BallMap`
  keeps each ball under its own id: hidden for a moment, it keeps its place, and it is the
  same ball again when the tracker finds it. A ball outside the camera's view is kept for
  `ballMemoryS` (4 s). A ball that should be in view and is not seen for `ballGoneS`
  (1.5 s) is forgotten.
- **Groups.** Balls within `groupLinkM` (0.30 m) of each other are a group. Beyond
  `groupRangeM` (1.0 m) a group is chased at its center. Closer, the aim is the one ball of
  the group nearest the robot.
- **No jumping.** The aim changes only for something closer by `switchMarginM` (0.25 m).
- **The HIVE frame.** A ball is not chosen when the straight drive to it would pass within the
  robot's half width and a margin (`robotHalfWidthM` 0.23 m plus `frameMarginM` 0.03 m) of one of
  the frame's two floor bars (`HiveFrame.kt`, from the manual, TU15 9.6.1). A ball between the two
  side frames can be reached along y, one behind a bar cannot. This holds in the autos, the main
  TeleOp and the standalone chase; `avoidFrame = false` turns it off. The bars are measured from
  the middle of the FIELD, like the FLOWER zones.
- **Piles.** Touching balls merge into one blob that is not round. For `AutoDogVision.clumpColors`
  ("Y") the detector keeps such a blob as one detection at its center.

`Targeting.kt` is a port of `python/autodog/targeting.py`. `TargetingGoldenTest` replays
`src/test/resources/autodog/targeting_golden.txt` from the Python side.

## Diagnostics web page ("Auto Dog Diagnostics")

A second OpMode for tuning. It runs the camera, the detector, the tracker and the choice of
what to chase exactly as "Auto Dog Chase" does, but it never commands a motor: it does not
open the drive or the intake at all, so the robot can be pushed around the FIELD by hand.
Everything runs from INIT on.

Open `http://192.168.43.1:8570` in a browser on the robot's Wi-Fi (the Driver Station
telemetry shows the address; the port is `AutoDogTuning.webPort`). The page is one file
with nothing loaded from the internet. It shows:

- the camera image as the detector saw it, with every detected ball circled in its color;
- the field map with the robot, the tracks, the balls on the map, the aim and the four
  FLOWER zones that are never chased;
- how many detections the tracker rejected in the newest frame and why (`projection`,
  `field`, `ramp`, `robot`, `raised`);
- frame rate, detection time and latency;
- an input for every threshold of `AutoDogVision`. A change applies at once and lasts
  until the OpMode stops. Only these detector thresholds can be set from the web: nothing
  there drives the robot. To keep a value, put it into the defaults of `AutoDogVision`.

| Request | Answer |
|---|---|
| `GET /` | the page |
| `GET /frame.jpg` | the newest camera frame; header `X-Frame-N` is its number |
| `GET /state.json` | the newest tick (as in the test stream), the meta, the FLOWER zones, the detections of that frame, the thresholds |
| `GET /params.json` | every `AutoDogVision` threshold |
| `POST /set` | `name=value&name=value` as a form body or a query. An unknown name or a value that does not parse gives 400 and changes nothing. |

From the laptop (BioBuzzAutoDog, `python/`), a tuning session under the real lights:

```
python -m autodog.robotweb show              # the robot's thresholds next to the laptop's
python -m autodog.robotweb pull --frames 80  # save a run into runs/
python -m autodog.iterate label runs/<run>   # only if the robot and the balls stood still
python -m autodog.iterate tune --apply       # tune against every saved run
python -m autodog.robotweb push              # send autodog_tuned.json to the running OpMode
```

`AutoDogWeb.kt` has no FTC or Android classes. To try the page without a robot:
`AUTODOG_WEB_HOLD_S=120 ./gradlew :TeamCode:testDebugUnitTest --tests '*AutoDogWebTest*'`
serves it on `http://127.0.0.1:8570` with a drawn frame run through the real detector and
tracker.

## In autonomous

The auto dog can be one step of an autonomous routine, between Pedro paths. Nothing in this
section has run on a robot.

**The pieces**

| Piece | What it is |
|---|---|
| `commands/ChaseBallsCommand` | A NextFTC command: chase balls with the intake on until a limit is reached. It requires the follower and the intake, as `FollowPathCommand` does, so a path and a chase never both hold the drivetrain. |
| `commands/DriveToPoseCommand` | Follows a Pedro path that is built when the command starts, from wherever the robot is then to a given pose. `FollowPathCommand` takes a finished path, which is no use after a chase. |
| `autodog/AutoDogCamera`, `AutoDogPipeline` | The ball camera, and everything from a frame to the point to drive at. The two auto dog TeleOps and the main TeleOp run on the same two classes. |
| `autodog/PedroDogEyes` | Feeds the pipeline the follower's pose and lets only balls inside the chase area be the aim. |
| `autodog/HiveFrame.kt` | The HIVE frame's bars, "does a straight drive hit a bar", and the way around one (waypoints). The simulator takes its frame from here. |
| `autodog/ChasePlan.kt` | The limits and the decisions (`ChaseLimits`, `ChaseArea`, `ChaseSession`, `ChaseBudget`, `PickupCounter`, `PedroFrame`). No robot classes; tested on a laptop. |
| `autos/AutoDogTestAuto.kt` | "Auto Dog TEST: red preload, chase, park" and the blue one: the preload shot of the preload-park autos, a chase, then a new path to the close parking spot. A test routine, not a match routine. |

**How the drivetrain changes hands.** The chase does not follow a Pedro path: its aim moves
with every camera frame, and a path rebuilt every frame would make the follower start over
each time. The command puts the follower in its manual mode and gives it forward, left and
turn powers each loop (`Follower.manual`). The auto's own `follower.update()` writes them to
the motors, through the same drivetrain object that paths use. When the chase ends it puts the
follower in its idle mode (`Follower.stop`) and writes zero to the motors; the next
`follow(path)` starts from there.

**Adding a chase to a routine**

```kotlin
// INIT (in a GuardedAuto: override initializeExtras, and close the camera in releaseAuto)
val camera = AutoDogCamera(hardwareMap)

// START
val limits = AutoDogTuning.autoLimits(blue)                  // own half of the FIELD
val eyes = PedroDogEyes({ follower.pose() },
    AutoDogPipeline.fromTuning({ camera.processor.latest }), limits.area)
val chase = ChaseBallsCommand(follower, intake, eyes, limits, nanoTime)
startRoutine(SequentialGroup(
    FollowPathCommand(follower, pathToTheBalls, { !follower.isBusy }),
    chase,
    DriveToPoseCommand(follower, launchPose)))

// LOOP, as every auto here does
follower.update()
updateRoutine()
```

Call `camera.lock.update(now)` in the loop so that the camera's exposure and white balance
are held. Calling `eyes.look(now)` in the loop before the chase starts fills the ball map
early; it is safe to call more than once per loop.

**The limits** (`AutoDogTuning`, read when the chase starts; "Auto dog" on the telemetry says
which one ended the chase)

| Limit | Default | Field |
|---|---|---|
| The chase takes at most this long | 8 s | `autoChaseBudgetS` |
| Time of the 30 s kept for the drive to the parking spot (test autos) | 8 s | `autoParkReserveS` |
| It ends once this many balls were collected; 0 for no limit | 3 | `autoMaxBalls` |
| It ends when there was nothing to chase for this long | 4 s | `autoNoBallS` |
| Balls this close to the center line are not chased | 0.30 m | `autoCenterMarginM` |
| Balls this close to a wall are not chased | 0.15 m | `autoWallMarginM` |
| It ends when the robot's center is this far outside the area of the balls | 0.15 m | `autoRobotSlackM` |
| A ball this close to the robot's center counts as at the intake | 0.35 m | `autoPickupDistanceM` |
| Turn power while there is nothing to chase; 0 to stand still | 0.25 | `autoSearchTurn` |
| It ends (`STALLED`, "robot blocked") when it drives at a ball and the robot has not moved this far, or turned about 9 degrees, for `autoStallS`; 0 for never | 0.05 m, 1.5 s | `autoStallMoveM`, `autoStallS` |

The speed caps, the gains and the intake power are the chase's own (`maxForward` and the rest
of `AutoDogTuning`). The FLOWER zones and the checks for balls that are not on the floor apply
as in TeleOp.

**Blocked.** A chase or a drive that cannot get anywhere must not push for the rest of the period.
The chase ends when it commands power toward a ball and the robot has hardly moved for 1.5 s.
`DriveToPoseCommand` is done, with `blocked` set and the follower stopped, when it is following and
the robot has moved less than 1 in (and turned less than 5 degrees) for 2 s. It does not count when
the robot is within 3 in of the target (Pedro settling) or when the follower is no longer busy.

**The way to the parking spot.** The test autos drive to the parking spot with `pathAroundFrame`:
the same straight line as before when it keeps `robotHalfWidthM + frameMarginM` from the HIVE
frame's bars, otherwise lines through one or two waypoints at the bars' corners. It works for both
alliances, from anywhere on the own half, also from between the side frames. The frame is measured
from the middle of 141.5 in, as the autos mirror it.

**The area.** `ChaseArea.ownHalf` takes red's half to be the low-x half of Pedro's FIELD and
blue's the high-x half, because the team's autos start and park red at x = 58.5 in and 11.3 in
of 141.5 and blue at 141.5 minus that. A ball outside the area is never the aim. If the robot
itself gets outside it, the chase ends.

**Counting collected balls.** The intake and the hopper report nothing. A ball counts as
collected when it was within `autoPickupDistanceM` of the robot and is then gone from the ball
map. A ball knocked away at the intake counts too, and one swept up from the side may not.
Treat the count as an estimate; the time budget is the limit to rely on.

**Frames.** The autos give Pedro its poses in inches from a FIELD corner. The tracker's frame
is meters from a FIELD corner, so `PedroFrame` only changes the unit. The auto dog TeleOps are
different: they set the Pinpoint to the team's center-origin frame and shift by half a FIELD.
The autos mirror blue about 141.5 in and the tracker takes the FIELD as 144 in wide, so the
test autos build the pipeline with 141.5 in (`fromTuning(..., fieldSize)`): the FLOWER zones and
the HIVE frame's bars then stand where the auto's own frame puts the middle. The TeleOps keep 144 in,
where they are up to 3 cm off; the FLOWER zones are 25 cm in radius.

**Not tested, and to check on the robot in this order**

1. With the wheels off the floor, that `Follower.manual` turns the wheels the way the chase
   means: forward is forward, positive strafe is to the left, positive turn is counterclockwise.
   The signs are from the wheel math of Pedro 3.0.1; nothing has confirmed them on this robot.
2. That the robot's heading and position in an auto match the camera's view of the FIELD: a
   ball placed at a measured spot should show at that spot ("Auto dog" on the telemetry).
3. That the low-x half really is red's half on the FIELD, by reading the pose with the robot
   on each side.
4. The hand-over itself: that the robot stops at the end of the chase and that the parking
   path then starts and ends as it does in the preload-park autos.
5. The timing: the loop rate with the camera running next to the shooter's control loop, and
   whether 8 s of reserve is enough to park from the far end of the area.
6. That the camera lock, which only starts after START in an auto, settles on a usable picture
   while the robot is shooting.

## Test stream to a laptop

While "Auto Dog Chase" runs (init included), it listens on TCP port `AutoDogTuning.streamPort`
(8569). With a laptop on the robot's Wi-Fi, in BioBuzzAutoDog `python/`:

```
python autodog_run.py watch              # shows the camera and the 2D field map, records runs/<time>-robot
python -m autodog.review runs            # where the aim jumps, where the robot does not close on a ball
python -m autodog.iterate tune           # color thresholds, tested against every saved recording
```

Every tick is sent (pose, detections, tracks, balls on the map, aim, drive command), and
`streamFps` (4) camera frames per second as JPEG. Sending never blocks the loop: messages
are dropped when the Wi-Fi cannot keep up ("dropped" on the "Test stream" telemetry line).
Set `streamEnabled` to false to turn it off. The format is in `AutoDogStream.kt` and must
match `python/autodog/debugstream.py`.

Telemetry goes to the Driver Station, to Panels at `http://192.168.43.1:8001`, and to logcat
(`adb connect 192.168.43.1:5555; adb logcat -s AutoDog`).

## Before trusting it

None of this has run on the robot yet. The tests check the math and the detector on drawn
frames, not the real camera.

- **Mount.** Range comes from the camera's height and pitch, so a few degrees of pitch
  error moves a far ball a long way. Check it by placing a ball at a measured spot and
  comparing the "Target" telemetry with the tape measure.
- **Camera lock.** A webcam picks its exposure and white balance from what is in view, so the
  same ball changes color as the robot turns. Both auto dog OpModes hold the exposure, gain
  and white balance that the camera chose about 1.5 s after its stream starts (`camLock`,
  `camSettleS` in `AutoDogTuning`; telemetry line "Camera lock"). Point the robot at the FIELD
  while it is in init. To use the same picture at every match, read the three values from the
  telemetry once under the venue's lights and enter them as `camExposureMs`, `camGain` and
  `camWhiteBalanceK`. A control the camera does not have is reported as "not lockable".
- **Color thresholds.** The values in `AutoDogVision` come from recordings of real balls
  with this camera in indoor evening light (2026-12-02) and daylight (2026-12-17), plugged
  into a laptop. Yellow has a second range (`yellowSatHMin`, `yellowSatSMin`) for daylight,
  where POLLEN reads more orange and much more saturated. Under other lights, record a run
  with the test stream and run `autodog.iterate` on it. The
  `PeakVMin` values require a blob to have a bright side, which drops wood, floor tiles
  and dark cloth of a ball's hue.
- **Small balls.** The lens is wide, so a POLLEN 3 m away is only about 9 px across.
  `AutoDogVision.minAreaPx` (40) sets the smallest blob accepted. Raise it if specks get
  through; lower range is the cost.
- **Frame rate.** Detection runs on the full 1280x720 image. Telemetry shows "detect N ms"
  and the camera fps. If the Control Hub is too slow, set `AutoDogVision.shrink` to 2: it
  is faster but halves the range.
- **Latency.** Frames are stamped by the camera driver and the pose is looked up at that
  time. If balls smear sideways while the robot turns, raise `captureLatencyS`.
- **Intrinsics.** Recalibrate if the camera or lens differs from the one that was
  calibrated, or if a resolution with another aspect ratio is used.
- **Ramps.** `TrackerConfig.rampPolygons` is empty. Anything not on the flat floor is
  projected to the wrong place, so measure the field's keep-out areas and add them.

## Laptop tracker (debugging only)

"Auto Dog Chase (laptop tracker)" is the earlier setup: the Python tracker runs on a laptop
on the robot's Wi-Fi, reads the Limelight's video stream (`http://192.168.43.1:5800`) and
sends targets back over UDP (laptop 47800, robot 47801). It is useful for the Python
tracker's top-down debug view and run logs, and it is not legal at events.

```
python autodog_run.py robot --rc 192.168.43.1 --source limelight \
    --height <lens height m> --pitch <deg down> --cam-x <m ahead of center> --show --log runs/
```

`AutoDogLink.kt` must match `python/autodog/link.py` byte for byte.

## In the main TeleOp

`BioBuzz NextFTC Kotlin TeleOp` (`teleop/BioBuzzTeleOp.kt`) runs the same chase through
`teleop/vision/TeleOpAutoDog.kt` in both Sideswipe automatic mode and chassis-aim mode.
Without a ball camera, holding G2 A shows a status message and leaves the driver in control.

- **Hold gamepad 2 A** to chase the selected ball with the intake on. With nothing to chase the robot stops.
- **A ball that does not go in.** When the same ball stays within `autoPickupDistanceM` for `pushStopS` (2 s),
  the robot is probably full: the chase stops, with the intake off, and telemetry says so. Letting go of A,
  a stick input or a shot starts afresh. `pushStopS = 0` turns this off. On Sideswipe the storage beams also stop the chase as soon as they report full.
- Losing Pinpoint stops both drive and chase intake. Once odometry returns, the tracker waits for new camera detections before resuming.
- A gamepad 1 stick input outside the deadband or a shot takes control back immediately. G1 right bumper requests a shot in both modes. G1 Y requests a manual shot in chassis-aim mode.
- G1 A still stops the intake, and any manual or feeding intake request wins over the chase.
- Point the robot at the field during init: the camera locks its exposure from that view.
- The TeleOp's pose starts at zero; it is placed on the field at `AutoDogTuning.startXInches`,
  `startYInches` and `startHeadingDeg`, like the standalone chase.
- The laptop test stream and the chase-mode d-pad are only in the standalone Auto Dog OpModes.
