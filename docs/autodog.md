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

- A webcam named **`globalShutter`** on the Control Hub (a USB 3 port if one is free).
- `pinpoint`, the drive motors and `intake1` / `intake2`, as in the other OpModes.

The camera runs at 1280x720 MJPEG. The built-in intrinsics (`CameraIntrinsics.GLOBAL_SHUTTER_720P`)
come from the chessboard calibration in BioBuzzAutoDog, about 117 degrees wide.

## Controls (gamepad 1)

| Input | Action |
| --- | --- |
| Hold A | Chase the target with the intake on. With no target the robot stops. Releasing A is the dead-man switch. |
| Hold A + B | Same, but spin slowly while there is no target |
| Sticks, A released | Normal manual drive |

The robot also stops if no camera frame has arrived for 250 ms (`maxTargetAgeS`).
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
- **Piles.** Touching balls merge into one blob that is not round. For `AutoDogVision.clumpColors`
  ("Y") the detector keeps such a blob as one detection at its center.

`Targeting.kt` is a port of `python/autodog/targeting.py`. `TargetingGoldenTest` replays
`src/test/resources/autodog/targeting_golden.txt` from the Python side.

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
