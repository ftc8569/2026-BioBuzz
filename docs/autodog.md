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
`teleop/vision/TeleOpAutoDog.kt` when the `globalShutter` webcam is in the robot configuration.
Without that camera the TeleOp behaves exactly as before.

- **Hold gamepad 2 A** to chase the selected ball with the intake on. With nothing to chase the robot stops.
- Any gamepad 1 stick input, or a shot (G1 Y / right bumper), takes control back immediately.
- G1 A still stops the intake, and any manual or feeding intake request wins over the chase.
- Point the robot at the field during init: the camera locks its exposure from that view.
- The TeleOp's pose starts at zero; it is placed on the field at `AutoDogTuning.startXInches`,
  `startYInches` and `startHeadingDeg`, like the standalone chase.
- The laptop test stream and the chase-mode d-pad are only in the standalone Auto Dog OpModes.
