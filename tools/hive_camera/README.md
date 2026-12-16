# Camera-only HIVE localization prototype

Run from the repository root:

```sh
python3 tools/hive_camera/localize.py
```

Requires Python 3, NumPy, SciPy and websocket-client (already available on the development computer).
For another computer, use a virtual environment:

```sh
python3 -m venv tools/hive_camera/.venv
tools/hive_camera/.venv/bin/pip install -r tools/hive_camera/requirements.txt
tools/hive_camera/.venv/bin/python tools/hive_camera/localize.py
```

This program receives the directly attached Limelight's native results over its
full-frame-rate WebSocket stream (`:5806`). HTTP is available with
`--transport http`. It does not
upload scripts, change camera settings, or communicate with a robot. Leave a
native Fiducial Markers pipeline active: 36h11, 82.55 mm markers, Full 3D enabled,
IDs 30–45. Native static-map botpose is deliberately ignored.

## Orientation and observability

Default: optical axis straight up (`--pitch 90 --roll 0`). Camera height and X/Y
are estimated, not configured. `--pitch` is optical elevation above the horizon;
`--roll` rotates about the optical axis. Both are fixed constraints, not initial
guesses. Field yaw is estimated. At exactly vertical, roll and field yaw describe
the same rotational freedom; the full output matrix remains the useful result.
For a different known tilt:

```sh
python3 tools/hive_camera/localize.py --pitch 65 --roll 10
```

With no gravity reference, a freely oriented camera viewing only the moving HIVE
tags cannot in general separate camera tilt from HIVE rotation. The nominal model
puts both pivots on the same X axis. Rotating the camera pose and both HIVE angles
about that axis preserves their relative observations. More tags do not remove
this shared rotational ambiguity. Hive stop limits can bound it but do not supply
a general unique solution, especially during a tip.

Free orientation therefore requires a known angle of a **visible** HIVE:

```sh
python3 tools/hive_camera/localize.py --free-orientation --known-red-deg 0
```

That example is valid ONLY if red is physically at its nominal CAD pose. These
angles are deltas from the repository's CAD reference, not absolute CELL tilt.
Do not leave an anchor fixed while that HIVE tips. A calibrated gravity vector
would remove the need for a known hive angle; automatic IMU use is not implemented
because the connected device returned `finalimu: []` and an all-zero quaternion.
An all-zero quaternion is not an orientation measurement.

## Output and capture

Each JSON line reports camera optical-center position in meters, rotation matrix
mapping optical coordinates into field coordinates, visible hive CAD-relative
angles, lower cell side, tag IDs, and fit error. Optical axes: +X image right,
+Y image down, +Z out through the lens. Field axes: +X toward blue, +Y away from
audience, +Z up; origin field center. No robot transform is applied.

Tip labels compare the modeled average heights of the two cell sticker clusters;
within 3 cm of equal height the label is `transition/uncertain`. Unobserved hives
are omitted. Fit error is RMS of combined positional and orientation residual
components (orientation scaled by 0.5 m/rad), NOT a statistical position accuracy.
Frames with excessive residual, rank-deficient fits, or missing poses yield no
pose. A frozen timestamp is rejected after 250 ms; the first received frame cannot
be certified fresh without a synchronized camera clock. Network failures emit an
unavailable result instead of retaining a prior pose. There is no artificial rate limit. Each unique frame is solved once; WebSocket
streaming avoids repeatedly polling the same JSON frame. Nominal transforms are
precomputed per frame, residuals are vectorized, and measured orientations seed
a single nonlinear refinement. `--stats` reports unique frame frequency excluding
connection startup, mean solve time, and successful pose count. `--frames N`
stops after N unique frames. HTTP fallback reuses a persistent connection.

```sh
python3 tools/hive_camera/localize.py --once
python3 tools/hive_camera/localize.py --record /tmp/hive-frames.jsonl
python3 tools/hive_camera/localize.py --replay /tmp/hive-frames.jsonl
python3 -m unittest discover -s tools/hive_camera
```

## SnapScript and future port

SnapScript supports OpenCV/NumPy and bundled AprilTag detection, so an on-camera
implementation is possible in principle. The documented callback receives an
image and caller-provided `llrobot` values, rather than the native Fiducial
pipeline's already-computed tag poses. An on-camera implementation would need
its own detector, calibrated intrinsics/distortion, PnP, and NumPy optimizer
instead of this desktop SciPy implementation. Polling the camera's own results
from a Python pipeline is not a reliable substitute for same-frame detections.
This prototype preserves the native detector and makes the geometry independently
inspectable and replayable before that port.

## Validation limits

The field geometry is copied from `HiveFieldModel` in `HivePoseSolver.kt`. The
desktop model now uses sticker-to-target axes `diag(-1,+1,-1)`: the previous
`diag(-1,-1,+1)` produced a 180-degree disagreement with native Limelight poses.
A recorded native-pose fixture tests this correction. The Kotlin model has not
been changed. Live native detections now produce fits, but measured ground-truth
position accuracy has not been established. CAD origins, tag ordering, camera
calibration, and the configured tilt still need physical validation. A fitted
height more than 2 cm below the tile surface emits a warning rather than being
silently clamped. This was observed during testing, so absolute height in
particular must not yet be treated as calibrated.
Before relying on it, measure camera positions and orientations, test both hive
stops, verify side labels visually, and compare pose across different tag IDs.
No smoothing, PnP ambiguity handling, or robust whole-tag outlier removal is
implemented. Wrong configured tilt can produce a biased solution even with a
small residual. This is experimental and has not been integrated into robot code.

References:
- FIRST manual §9.9: https://ftc-resources.firstinspires.org/ftc/game/cm-html/BIOBUZZ%20Competition%20Manual%20-%20TU05.htm
- FIRST field assembly §6: https://ftc-resources.firstinspires.org/ftc/field/initialfieldguide
- Limelight SnapScript: https://docs.limelightvision.io/docs/docs-limelight/pipeline-python/snapscript-pipelines
- Limelight JSON: https://docs.limelightvision.io/docs/docs-limelight/apis/json-results-specification


## Camera settings corrected during live debugging

Pipeline 0 originally had 3D solving disabled (`fiducial_skip3d: 1`) and an
incorrect 165.1 mm tag size. Tags appeared in the dashboard but had empty pose
arrays. Pipeline 0 was updated and saved with:

- `fiducial_skip3d: 0`
- `fiducial_size: 82.55`
- `fiducial_resdiv: 2` for faster detection at the existing camera resolution

The original pipeline is saved in `camera-backups/pipeline-0-before.json`.
The reader does not make these changes itself. Other settings were preserved.

```sh
python3 tools/hive_camera/localize.py --frames 100 --stats
```

Streaming API reference:
https://docs.limelightvision.io/docs/docs-limelight/apis/websocket-api

## Live terminal display

Running normally in a terminal shows an in-place dashboard with camera position
in meters and inches, camera orientation vectors, hive directions and CAD-relative
angles, tag IDs, fit residual, FPS, solve time, and any warning. Press Ctrl+C to
stop. The cursor is restored when the program exits.

Use `--json` for the original JSON-line output. Redirected/piped output defaults
to JSON automatically; `--pretty` forces the terminal dashboard. `--record`
continues to save raw JSON frames independently of the display format.

## Local browser dashboard

From the repository root, start the read-only browser dashboard:

```sh
python3 tools/hive_camera/dashboard.py
```

Open [http://127.0.0.1:8000](http://127.0.0.1:8000). The camera hostname
defaults to `limelight.local`; enter a hostname or IP address in the dashboard's
Camera hostname or IP field to connect to another address. The local HTTP server
binds only to `127.0.0.1`, so it is available on this computer and is not exposed
on the network.

The dashboard receives camera results from the read-only WebSocket stream on
port 5806. It does not upload scripts, switch pipelines, or change camera
settings. It shows the reported active pipeline index. Pipeline 9 is the
upright-camera HIVE test profile; pipeline 8 remains the saved robot profile.

The page distinguishes `tracking`, `no usable pose`, `stale`, and connection
failure states. Invalid or stale results clear the camera marker and HIVE angles
instead of displaying zero angles as measurements. The frame-age indicator
marks data stale when no new frame arrives for 250 ms.

## On-camera version

See [SNAPSCRIPT.md](SNAPSCRIPT.md) for the standalone `hive_snapscript.py`,
future Hub gyro inputs, clock synchronization, capture-time estimates and the
`snapscript_monitor.py` display-only client. The SnapScript is installed in camera
pipeline 9; the native pipeline 0 remains available for the original desktop solver.
