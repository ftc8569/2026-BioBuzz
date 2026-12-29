# Limelight HIVE Dashboard Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a local dashboard that renders the Limelight's on-camera field pose and visible HIVE tip angles.

**Architecture:** Keep localization on the Limelight's existing SnapScript. A local Python process reads the result WebSocket, decodes the eight-value protocol, and publishes state to a loopback-only browser UI over server-sent events. The page renders the camera pose and HIVE profiles as SVG; it never sends commands to the camera.

**Tech Stack:** Python 3 standard library, existing `websocket-client`, existing SnapScript NumPy/OpenCV model, browser HTML/CSS/JavaScript/SVG, and `unittest`.

## Global Constraints

- Consume the existing eight-value HIVE SnapScript result protocol. Do not add a host-side localization fallback.
- Run the dashboard locally on the development computer. Bind its web server to loopback; do not expose it on the network.
- The running dashboard connects read-only to the Limelight results stream and never writes Python inputs.
- For the requested setup only, copy pipeline 8's settings to pipeline 9, set the SnapScript project name to `hive_snapscript_upward`, upload the upward-facing test source to pipeline 9, and select pipeline 9. Leave pipeline 8 unchanged.
- Resolve `limelight.local` by default, retry after disconnect, and allow a manual hostname/IP override. Do not scan unrelated network devices.
- Preserve `camera-config/current/snapscript.py`, which represents the existing robot camera configuration. Make the local development SnapScript source an upward-facing standalone test profile and configure only Limelight pipeline 9 with it.
- Do not install, deploy, launch, or execute code on the robot.
- Clear the live pose after 250 ms without a new frame; never interpret invalid or absent HIVE outputs as zero-degree measurements.
- Do not add dependencies.

---

## File map

- `tools/hive_camera/hive_snapscript.py` — standalone SnapScript source for the upward-facing test profile; retain the ability to model the documented robot mount in tests and host decoding.
- `tools/hive_camera/camera-config/current/snapscript.py` — existing robot snapshot; must remain unchanged.
- `tools/hive_camera/snap_result.py` — new pure decoder shared by the monitor and dashboard; maps protocol flags, pose, and HIVE angles.
- `tools/hive_camera/snapscript_monitor.py` — retain its current clock-sync behavior and robot-mount orientation while delegating common result decoding.
- `tools/hive_camera/dashboard.py` — local HTTP/SSE server, read-only Limelight WebSocket worker, bounded reconnect behavior, current-state publication, and host override.
- `tools/hive_camera/dashboard.html` — self-contained browser UI with field and HIVE profile SVGs; no CDN or external assets.
- `tools/hive_camera/test_snapscript.py` — pin upward test-profile orientation and preserve tested tilted-camera support.
- `tools/hive_camera/test_monitor.py` — retain existing monitor behavior and test its robot-mount decode path.
- `tools/hive_camera/test_snap_result.py` — new protocol-decoder tests for flags, absent output, and camera heading.
- `tools/hive_camera/test_dashboard.py` — new tests for stream state, reconnect, stale-frame clearing, and local HTTP/SSE responses.
- `tools/hive_camera/README.md` — dashboard launch, connection, and local validation instructions.
- `tools/hive_camera/SNAPSCRIPT.md` — distinguish the upward test source from the saved robot snapshot and document the pipeline-9 test setup and pipeline-8 restore.
- Limelight pipeline 9 — one-time test configuration copied from pipeline 8, with a unique SnapScript project name and the upward-facing source; pipeline 8 remains unchanged.

## Task 1: Add the upward test profile without changing robot behavior

**Files:**
- Modify: `tools/hive_camera/hive_snapscript.py`
- Modify: `tools/hive_camera/snapscript_monitor.py`
- Modify: `tools/hive_camera/test_snapscript.py`
- Modify: `tools/hive_camera/test_monitor.py`
- Test: `tools/hive_camera/test_snapscript.py`
- Leave unchanged: `tools/hive_camera/camera-config/current/snapscript.py`

**Interfaces:**
- `UP_CAMERA` becomes the fixed upward-facing test mount used by the local SnapScript solver.
- `ROBOT_CAMERA` preserves the old 40-degrees-from-vertical, 180-degree-roll transform for host monitor display of the existing robot snapshot.

- [ ] **Step 1: Add profile tests before changing defaults**

Add these methods to `SnapTests`:

```python
    def test_upward_profile_points_optical_axis_at_field_up(self):
        np.testing.assert_allclose(snap.UP_CAMERA, camera_rotation(0, 90, 0), atol=1e-12)

    def test_robot_profile_preserves_documented_mount(self):
        np.testing.assert_allclose(snap.ROBOT_CAMERA, camera_rotation(0, 50, 180), atol=1e-12)
```

In `test_monitor.py`, add imports for `math`, `numpy as np`, `ROBOT_CAMERA`, and `rz`, then add:

```python
    def test_valid_pose_uses_robot_mount_for_heading(self):
        packet = {'pID': 8, 'PythonOut': [1, 0.1, 0.2, 0.3, 0, 0, 0, 200]}
        result = monitor.decode_output(packet, ClockAlignment(), 210)
        expected = rz(-math.atan2(ROBOT_CAMERA[1, 0], ROBOT_CAMERA[0, 0])) @ ROBOT_CAMERA
        np.testing.assert_allclose(result['rotation_camera_to_field'], expected, atol=1e-12)
```

- [ ] **Step 2: Run the new profile test and confirm it fails**

Run from the repository root:

```sh
cd tools/hive_camera && python3 -m unittest test_snapscript.SnapTests.test_robot_profile_preserves_documented_mount
```

Expected: FAIL because `ROBOT_CAMERA` is not defined yet.

- [ ] **Step 3: Define explicit mount transforms**

Replace the fixed inline construction of `UP_CAMERA` with a reusable helper and explicit profiles:

```python
def camera_mount(tilt_from_vertical_deg, roll_deg):
    return (ry(-math.radians(90.0 - tilt_from_vertical_deg))
            @ LEVEL_CAMERA
            @ rz(math.radians(roll_deg)))

CAMERA_TILT_FROM_VERTICAL_DEG = 0.0
CAMERA_ROLL_DEG = 0.0
UP_CAMERA = camera_mount(CAMERA_TILT_FROM_VERTICAL_DEG, CAMERA_ROLL_DEG)
ROBOT_CAMERA = camera_mount(40.0, 180.0)
CAMERA_TO_ROBOT = UP_CAMERA.copy()
```

Update `snapscript_monitor.py` to import and use `ROBOT_CAMERA` when reconstructing the robot-profile camera rotation. Do not change its clock probes, input writes, CLI defaults, or exit cleanup.

- [ ] **Step 4: Make existing tilted-camera fixtures explicit**

The wide-view fixtures describe a 40-degree physical mount. Wrap the relevant `snap.solve(observations)` calls in `test_configured_40_degree_upside_down_mount`, `test_actual_wide_view_camera_frame_recovers_pose`, and `test_direct_limelight_bundled_detector_wide_view` with:

```python
with patch.object(snap, 'UP_CAMERA', snap.ROBOT_CAMERA):
    result = snap.solve(observations)
```

Keep the synthetic upward and arbitrary-orientation tests unchanged. This prevents the new bench default from silently changing the meaning of robot-mount regression fixtures.

- [ ] **Step 5: Run camera model tests**

Run:

```sh
python3 -m unittest discover -s tools/hive_camera
```

Expected: all current camera-tool tests pass, including the new upward-profile and preserved robot-profile assertions.

- [ ] **Step 6: Commit only the profile files**

```sh
git add tools/hive_camera/hive_snapscript.py tools/hive_camera/snapscript_monitor.py tools/hive_camera/test_snapscript.py tools/hive_camera/test_monitor.py
git commit -m "Add upward Limelight test profile"
```

## Task 2: Extract shared SnapScript result decoding

**Files:**
- Create: `tools/hive_camera/snap_result.py`
- Create: `tools/hive_camera/test_snap_result.py`
- Modify: `tools/hive_camera/snapscript_monitor.py`
- Test: `tools/hive_camera/test_monitor.py`

**Interfaces:**
- `decode_snap_result(packet, camera_mount=UP_CAMERA) -> dict` returns a normalized status and, only for a valid pose, camera XYZ, camera-to-field rotation, visible HIVE CAD-relative angles, tip classifications, pipeline index, frame timestamp, and solve time.
- `snapscript_monitor.decode_output(packet, clock, now_robot_ms)` continues to return its current clock fields and uses `ROBOT_CAMERA` when it asks the shared decoder for a camera heading.

- [ ] **Step 1: Write decoder tests for invalid and valid packets**

Create `test_snap_result.py` with focused cases:

```python
import math
import unittest
import numpy as np
from hive_snapscript import UP_CAMERA, rz
from snap_result import decode_snap_result

class SnapResultTests(unittest.TestCase):
    def test_flags_zero_never_becomes_a_zero_angle_pose(self):
        result = decode_snap_result({
            'Results': {
                'pID': 8, 'ta': 1.15, 'tl': 90,
                'PythonOut': [0, 0, 0, 0, 0, 0, 0, 100],
            }
        })
        self.assertEqual(result['status'], 'no usable pose')
        self.assertNotIn('position_m', result)
        self.assertNotIn('hive_delta_deg', result)

    def test_visible_hives_keep_their_angles_and_pipeline(self):
        result = decode_snap_result({
            'Results': {
                'pID': 9, 'ts': 123, 'tl': 12,
                'PythonOut': [7, 0.1, -0.2, 0.8, 15, 23, -31, 100],
            }
        })
        self.assertEqual(result['status'], 'tracking')
        self.assertEqual(result['pipeline_index'], 9)
        self.assertEqual(result['hive_delta_deg'], {'red': 23.0, 'blue': -31.0})
        self.assertEqual(result['frame_timestamp'], 123)
        self.assertEqual(result['solve_ms'], 12)

    def test_missing_hive_visibility_bit_does_not_create_angle(self):
        result = decode_snap_result({
            'PythonOut': [3, 0.1, -0.2, 0.8, 15, 23, 0, 100],
        })
        self.assertEqual(result['hive_delta_deg'], {'red': 23.0})
        self.assertNotIn('blue', result['hive_delta_deg'])

    def test_ninety_degree_image_yaw_rotates_field_heading(self):
        def packet(yaw):
            return {'PythonOut': [1, 0.1, -0.2, 0.8, yaw, 0, 0, 100]}

        zero = decode_snap_result(packet(0))
        quarter_turn = decode_snap_result(packet(90))
        np.testing.assert_allclose(
            quarter_turn['rotation_camera_to_field'],
            rz(math.pi / 2) @ zero['rotation_camera_to_field'],
            atol=1e-12,
        )

if __name__ == '__main__':
    unittest.main()
```

- [ ] **Step 2: Run decoder tests and confirm they fail**

Run:

```sh
cd tools/hive_camera && python3 -m unittest test_snap_result
```

Expected: import failure because `snap_result.py` does not exist yet.

- [ ] **Step 3: Implement the pure protocol decoder**

Implement `decode_snap_result(packet, camera_mount=UP_CAMERA)` in `snap_result.py`. Validate an eight-element finite `PythonOut`; preserve the pipeline ID on every status. Treat negative flags as clock synchronization, bit 0 clear as no usable pose, bit 1 as red visibility, bit 2 as blue visibility, and bit 3 as gyro-used. Only attach angles for visible flags. For a non-gyro pose, compute camera-to-field rotation as:

```python
angle = math.radians(output[4])
rotation = rz(angle - math.atan2(camera_mount[1, 0], camera_mount[0, 0])) @ camera_mount
```

Reuse `tag_pose` and the existing 3 cm cell-height comparison for the side-down label. Do not import `localize.py` or call its solver.

- [ ] **Step 4: Delegate monitor decoding to the helper**

Keep `decode_output` in `snapscript_monitor.py` as the clock-aware adapter. It should call `decode_snap_result(packet, ROBOT_CAMERA)`, return non-tracking statuses unchanged, and add its existing capture-time, uncertainty, and warning fields only for a valid pose. This preserves the monitor's existing clock protocol.

- [ ] **Step 5: Run focused and full camera tests**

Run:

```sh
cd tools/hive_camera && python3 -m unittest test_snap_result test_monitor
cd ../.. && python3 -m unittest discover -s tools/hive_camera
```

Expected: both commands pass; existing monitor behavior still reports geometry rejection for the live invalid-pose shape.

- [ ] **Step 6: Commit decoder changes only**

```sh
git add tools/hive_camera/snap_result.py tools/hive_camera/test_snap_result.py tools/hive_camera/snapscript_monitor.py tools/hive_camera/test_monitor.py
git commit -m "Share Limelight SnapScript result decoding"
```

## Task 3: Configure the upward-facing Limelight test pipeline

**Files:**
- Use: `tools/hive_camera/hive_snapscript.py` from Task 1
- Leave unchanged: `tools/hive_camera/camera-config/current/snapscript.py`
- Save temporary backups outside the repository: `/tmp/biobuzz-limelight-p8.vpr`, `/tmp/biobuzz-limelight-p8.py`, `/tmp/biobuzz-limelight-p9.vpr`, and `/tmp/biobuzz-limelight-p9.py`

**Interfaces:**
- Use the Limelight web UI control channel on port 5805 with its `soap`, `xmpp` WebSocket subprotocols.
- Use its existing `request_current_pipeline_for_download`, `request_current_python_script_for_download`, `upload_vpr`, `upload_python`, and `set_pipeline_index` WebSocket operations.
- Pipeline 8 is the source profile; pipeline 9 is the only destination.

- [ ] **Step 1: Back up both source slots before writing**

Read the current pipeline-8 profile and SnapScript without changing pipeline selection. Save them to the two p8 temporary paths and record their SHA-256 hashes. Then select pipeline 9, read its current profile and script to the p9 temporary paths, and return to pipeline 8. This protects both profiles if an upload fails.

- [ ] **Step 2: Duplicate pipeline 8's profile into pipeline 9**

Clone the downloaded p8 JSON profile, preserving its imaging and pipeline settings. Change only `desc` to `Hive_Upright_Test` and `python_snapscript_name` to `hive_snapscript_upward`. Select pipeline 9, serialize the JSON as a `.vpr`, and upload it with the UI control message `upload_vpr <source-length>*#<source>` on port 5805. Require ASCII profile text so character length equals byte length.

- [ ] **Step 3: Upload the upward-facing SnapScript only to pipeline 9**

While pipeline 9 is selected, send the contents of `hive_snapscript.py` using the UI's `upload_python` control message. The UI message framing is `upload_python <source-length>*#<source>`; require ASCII source so the JavaScript character count and transmitted byte count agree. Do not upload the script while pipeline 8 is selected.

- [ ] **Step 4: Select and verify pipeline 9**

Select pipeline 9 and verify that the result API reports `pID` 9, `pipe_python`, and eight Python output values. Request the current Python source and compare it with the local upward profile. If configuration or source verification fails, switch back to pipeline 8 and report the failure; do not make a repair by writing to pipeline 8.

- [ ] **Step 5: Prove pipeline 8 remained unchanged**

Temporarily select pipeline 8, download its profile and source, and compare both with the backups from Step 1. Then reselect pipeline 9 and verify it is active. If either p8 comparison differs, restore p8 from its backup before leaving pipeline 9 active.

- [ ] **Step 6: Check live pose and tip flags**

Read fresh result frames from the active pipeline-9 WebSocket without sending Python inputs. Require bit 0 for a valid pose and at least one of bits 1 or 2 for a visible HIVE before claiming that tip output works. If the current scene does not produce those bits, preserve the invalid-pose state and proceed with the dashboard; report that live HIVE detection remains unverified.

- [ ] **Step 7: Remove only the temporary profile backups**

After confirming pipeline 8 is unchanged and pipeline 9 is active, remove the four named `/tmp/biobuzz-limelight-p*.vpr` and `.py` backups. Do not remove any other files.

## Task 4: Add read-only camera feed and loopback web server

**Files:**
- Create: `tools/hive_camera/dashboard.py`
- Create: `tools/hive_camera/test_dashboard.py`
- Test: `tools/hive_camera/test_dashboard.py`

**Interfaces:**
- `DashboardFeed.publish(state)` atomically replaces the current JSON-ready state and increments a revision.
- `DashboardFeed.snapshot()` returns the latest state and revision.
- `DashboardService(camera_host='limelight.local', connector=websocket.create_connection)` owns the camera reader, host override, and loopback HTTP server.
- `GET /events` streams `DashboardService` snapshots as server-sent events. `POST /camera-host` updates only the local reader's hostname/IP; it must never issue an HTTP request to the Limelight.

- [ ] **Step 1: Write tests for invalid packet status and local host validation**

Test that the live invalid packet shape becomes `no usable pose`, and that a valid HIVE packet remains `tracking`. Test that blank host input is rejected and a normal IP/hostname is accepted. Use only a local fake feed; do not connect to the Limelight in unit tests.

- [ ] **Step 2: Run the focused tests and confirm they fail**

Run:

```sh
cd tools/hive_camera && python3 -m unittest test_dashboard
```

Expected: import failure because `dashboard.py` does not exist yet.

- [ ] **Step 3: Implement feed state and freshness**

Use a lock-protected latest-state value and monotonic receive time. Accept only unique Limelight frame timestamps (`Results.ts`, falling back to `PythonOut[7]`); ignore repeated timestamps entirely, even if a duplicate packet decodes to a different status or pose. Repeated timestamps do not replace state or refresh frame age. If no unique frame arrives for 250 ms, publish `stale` and remove `position_m`, `rotation_camera_to_field`, and HIVE angles. Invalid output also clears pose fields immediately.

- [ ] **Step 4: Implement read-only camera reconnect**

The worker connects with `websocket.create_connection('ws://' + host + ':5806', timeout=3, http_no_proxy=['*'])`, decodes each JSON packet with `decode_snap_result(packet, UP_CAMERA)`, and publishes connection/pipeline state. Set the receive timeout to 100 ms; treat `WebSocketTimeoutException` as a watchdog tick, not a disconnect, and publish `stale` after 250 ms without a unique frame. On other network, JSON, or WebSocket failures, publish `unreachable`, close the stream, and retry with a bounded delay. Inject the connector so tests can use a fake stream. Do not call port 5807 or send any camera input.

- [ ] **Step 5: Implement loopback HTTP and SSE endpoints**

Serve `dashboard.html` and `/events` from `ThreadingHTTPServer(('127.0.0.1', port), ...)`. Publish state changes as JSON SSE messages. Implement `POST /camera-host` to validate and update the local camera host and trigger reconnect. Reject other methods/paths and never bind to `0.0.0.0`.

- [ ] **Step 6: Test worker states and HTTP contract**

Use fake WebSocket streams to verify fresh state, stream failure/reconnect, stale-frame clearing, and host override. Verify that HTTP binds to loopback and that `/events` serializes JSON. Run:

```sh
cd tools/hive_camera && python3 -m unittest test_dashboard
```

Expected: all dashboard service tests pass without network access.

- [ ] **Step 7: Commit backend changes only**

```sh
git add tools/hive_camera/dashboard.py tools/hive_camera/test_dashboard.py
git commit -m "Add local Limelight dashboard feed"
```

## Task 5: Render the field and HIVE angles

**Files:**
- Create: `tools/hive_camera/dashboard.html`
- Modify: `tools/hive_camera/dashboard.py`
- Test: `tools/hive_camera/test_dashboard.py`

**Interfaces:**
- The page consumes `GET /events` through browser `EventSource`.
- Each state object uses `status`, `reason`, `pipeline_index`, `frame_timestamp`, `position_m`, `rotation_camera_to_field`, `hive_delta_deg`, `tip`, and `solve_ms`.
- The host override form sends a JSON body containing `host` to `POST /camera-host`.

- [ ] **Step 1: Add page-response tests**

Test that `/` serves the dashboard HTML and that the document contains the event endpoint and the named SVG regions (`field-map`, `red-hive`, `blue-hive`). Keep the test local and independent of a browser.

- [ ] **Step 2: Implement the self-contained page**

Create a static HTML file with inline CSS and JavaScript. Use an SVG top-down field view with center-origin axes and a camera marker at X/Y; derive the marker arrow from the camera image +X axis (the first column of the camera-to-field rotation matrix), not optical +Z, which is vertical for the upward-facing test mount. Add two schematic side-profile SVG groups whose HIVE bars rotate by their respective CAD-relative angles around fixed pivot dots. Show exact angle and existing tip classification next to each profile.

- [ ] **Step 3: Implement live status and stale presentation**

Use:

```javascript
const events = new EventSource('/events');
events.onmessage = ({data}) => render(JSON.parse(data));
```

Show connection state, current pipeline, frame age, camera height, and solve time. Run a local monotonic browser timer; after 250 ms without a new frame, clear the current camera marker and HIVE values. For invalid or missing output, display the backend reason and never retain the previous position or infer zero angles.

- [ ] **Step 4: Add manual host override**

The form submits only to the loopback dashboard endpoint:

```javascript
await fetch('/camera-host', {
  method: 'POST',
  headers: {'Content-Type': 'application/json'},
  body: JSON.stringify({host: hostInput.value.trim()})
});
```

Display validation errors from the local service. Do not add camera pipeline selectors, upload controls, Python-input controls, external fonts, or CDN assets.

- [ ] **Step 5: Run UI contract tests**

Run:

```sh
cd tools/hive_camera && python3 -m unittest test_dashboard
```

Expected: page and SSE contract tests pass. Inspect the page manually with a fixture event to confirm the map marker, both hive profiles, and invalid/stale states are legible.

- [ ] **Step 6: Commit the page and its contract changes**

```sh
git add tools/hive_camera/dashboard.html tools/hive_camera/dashboard.py tools/hive_camera/test_dashboard.py
git commit -m "Render Limelight HIVE dashboard"
```

## Task 6: Document setup and verify end-to-end behavior

**Files:**
- Modify: `tools/hive_camera/README.md`
- Modify: `tools/hive_camera/SNAPSCRIPT.md`
- Test: `tools/hive_camera/test_snapscript.py`
- Test: `tools/hive_camera/test_snap_result.py`
- Test: `tools/hive_camera/test_dashboard.py`

- [ ] **Step 1: Document the local dashboard command and interface**

Add the command:

```sh
python3 tools/hive_camera/dashboard.py
```

Document the local browser URL, `limelight.local` default, manual hostname/IP field, read-only WebSocket behavior, loopback-only binding, pipeline status, and explicit invalid/stale states. Explain that pipeline 9 is the upright test profile and pipeline 8 remains the original robot profile.

- [ ] **Step 2: Document the configured test pipeline separately from the robot snapshot**

In `SNAPSCRIPT.md`, state that `hive_snapscript.py` is the upward-facing standalone test source, pipeline 9 is the test pipeline, and `camera-config/current/snapscript.py` plus pipeline 8 remain the saved robot profile. Document how to select pipeline 8 to restore the original camera output. Do not add any robot installation or OpMode instructions.

- [ ] **Step 3: Run all camera-tool tests**

Run:

```sh
python3 -m unittest discover -s tools/hive_camera
```

Expected: all camera-tool tests pass; no dependency installation is needed.

- [ ] **Step 4: Smoke-test the live dashboard without changing the camera**

With the current USB-C link, run:

```sh
python3 tools/hive_camera/dashboard.py --camera-host 172.29.0.1
```

Open `http://127.0.0.1:8000` and verify that it reports active pipeline 9. If the current view produces valid SnapScript output, verify the live camera marker and visible HIVE profile. If the valid-pose bit remains clear, verify that the page shows `no usable pose` and never renders zero angles; report tip detection as unverified. Pipeline 8 was observed before configuration with advancing frames, eight Python output values, and flags zero.

- [ ] **Step 5: Verify the active test profile's live tip output**

With pipeline 9 selected, verify a fresh output with the valid-pose bit and at least one HIVE visibility bit. Confirm the dashboard shows a non-stale camera location, the corresponding measured CAD-relative angle, and side-down classification. If those bits remain clear, report that pose/tip detection is still unverified; do not upload or switch pipelines during dashboard runtime.

- [ ] **Step 6: Commit only the related docs and tests**

```sh
git add tools/hive_camera/README.md tools/hive_camera/SNAPSCRIPT.md
git commit -m "Document Limelight dashboard setup"
```

Before each commit, inspect `git status --short` and stage only the listed feature files. Do not include the existing unrelated worktree changes.
