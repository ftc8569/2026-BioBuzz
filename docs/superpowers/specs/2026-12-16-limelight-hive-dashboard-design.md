# Limelight HIVE dashboard design

## Goal

Provide a local dashboard for a Limelight connected to the development computer.
Show the camera's field location and orientation plus the measured red and blue
HIVE tip angles. Keep tag detection and pose/HIVE-angle solving on the Limelight
through the existing SnapScript output protocol.

## Scope and constraints

- Consume the existing eight-value HIVE SnapScript result protocol. Do not add a
  host-side localization fallback.
- Run the dashboard locally on the development computer. Bind its web server to
  loopback; do not expose it on the network.
- Connect read-only to the Limelight results stream. Do not upload scripts,
  change pipelines/settings, or write Python inputs.
- Resolve `limelight.local` by default, retry after disconnect, and allow a
  manual hostname/IP override. Do not scan unrelated network devices.
- Preserve `camera-config/current/snapscript.py`, which represents the existing
  robot camera configuration. Make the local development SnapScript source an
  upward-facing standalone test profile and document manual loading into an
  unused Limelight pipeline. Loading and selecting that profile remain user
  actions.
- Do not install, deploy, launch, or execute code on the robot.

## Data flow

The local Python service reads Limelight result frames over WebSocket port 5806.
It decodes the existing `PythonOut` values and publishes normalized updates to
the browser. The browser only renders the data; it does not solve camera pose or
HIVE angles.

The protocol fields are:

| Index | Meaning |
|---|---|
| 0 | Flags: valid pose, red visible, blue visible, and optional gyro-used bits |
| 1–3 | Camera field position X/Y/Z in meters |
| 4 | Camera/image-axis yaw in degrees |
| 5–6 | Red and blue HIVE delta from CAD in degrees; valid only with the matching visibility bit |
| 7 | SnapScript callback-entry time in camera monotonic milliseconds |

Use the camera-to-field rotation derived by the existing SnapScript monitor for
the field heading arrow. Derive the displayed down-side classification from the
existing HIVE field model and a visible HIVE angle. Missing visibility bits,
invalid flags, and zero-filled outputs must never be treated as valid zero-degree
measurements.

## Dashboard

Use a local browser page with a compact status area and an SVG visualization.
The field view uses the repository's center-origin field axes, inches, and
documented directions. It shows the camera at the reported X/Y with a heading
arrow and reports height numerically; this is a camera pose, not a robot pose.
Side-profile insets show red and blue HIVE assemblies rotated by their live
CAD-relative angles, plus angle and lower-side/transition labels.

Show connection state, current pipeline index, frame age, and camera solve time.
Draw a current pose only while the frame is fresh. Mark frames stale after 250 ms
without a new frame and clear the live marker on stale/disconnected/invalid data.
Keep an unseen HIVE explicitly “not visible.” Do not imply calibrated accuracy:
the location and angle remain experimental until physically checked.

## Connection and error handling

Try `limelight.local` automatically and reconnect with a bounded delay. Provide
a hostname/IP input for USB-C links where mDNS is unavailable. Distinguish:

- searching or unreachable camera;
- connected stream with no HIVE SnapScript output;
- connected but no usable pose;
- tracking with a fresh pose.

For invalid output, report the pipeline index and available solver timing.
Do not silently substitute old values or switch to host solving. The app does
not send probes or camera inputs.

## Upward test profile

The repository's local SnapScript source currently models a camera tilted
40 degrees from vertical with 180-degree roll. For the requested upright bench
setup, configure that local source for an optical axis straight up, consistent
with the desktop solver's upward default. Keep the saved robot snapshot
unchanged. The user manually loads the local source into an unused test pipeline;
the dashboard neither uploads nor switches it.

## Validation

Add focused local tests for protocol decoding, visibility flags, camera-heading
mapping, map-state creation, reconnect/error states, and stale-frame clearing.
Use valid and invalid fixture packets, including the live invalid-pose shape.
Run the existing camera-tool tests after changing the local SnapScript profile.

The connected camera was read without changing it. Pipeline 8 and its WebSocket
are reachable over USB-C; frames advance and contain eight Python output values.
Sampled flags were zero, and the existing decoder reported contours but no valid
fit, so live HIVE tip angles are not yet verified. Verify actual tip output only
after the user manually selects a test pipeline with the upward profile. This
work does not modify or run the robot.
