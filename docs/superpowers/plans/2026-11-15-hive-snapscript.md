# HIVE SnapScript implementation

Port the approved camera-only upward-facing prototype without changing robot execution.
1. Add a standalone SnapScript with embedded geometry, bundled AprilTag detection,
   OpenCV PnP and NumPy refinement (no SciPy/network dependencies). Test synthetic
   upward and tilted observations, native fixture and actual projected tag corners.
2. Version an eight-value output protocol with an optional sync reply. Accept
   capture-aligned camera orientation supplied by the future Hub; reject stale
   gyro samples instead of silently using them.
3. Add a local, portable monotonic clock alignment helper and future Java Hub
   bridge. Test offset, asymmetric delays, expiry, reset, repeated frames and
   capture-time conversion. Document SDK wall-clock receive timestamps and lack
   of direct exposure timestamp in the SnapScript callback.
4. Verify locally and, if the directly attached camera is available, validate the
   script in a backed-up spare pipeline, restoring the active pipeline afterward.
   Never install or execute on the robot.
