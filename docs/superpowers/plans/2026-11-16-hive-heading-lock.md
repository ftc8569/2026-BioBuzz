# Moving HIVE heading lock

Use Pedro 3.0.1 ManualDrive.headingLock with a proportional heading controller,
while retaining the existing driver translation and single drivetrain output owner.
G1 D-pad right toggles tracking; D-pad left switches BLUE/RED. Right-stick rotation
cancels. No robot execution or deployment.

Select the higher cell from the CAD model at the observed hive angle, aim at its
tag-cluster center in XY (a documented cell-center proxy, not a ballistic opening
solution). Add a configurable field-heading offset for a shooter facing away
from robot forward. During a mid-tip height tie or stale/missing selected-hive
vision, keep tracking armed but provide no auto-turn; driver translation remains.
Use fresh clock-aligned vision propagated by odometry from capture to now so the
field bearing is not delayed. Do not change odometry's frame or feed fused pose
back to drive. Existing saved-point G2 Y aim cancels new tracking. New tracking
supersedes stationary shooting hold so driver translation remains during shots.

Tests: button edges, target/color selection, both stable tip states, vision loss,
manual cancellation, heading wrap, target-to-odometry heading conversion, lagged
vision projection, Pedro controller turn sign/limit and translation preservation.
Run full local robot tests, Python tests and debug build. Review before completion.
