# Sideswipe Configuration and Beam-Slot Telemetry

## Goal

Preserve the Control Hub's downloaded Sideswipe Robot Controller configuration
in the repository, verify that paired intake and shooter motors are configured
with opposite software directions, and display debounced beam-break occupancy
for all four pollen slots in both Match TeleOp and the diagnostic OpMode.

## Current state

- The Control Hub configuration was downloaded read-only from
  `/sdcard/FIRST/Sideswipe.xml`. The local copy currently resides in the
  session files directory.
- Sideswipe assigns `intake1`, `intake2`, `shooter1`, and `shooter2` to Expansion
  Hub 3 motor ports 0–3. It assigns `pollen1`–`pollen4` to digital ports 1, 0,
  2, and 3 respectively.
- `IntakeSubsystem` already sets `intake1` to `REVERSE` and `intake2` to
  `FORWARD`. `ShooterSubsystem` already sets `shooter1` to `FORWARD` and
  `shooter2` to `REVERSE`.
- The Sideswipe XML records names, types, and ports, but does not encode motor
  direction. Direction remains configured by the Kotlin subsystems.
- Match mode currently samples the pollen beams only when automatic match
  control is enabled. Its telemetry presents stable beam state as booleans.
- `IntakePollenDiagnosticTeleOp` already displays raw and debounced stable
  readings per beam.

## Design

### Configuration snapshot and motor directions

Add the downloaded configuration verbatim as
`TeamCode/robot-configs/Sideswipe.xml`. Treat it as a point-in-time hardware
configuration snapshot; do not rewrite its port mappings or add software motor
direction attributes. Add local JVM coverage that locks the intended opposite
software direction settings for both motor pairs. Tests must not command motor
power.

The code can verify software direction configuration but cannot prove physical
shaft rotation without actuating the hardware. No motor test will be run on the
Control Hub as part of this work.

### Shared beam sampling

Make the existing `PollenSensors` instance available to the main TeleOp whether
automatic match control is enabled or disabled. Sample it once in the existing
input-sampling phase of each match frame and share that same sampled instance
with `AutomaticMatchControl`; do not add a second read path or sample again
inside automatic control. Keep the existing debouncing and optional fourth-beam
configuration. The diagnostic OpMode continues to own and sample its own
`PollenSensors`.

This adds sensor reads, not actuator outputs. It does not change intake,
shooter, or feed commands.

### Occupancy view

Render one compact ASCII slot strip in both Match TeleOp and
`IntakePollenDiagnosticTeleOp`. Label it as pollen slots 1 through 4, ordered
from the flywheel end toward the intake, and include a legend:

- `[X]` — debounced occupied
- `[ ]` — debounced empty
- `[?]` — unavailable, missing, disabled, or not yet debounced

Use the existing stable occupancy readings; do not infer occupancy from raw
beam transitions. Keep the diagnostic's per-beam raw/stable rows and its
occupied/full summary. Match telemetry shows the strip in automatic and manual
match modes. Before a stable sample is available, show unknown.

## Error handling and safety

Missing or unstable beam readings remain unknown and are never treated as
empty. The fourth sensor remains optional and may display unknown when disabled
or absent. The snapshot is copied from the downloaded XML without changing
hardware. No ADB writes, robot installation/deployment, OpMode launch, or motor
execution are part of this task.

## Validation

- Test the slot-strip formatting for occupied, empty, and unknown values.
- Test that each software motor pair is configured with opposite directions.
- Run the focused TeleOp/JVM tests and the documented local test suite.
- Inspect the Sideswipe snapshot's names, device types, and port assignments
  against the downloaded file.
- Do not deploy or execute any code on the Control Hub.
