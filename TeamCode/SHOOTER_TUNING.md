# Shooter control

The shooter uses a discrete velocity LQR with model-based voltage feedforward,
using flywheel 1 RPM for both motors. Output is normalized against cached battery
voltage and clipped to available motor power. TeleOp captures hardware feedback
once per frame and commits final changed outputs after controller computation.
See [the LQR model and tuning guide](../docs/control/shooter-lqr.md).

## Controls

- Hold G1 right bumper to request an LQR shot. Automatic match mode also checks aim and feed interlocks.
- Hold G1 A to cancel shooting and intake in automatic match mode.
- Tap D-pad up or down on either gamepad to adjust the preset by 0.005 (22.5 RPM in LQR mode).
- With automatic match mode disabled, hold G1 Y for manual power or G1 left bumper to reverse the flywheels. Either gamepad's B button requests blocker opening in manual power mode.

## RPM and transfer

Default preset: 0.72. Target: `0.72 * 4500 = 3240 RPM`.
The primary flywheel encoder plugs into the `driveFL` encoder jack. Its
goBILDA 1:1 gearbox uses 28 encoder counts per output revolution:
`actual RPM = abs(encoder ticks/second) * 60 / 28`.
Sideswipe uses the fixed 28-count conversion for primary feedback, independent
of the motor profile on the drive port. Confirm the closed blocker with G2 Y
during INIT before requesting a shot.

Automatic match mode requires live RPM, turret alignment, pollen and a valid
shot solution for the feed pulse. See the [bring-up guide](../README.md#match-teleop-bring-up).

In chassis-aim mode, LQR transfer and the blocker latch on once **flywheel 1
RPM** enters **99% to 101% of target** (3207.6 through 3272.4 RPM at the default
3240 RPM target). They remain enabled through later speed drops. The latch
resets on release, reverse, mode/preset changes, or invalid LQR parameters or feedback. Current
at-speed telemetry still reports the actual RPM band independently of the latch.
B and forward trigger cannot bypass the initial speed check. A stops intake
while held; reverse remains available to clear jams.

Manual mode preserves voltage-normalized power, its three-second feed timer, and the B blocker
override. Releasing Y stops manual shooting.

## Panels tuning

Open Panels > **Configurables** > **ShooterLqrTuning**. See the
[model defaults](../docs/control/shooter-lqr.md#estimated-initial-model).
Live edits
apply on the next velocity update. All fields must be finite and strictly positive;
invalid parameters or flywheel-1 feedback stop output and close feeding.
The cost tolerances do not change the 1% readiness band. Automatic mode sets a separate voltage trim gain to reduce persistent RPM error.

Manual and reverse controls preserve voltage-normalized power. There is no
zero-speed motor timeout: zero RPM continues to request drive toward the target.
Telemetry shows RPM, target, LQR model, gain, requested volts, interval and frequency.
Display refresh is limited to 20 Hz without skipping controller or hardware updates.

Save chosen defaults in `ShooterLqrTuning.kt`; Panels fields and their owning class
are pinned for shared settings with Sloth. Agents must not install, deploy, launch,
or run anything on the robot.

## Local checks

```sh
./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

Host checks verify controls, RPM conversion, live model edits, and the 1% transfer
gate. They do not verify physical tuning or shooting performance.
