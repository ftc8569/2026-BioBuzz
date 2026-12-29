# Sideswipe Configuration and Beam-Slot Telemetry Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Preserve the downloaded Sideswipe hardware configuration, lock in opposite software directions for paired intake/shooter motors, and show debounced pollen-slot occupancy in match and diagnostic telemetry.

**Architecture:** Keep `PollenSensors` as the single source of debounced occupancy. `BioBuzzTeleOp` will create and sample one sensor object each input frame, even when automatic mechanisms are disabled, and pass that same object to `AutomaticMatchControl`. A small pure telemetry formatter will render occupied, empty, and unknown states consistently in match and diagnostic telemetry.

**Tech Stack:** Kotlin, FTC SDK hardware map and telemetry APIs, JUnit 4, Mockito, Android Gradle Plugin, XML robot configuration.

## Global Constraints

- Add the downloaded configuration verbatim as `TeamCode/robot-configs/Sideswipe.xml`. Treat it as a point-in-time hardware configuration snapshot; do not rewrite its port mappings or add software motor direction attributes.
- Add local JVM coverage that locks the intended opposite software direction settings for both motor pairs. Tests must not command motor power.
- Make the existing `PollenSensors` instance available to the main TeleOp whether automatic match control is enabled or disabled.
- Sample it once in the existing input-sampling phase of each match frame and share that same sampled instance with `AutomaticMatchControl`; do not add a second read path or sample again inside automatic control.
- Render one compact ASCII slot strip in both Match TeleOp and `IntakePollenDiagnosticTeleOp`. Label it as pollen slots 1 through 4, ordered from the flywheel end toward the intake, and include a legend.
- Use the existing stable occupancy readings; do not infer occupancy from raw beam transitions. Keep the diagnostic's per-beam raw/stable rows and its occupied/full summary.
- Missing or unstable beam readings remain unknown and are never treated as empty. The fourth sensor remains optional and may display unknown when disabled or absent.
- No ADB writes, robot installation/deployment, OpMode launch, or motor execution are part of this task.
- Preserve unrelated existing dirty changes; stage only files and hunks for the task.

---

## File map

- `TeamCode/robot-configs/Sideswipe.xml` — verbatim point-in-time copy of `/sdcard/FIRST/Sideswipe.xml`.
- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/hardware/MatchMechanismHardware.kt` — existing `PollenSensors`; remains the owner of debounced sensor states.
- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/BioBuzzTeleOp.kt` — creates and samples the shared sensor object in the sampled input phase, regardless of automatic-control mode; supplies it to the optional match controller.
- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/commands/AutomaticMatchControl.kt` — consumes the shared sensor object and does not sample it itself.
- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/diagnostics/PollenSlotTelemetry.kt` — new pure occupancy-strip formatter and shared telemetry rows.
- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/diagnostics/TeleOpDiagnostics.kt` — presents the strip in match telemetry.
- `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/diagnostics/IntakePollenDiagnosticTeleOp.kt` — presents the strip alongside existing raw/stable diagnostic details.
- `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/subsystems/IntakeSubsystemTest.kt` — existing regression already verifies opposite intake directions.
- `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/subsystems/ShooterSubsystemTest.kt` — add opposite shooter direction regression.
- `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/teleop/TeleOpHardwareTest.kt` — verify beam sampling and telemetry in manual match mode.
- `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/teleop/commands/AutomaticMatchControlTest.kt` — adapt tests to externally sampled shared sensors and verify no duplicate reads.
- `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/teleop/diagnostics/PollenSlotTelemetryTest.kt` — new formatter coverage for occupied, empty, and unknown states.

## Task 1: Save Sideswipe configuration and lock motor directions

**Files:**
- Create: `TeamCode/robot-configs/Sideswipe.xml`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/subsystems/IntakeSubsystemTest.kt`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/subsystems/ShooterSubsystemTest.kt`

**Interfaces:**
- Input snapshot: `/Users/nick/.copilot/session-state/401d35e6-963e-4153-b511-3da24d823192/files/Sideswipe.xml`.
- Existing intake contract: `intake1 = REVERSE`, `intake2 = FORWARD`; `IntakeSubsystemTest` already asserts these.
- Existing shooter contract: `shooter1 = FORWARD`, `shooter2 = REVERSE`.

- [ ] **Step 1: Copy the downloaded XML without edits**

Run:

```sh
cp /Users/nick/.copilot/session-state/401d35e6-963e-4153-b511-3da24d823192/files/Sideswipe.xml TeamCode/robot-configs/Sideswipe.xml
cmp /Users/nick/.copilot/session-state/401d35e6-963e-4153-b511-3da24d823192/files/Sideswipe.xml TeamCode/robot-configs/Sideswipe.xml
```

Expected: `cmp` exits 0 and prints nothing. Do not normalize XML or change port mappings.

- [ ] **Step 2: Inspect the snapshot text without rewriting it**

Run:

```sh
sed -n '1,80p' TeamCode/robot-configs/Sideswipe.xml
```

Expected: visually confirm the previously reported device names and mappings in the verbatim capture. Do not parse, normalize, or reject the snapshot based on XML validity; byte-for-byte identity with the downloaded file is the requirement.

- [ ] **Step 3: Add the shooter direction regression**

In `ShooterSubsystemTest.kt`, add:

```kotlin
@Test fun `paired shooter motors use opposite software directions`() {
    val rig = Rig()
    verify(rig.motor1).direction = DcMotorSimple.Direction.FORWARD
    verify(rig.motor2).direction = DcMotorSimple.Direction.REVERSE
}
```

Import `DcMotorSimple` if it is not already imported. Do not call a positive-power method in this test. Keep the existing intake test's direction assertions; it already covers the intake pair.

- [ ] **Step 4: Run the focused direction tests**

Run:

```sh
./gradlew :TeamCode:testDebugUnitTest --tests org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystemTest --tests org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystemTest
```

Expected: `BUILD SUCCESSFUL`; the existing intake-direction assertions and new shooter-direction test pass. Since the software direction configuration already exists, the new characterization test may pass on its first run; do not make a code change merely to manufacture a RED.

- [ ] **Step 5: Commit only the snapshot and direction test**

Inspect `git status --short` and `git diff --cached` before committing. Stage only `TeamCode/robot-configs/Sideswipe.xml` and `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/subsystems/ShooterSubsystemTest.kt`.

```sh
git add TeamCode/robot-configs/Sideswipe.xml TeamCode/src/test/java/org/firstinspires/ftc/teamcode/subsystems/ShooterSubsystemTest.kt
git commit -m "Save Sideswipe hardware configuration"
```

## Task 2: Share one beam-sensor sample with all match modes

**Files:**
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/BioBuzzTeleOp.kt`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/commands/AutomaticMatchControl.kt`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/teleop/TeleOpHardwareTest.kt`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/teleop/commands/AutomaticMatchControlTest.kt`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/teleop/TeleOpTestRig.kt` only if a constructor/setup adjustment is needed.

**Interfaces:**
- `PollenSensors(hardwareMap: HardwareMap, fourthEnabled: Boolean = true)` owns raw and debounced stable state.
- `AutomaticMatchControl` receives the same `PollenSensors` instance as `BioBuzzTeleOp`; it may inspect occupancy but must not sample it.
- Use one shared timestamp per input frame, in monotonic milliseconds, for both `PollenSensors.sample(nowMs)` and `AutomaticMatchControl.sample(nowMs)`.

- [ ] **Step 1: Add a manual-mode sensor-sampling regression**

In `TeleOpHardwareTest.kt`, add a test that configures `TeleOpTestRig()` with automatic mode disabled, registers four mock `DigitalChannel`s under `pollen1`–`pollen4`, runs one frame, and verifies each channel's `state` getter was read once. The existing rig exposes `hardware` and `frame()` for this setup:

```kotlin
val rig = TeleOpTestRig()
val beams = (1..4).map { index ->
    mock(DigitalChannel::class.java).also { beam ->
        `when`(rig.hardware.tryGet(DigitalChannel::class.java, "pollen$index"))
            .thenReturn(beam)
    }
}
rig.start()
rig.frame()
beams.forEach { verify(it, times(1)).state }
```

The test must assert the sample occurs even with `automaticMatch == null`. Use Mockito `verify(channel, times(1)).state`; do not issue actuator power.

- [ ] **Step 2: Run the new sampling regression and observe its failure**

Run:

```sh
./gradlew :TeamCode:testDebugUnitTest --tests org.firstinspires.ftc.teamcode.teleop.TeleOpHardwareTest
```

Expected before implementation: the new manual-mode sampling test fails because there is no `PollenSensors` instance outside `AutomaticMatchControl`.

- [ ] **Step 3: Move ownership to the main TeleOp and inject the shared instance**

In `BioBuzzTeleOp.configureRobot`, create:

```kotlin
pollenSensors = PollenSensors(hardwareMap, MatchTeleOpTuning.useFourthBeam)
```

Pass it into the automatic controller:

```kotlin
automaticMatch = AutomaticMatchControl(hardwareMap, snapshotLocalizer, vision, pollenSensors)
```

During `readInputs`, sample one timestamp and share it:

```kotlin
val sampleTimeMs = System.nanoTime() / 1_000_000
pollenSensors.sample(sampleTimeMs)
automaticMatch?.sample(sampleTimeMs)
```

Add a `lateinit` property for `pollenSensors`. Change the `AutomaticMatchControl` constructor to accept `PollenSensors` and change `sample` to accept the already-computed time:

```kotlin
fun sample(nowMs: Long) {
    this.nowMs = nowMs
    pinpointReady = pinpoint.deviceStatus == GoBildaPinpointDriver.DeviceStatus.READY
    turret?.sample()
}
```

Remove `pollen.sample(nowMs)` from `AutomaticMatchControl.sample`. Preserve its `clockMillis` use for roller-commit timing.

- [ ] **Step 4: Adapt direct controller tests to sample the injected sensors**

In `AutomaticMatchControlTest.kt`, create `PollenSensors(hardware)` once, pass it to the controller, and call `pollen.sample(now)` before each `control.sample(now)`. Add an assertion that `AutomaticMatchControl.sample` does not read any `DigitalChannel.state` itself. Preserve all existing feed-gate and debouncing expectations.

- [ ] **Step 5: Run focused shared-sampling tests**

Run:

```sh
./gradlew :TeamCode:testDebugUnitTest --tests org.firstinspires.ftc.teamcode.teleop.TeleOpHardwareTest --tests org.firstinspires.ftc.teamcode.teleop.commands.AutomaticMatchControlTest
```

Expected: `BUILD SUCCESSFUL`; manual-mode input sampling is covered and the automatic controller consumes the same already-sampled sensor values without duplicate reads.

- [ ] **Step 6: Keep the shared sensor sampling change uncommitted**

Do not stage or commit Task 2 changes. The user chose to keep Task 2 and Task 3 work uncommitted because required controller files are pre-existing untracked work. Preserve all prior staged/unstaged/untracked state and report the changed paths.

```sh
git status --short
```

## Task 3: Render the occupancy strip in match and diagnostic telemetry

**Files:**
- Create: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/diagnostics/PollenSlotTelemetry.kt`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/diagnostics/TeleOpDiagnostics.kt`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/diagnostics/IntakePollenDiagnosticTeleOp.kt`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/BioBuzzTeleOp.kt`
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/commands/AutomaticMatchControl.kt`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/teleop/diagnostics/PollenSlotTelemetryTest.kt`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/teleop/TeleOpHardwareTest.kt`

**Interfaces:**
- `PollenSlotTelemetry.format(slots: List<Boolean?>): String` formats four stable readings as `[X] [ ] [?] [?]`, where `true` means occupied, `false` means empty, and `null` means unknown.
- `PollenSlotTelemetry.addRows(telemetry: Telemetry, slots: List<Boolean?>)` adds the labeled strip and its legend. Both match and diagnostic OpModes use this shared helper.

- [ ] **Step 1: Add formatter tests before implementation**

Create `PollenSlotTelemetryTest.kt` with:

```kotlin
class PollenSlotTelemetryTest {
    @Test fun `renders occupied empty and unknown slots in configured order`() {
        assertEquals(
            "[X] [ ] [?] [X]",
            PollenSlotTelemetry.format(listOf(true, false, null, true))
        )
    }

    @Test fun `renders all unsampled slots as unknown`() {
        assertEquals(
            "[?] [?] [?] [?]",
            PollenSlotTelemetry.format(listOf(null, null, null, null))
        )
    }

    @Test(expected = IllegalArgumentException::class)
    fun `rejects any slot count other than four`() {
        PollenSlotTelemetry.format(listOf(true, false, null))
    }
}
```

- [ ] **Step 2: Run the formatter tests and observe the expected failure**

Run:

```sh
./gradlew :TeamCode:testDebugUnitTest --tests org.firstinspires.ftc.teamcode.teleop.diagnostics.PollenSlotTelemetryTest
```

Expected before implementation: compilation/test failure because `PollenSlotTelemetry` does not exist.

- [ ] **Step 3: Implement the small pure formatter and telemetry rows**

Create the shared helper with these stable labels:

```kotlin
internal object PollenSlotTelemetry {
    private const val LABEL = "Pollen slots (1=flywheel -> 4=intake)"
    private const val LEGEND = "[X] occupied | [ ] empty | [?] unknown"

    fun format(slots: List<Boolean?>): String {
        require(slots.size == 4)
        return slots.map { occupied ->
            when (occupied) {
                true -> "[X]"
                false -> "[ ]"
                null -> "[?]"
            }
        }.joinToString(" ")
    }

    fun addRows(telemetry: Telemetry, slots: List<Boolean?>) {
        telemetry.addData(LABEL, format(slots))
        telemetry.addData("Beam legend", LEGEND)
    }
}
```

Import FTC `Telemetry`. Ensure callers always provide exactly four values in `pollen1` through `pollen4` order.

- [ ] **Step 4: Run formatter tests and verify GREEN**

Run the same `PollenSlotTelemetryTest` command.

Expected: three tests pass; occupied, empty, and unknown are distinct, and non-four-slot input is rejected.

- [ ] **Step 5: Add rows to Match TeleOp independent of automatic control**

Add a `TeleOpDiagnostics` method that maps `PollenSensors.occupied(0..3)` in index order and calls `PollenSlotTelemetry.addRows`. Call it from `BioBuzzTeleOp.onUpdate` whenever telemetry is published, outside the detailed-logging conditional and outside `automaticMatch?.addTelemetry`, so manual match mode also shows the current slots. Remove the old boolean-only `"Pollen 1 / 2 / 3 / 4"` telemetry row from `AutomaticMatchControl.addTelemetry` to avoid duplicate status.

Extend `TeleOpHardwareTest` to verify that a manual-mode frame publishes the four unknown markers when the optional hardware inputs have not yielded stable readings. This proves the view exists even when automatic mechanisms are disabled.

- [ ] **Step 6: Add the same rows to the diagnostic OpMode**

In `IntakePollenDiagnosticTeleOp`, after `sensors.sample(...)` and inside the existing telemetry refresh block, call:

```kotlin
PollenSlotTelemetry.addRows(
    telemetry,
    (0..3).map(sensors::occupied)
)
```

Keep all existing per-beam `raw`/`stable` rows and the `"Occupied / full"` summary unchanged.

- [ ] **Step 7: Run focused telemetry and match tests**

Run:

```sh
./gradlew :TeamCode:testDebugUnitTest --tests org.firstinspires.ftc.teamcode.teleop.diagnostics.PollenSlotTelemetryTest --tests org.firstinspires.ftc.teamcode.teleop.TeleOpHardwareTest --tests org.firstinspires.ftc.teamcode.teleop.commands.AutomaticMatchControlTest
```

Expected: `BUILD SUCCESSFUL`; the formatter, manual match telemetry, and existing automatic-mode behavior pass.

- [ ] **Step 8: Keep the telemetry view uncommitted**

Do not stage or commit Task 3 changes. Preserve all prior staged/unstaged/untracked state and report the changed paths.

```sh
git status --short
```

## Final validation

- [ ] Run the local JVM suite and debug APK build:

```sh
./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug
```

Expected: `BUILD SUCCESSFUL`.

- [ ] Run the documented local Python tests:

```sh
python3 -m unittest discover -s tools/hive_camera
python3 -m unittest discover -s tools/flywheel
```

Expected: both commands exit 0.

- [ ] Run lint using the documented single-worker command:

```sh
./gradlew :TeamCode:lintDebug --max-workers=1
```

If JetBrains Runtime 17 crashes in the Kotlin lint analyzer on Apple Silicon, use the exact workaround in `README.md`. Do not deploy or execute the built APK.

- [ ] Confirm the local XML snapshot is byte-identical to the downloaded file with `cmp`, inspect the final task-only diff, and run `git diff --check`.

- [ ] Confirm no ADB write, install, deploy, app launch, motor actuation, or OpMode execution command was used.
