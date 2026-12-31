# BioBuzz desktop controller in Blood

This is the portable controller used in the [three-way comparison](../docs/performance/README.md). The Android application builds from [TeamCode](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode). It has no dependency on Blood.

## Run locally

From the repository root with Blood 0.0.26 on the development Mac, run the following commands. All inputs are local recordings.

```sh
mkdir -p TeamCode/build/bench
(
  cd blood
  blood check
  blood test --release
  blood lint
  blood build --release -o ../TeamCode/build/bench/biobuzz
)
bin=TeamCode/build/bench/biobuzz
"$bin" replay blood/example.json
"$bin" dog blood/dog-example.json
"$bin" tune blood/tune-example.json
"$bin" trial blood/trial-example.json TeamCode/build/bench/trial.json
"$bin" match
```

## Inputs and outputs

| Command | What it runs |
| --- | --- |
| [replay](replay.blood) | One recorded controller session. Select `match` for Sideswipe, `chassis` for chassis aim, or a route or diagnostic below. |
| [dog](dog_host.blood) | Auto Dog from recorded contours, HSV samples, camera settings and optional UDP payloads. Emits JSON with the tracker, drive, intake, camera lock and companion responses. Set `laptop` to true for remote targets. |
| [tune](tune.blood) | Pedro calibration calculations and procedure state. Uses elapsed seconds, inches and radians. Returns labeled decisions and results. |
| [trial](diag_trial.blood) | Flywheel diagnostic replay. Writes the recorded sample columns to the specified local JSON file after stopping. Requires a confirmed blocker and a new G1 RB press. |
| [match](match_replay.blood) | The fixed 442-row actuator comparison used by the benchmark runner. These rows use the JVM oracle's port order. |

### Replay

Use [example.json](example.json) as a starting point. The schema is in [Scenario and InputRow](replay.blood). Each `init` entry is a G2 sample. A released Y followed by a press confirms closed for shooting autos and blocker diagnostics. Match and chassis modes automatically close at START and feed at target speed after 700 ms of blocker travel. Set `turret_full_travel_ms` for the 416.7° positional turret (default 1000 ms). Use `start_g1` for controls already held at START. Invalid travel settings and unset shot angles inhibit autonomous feeding.

For each frame supply a nondecreasing `now` in nanoseconds from START. The optional `work_ns` is the recorded work duration for diagnostics. The default is zero. Poses and velocities use inches, radians and seconds. `ticks` is primary flywheel feedback in ticks per second. `beams` contains up to four electrical levels. Enable the optional fourth channel with `fourth`. The [pad fields](pad.blood) include `ly`, `lx`, `rx`, `lt`, `rt`, `lb` and `rb`.

* Routes use `basic`, `close`, `far`, `collection`, `dog`, `left`, `right` or `diagonal`. Select `blue` for the other alliance. The host supplies Pedro's `busy`, `pose` and `wheels` observations. [Route geometry](routes.blood) and [command transitions](autonomous.blood) determine the next requested step. A replay does not calculate the robot's physical trajectory.
* Diagnostics use `blocker`, `intake`, `shooter`, `turret`, `trial` or `localize`. Localization accepts SnapScript output in `snap` and optional raw `tags` in meters and radians. It emits pose and fit status rows. Match camera input accepts ball detections as arrays of pixel x, pixel y, color byte and pixel radius with `camera` enabled.
* Other modes emit one row per observation and one final row after Stop. Columns are nanoseconds, route index, four wheels (FL, FR, BL, BR), two intakes, two flywheels, two turret servos, blocker, two flower servos and hood. Use `start_g2` to represent buttons held through START. G2 left/right steps the hood by 0.01, LB/RB by 0.05 and X resets to 0.40. Each port retains its last successful write, including turret position when PWM is disabled. A port with no writes displays its initial zero. This does not establish the physical position of an unreferenced servo.

### Boundaries

Blood runs on the desktop. Driver Station lifecycle, SDK hardware transport, Pedro's follower, native OpenCV operations, JPEG encoding and sockets remain host responsibilities. The camera replay accepts the observations and bytes produced by those components. The Kotlin simulator exercises the actual NextFTC command scheduler and Pedro on simulated hardware. The two environments can catch different classes of errors.
