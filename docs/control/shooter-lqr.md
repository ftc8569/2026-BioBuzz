# Shooter LQR

Flywheel 1 feedback comes from the `driveFL` encoder jack. RPM feedback and target ticks/second use the installed 1:1 goBILDA
encoder's 28 counts/revolution, independently of the selected Hub motor profile.
A 2786-count geared profile would otherwise display about 50 RPM for a physical
4975 RPM signal. TeleOp displays both the configured profile counts and the
effective flywheel 1 conversion counts. Flywheel 2 readings remain diagnostic;
LQR voltage, at-speed detection, and feed readiness use only flywheel 1.

The velocity shooter uses a one-state discrete LQR instead of FTCLib PIDF. Flywheel 1's measured RPM is the state and both motors receive the same voltage command. TeleOp uses its once-per-frame cached hardware inputs and final output commit.

## Model and controller

In RPM and volts:

    dRPM/dt = -(kV/kA) RPM + volts/kA
    a = exp(-kV/kA * dt)
    b = (1-a)/kV
    nextRPM = a * RPM + b * volts
    volts = kV * targetRPM + K * (targetRPM - measuredRPM)

K is calculated from the stabilizing positive solution of the scalar discrete algebraic Riccati equation. The cost weights are Q = 1/rpmTolerance² and R = 1/voltageTolerance². The controller uses the observed interval since the preceding velocity update; the first update after a reset uses 20 ms. The scalar solver is closed-form and has no iterative matrix solve in the loop. With one measured velocity state, the result is a model-derived proportional feedback gain plus feedforward; there is no integral term or observer.

Requested voltage is converted using the existing cached battery voltage and clipped to available forward motor power. Negative LQR commands coast at zero power rather than reversing. Invalid model parameters, weights, or flywheel-1 feedback stop both flywheels and clear feeding readiness. Flywheel-2 telemetry remains diagnostic.

## Estimated initial model

The checked-in defaults are estimates. The table matches `ShooterLqrTuning.kt`:

| Panels field in ShooterLqrTuning | Initial value | Meaning |
| --- | --- | --- |
| kV | 0.00240 V/RPM | Steady-speed voltage per RPM |
| kA | 0.00015 V/(RPM/s) | Acceleration coefficient |
| rpmTolerance | 10 RPM | LQR state-error cost scale, with smaller values applying stronger correction |
| voltageTolerance | 3 V | LQR control-effort cost scale, with larger values allowing stronger correction |

The cost tolerances are independent of feed readiness. Autonomous and diagnostics use 1%. Match TeleOp uses the smaller of 60 RPM and 7.5% of the target. Live Panels changes take effect on the next velocity-control update; all four parameters must be finite and strictly positive. The old ShooterPidTuning fields have been removed. Canonical mode is VELOCITY_LQR; the deprecated VELOCITY_PID enum name delegates to LQR for older callers.

An inaccurate kV can leave steady-state RPM error because there is no integrator. Replace kV/kA with fitted values from existing voltage, RPM and timestamp logs when available: fit V = kV*RPM + kA*dRPM/dt. A steady operating point estimates kV = V/RPM; a voltage step estimates the time constant (time to 63.2% of the total speed change), giving kA = timeConstant*kV. Use actual applied voltage after saturation. These estimates describe the complete installed mechanism, including both motors and its load. They are not a claim of measured performance.

## Automatic match TeleOp

Automatic TeleOp and the **Flywheel RPM Hold Diagnostic** add a slow integral
voltage trim to the LQR request. The trim is limited to ±1 V and stops
integrating farther into voltage saturation. It resets when the flywheel stops,
the target changes, or the model changes. Adjust
`MatchTeleOpTuning.flywheelTrimGain` in V/(RPM·s), with 0 disabling trim.
The default 0.008 is an initial bench setting. Use the diagnostic's captured
duty, battery voltage and RPM readings to fit the model before tuning trim. Automatic feed
checks current RPM again after a shot dips below speed. Autonomous and legacy
TeleOp keep the existing readiness latch and base LQR.

## Rebuilt shooter calibration

Velocity control selects the measured model from 500 through 2,500 RPM.
Its feedforward is 3.55 V plus 0.0025 V/RPM times the target. The acceleration
coefficient is 0.00255 V/(RPM/s), and the cost scales are 95 RPM and 3 V.
Motor duty is requested voltage divided by the measured battery voltage,
capped at full output. For example, the 1,500 RPM feedforward is 7.30 V,
or 61% duty on a 12 V bus and 73% on a 10 V bus. Feedback and voltage trim
correct the remaining error. The standard diagnostic uses the same model at
these presets. Targets outside the measured range use the Panels model.

The second unloaded sweep averaged 501, 998, 1,501, 2,005 and 2,504 RPM
in its final seconds. Read [the capture notes](data/flywheel-2026-12-30/README.md)
for raw traces and plot-ready CSVs.

## Flywheel step trials

The **Flywheel RPM Hold Diagnostic** snapshots the numeric RPM target and
duration from `FlywheelTrialTuning`, the four controller parameters from
`ShooterLqrTuning`, and the trim gain from `MatchTeleOpTuning` at each trial's
start. The default step is 3240 RPM for six seconds. The diagnostic accepts
100–4500 RPM and 0.1–10 seconds. A new RB press starts a trial when flywheel 1
has coasted to at most 1% of the requested RPM. Hold
RB through the trial. Releasing RB or pressing A stops it and preserves the
partial capture. The blocker stays closed. The diagnostic reads flywheel 1
feedback and only runs one trial at a time.

Each control frame records elapsed time, flywheel 1 RPM, commanded motor duty,
cached battery voltage and its validity, requested volts, trim volts, and the
controller interval. A roughly 250 ms worker refreshes the voltage sample. The
product of duty and cached battery voltage estimates terminal voltage and does
not measure it directly. Frames using the 12 V fallback are flagged and
excluded from fitting. The diagnostic stops at 16,384 frames if it reaches
the capture capacity before the requested time. After committing zero output
it writes a versioned JSON file to the controller app's private
`files/flywheel-trials` directory using a background worker. The status shows
the saved filename.

## Offline trial tools

Run the simulator and analyze its JSON with Python 3. The same analysis
commands accept exported diagnostic captures after they are made available
locally.

```sh
python3 tools/flywheel/trials.py simulate > /tmp/flywheel-trial.json
python3 tools/flywheel/trials.py score /tmp/flywheel-trial.json
python3 tools/flywheel/trials.py fit /tmp/flywheel-trial.json
python3 -m unittest discover -s tools/flywheel
```

`simulate` accepts an optional JSON file with `settings` and `scenario`
objects. The controller's model is inside `settings.controller`. The
simulated plant has its own `scenario.kV` and `scenario.kA`, with optional
arrays `intervals_seconds` and `battery_volts` that repeat across frames.
`scenario.disturbance_seconds` and `scenario.disturbance_rpm` specify a
simulated speed drop. `compare request.json` shares that scenario across
named settings objects under `candidates` and ranks them by mean absolute
RPM error. The score also gives overshoot, bias over the final second, time
to first enter the 1% band, and settling time when the RPM stays in that band
through the end for at least 250 ms. `fit` accepts one or more completed
trials and estimates `kV` and `kA` from successive RPM measurements and the
estimated voltage held between them. Check its one-step RPM error and use
separate captures to evaluate candidate settings.

`python3 tools/flywheel/trials.py session` accepts one JSON request per line
and returns one JSON response with the same optional `request_id` and a
`result` or an `error`. `read` returns the current settings and trial
state. `apply` takes a validated `settings` object, with omitted fields
using defaults. `run` starts a simulation with an optional `scenario`
object. Each `observe` advances up to `max_frames` steps (default 250)
and returns the capture so far. `stop` ends a running simulation and returns
its partial capture. This interface operates on a local simulated clock.
There is no remote hardware transport in this workflow.

## Local verification

Tests compare the gain with an independent iterative Riccati solution and simulate spin-up and a shot disturbance with varying loop intervals and 10–14 V saturation. Integration tests cover voltage compensation, live configuration, invalid model/feedback, manual and reverse operation, legacy mode compatibility, autonomous shooting, and cached hardware boundaries. The rebuilt shooter calibration was also verified in unloaded hardware trials.

References: [WPILib flywheel state-space formulation](https://docs.wpilib.org/en/latest/docs/software/advanced-controls/state-space/state-space-intro.html), [MIT discrete-time LQR derivation](https://underactuated.csail.mit.edu/lqr.html).
