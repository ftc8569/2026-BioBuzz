# BioBuzz round trip implementation plan

**Goal** Measure the integrated Sideswipe controller, port its logic to Blood, then apply the architectural lessons to the Kotlin controller and measure again.

**Scope** Start at `ce4336d`. Use the hardware contracts in the [README](../../../README.md) and [simulator](../../simulation.md). Keep the FTC SDK and its external libraries, host simulation, camera firmware, calibration tools and vendor tuning examples separate from the team controller. Blood 0.0.26 targets this development machine. No robot commands.

**Review focus** Check held buttons after mode changes, stale observations after sensor recovery, delayed blocker writes, moving shot limits and missed autonomous endpoints. Check target identity and timing as well as throughput.

1. Freeze a JVM replay suite in TeamCode's test package `bench`. Each case takes a frame count and returns a cumulative checksum. Run the JVM tests and `tools/bench/run.py` on the original sources. Keep the inputs unchanged.
2. Implement the same state transitions, geometry and outputs under `blood/`. Verify with `blood test` including invalid and delayed input, then check every frame against baseline and benchmark release builds.
3. Apply the findings to Kotlin, keeping the command lifecycle and calibration fields. Check the simulator, controls, SDK build, tools and lint. Repeat the frozen suite, compare every prefix, and report both regressions and improvements.
