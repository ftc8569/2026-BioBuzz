# Rebuilt flywheel unloaded trials

Recorded December 30, 2026 on Sideswipe after the shooter was rebuilt to reduce friction. Each run started from rest, commanded both flywheel motors for five seconds and kept the blocker closed. No balls were fed. The labels identify the pilot, initial sweep and affine voltage-feedforward verification sweep.

- [summary.csv](summary.csv) has time-weighted final-second averages, peak measured RPM, minimum battery voltage and sample counts.
- [captures.zip](captures.zip) contains the 11 original JSON captures, including frozen tuning and sample validity flags, and a CSV export of each capture. The CSVs add target RPM and estimated applied voltage, calculated from commanded duty and the most recent valid bus voltage sample.

For an RPM plot, use time in seconds on the horizontal axis and draw the RPM trace with the target as a reference. Plot battery and estimated applied voltage on their own axis. Do not plot commanded duty as measured voltage. The Hub reports quantized encoder velocity and samples battery voltage less frequently than RPM. The traces characterize unloaded response for the tested battery, with a loaded bus of roughly 10.6–13 V. They also include voltage sag during acceleration.

The fit integrated applied volts, RPM and the change in RPM over 300 ms windows from the initial sweep. It estimated 3.546 V of static offset, 0.002492 V/RPM and 0.002554 V/(RPM/s). The verification sweep used rounded coefficients and an RPM cost scale of 95. Its captures are the five `affine-*` runs.
