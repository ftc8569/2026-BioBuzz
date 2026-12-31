# Axon MK2 wraparound in Servo Mode

On December 29, 2026, the team restored full travel on an Axon MK2 by loading
**CR Mode firmware first, then Servo Mode firmware**. The servo handled the
full **500–2500 µs** PWM range afterward, including both endpoints.

## What changed

With the original firmware and 350° of configured travel, a direct `0.0 → 1.0`
command moved the shaft about 10° across the gap between the endpoints.

1. The team downloaded fresh CR Mode and Servo Mode firmware for the servo's
   model from [Axon's Programmer MK2 page](https://docs.axon-robotics.com/servos/programmer#software-download).
2. They loaded the CR Mode firmware, then loaded the Servo Mode firmware.
3. They retested the full range from 500 µs to 2500 µs. The servo traveled
   between the endpoints without wrapping.

## If it happens again

Record the firmware version and travel settings before changing anything.
Use the matching MAX MK2 or MINI MK2 files. After returning to Servo Mode,
check the limits, neutral and direction before testing with the linkage
disconnected. Watch the shaft through the move, since both paths end at
the same position.

This test did not isolate whether the firmware version, a settings reset,
or the intermediate CR Mode step made the difference. It does show that
wraparound is avoidable on the tested servo without narrowing the PWM range.
