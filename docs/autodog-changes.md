# Auto dog autonomous: what we changed, and what to try when it goes wrong

For the "Auto Dog TEST" autos. **None of this has driven the real robot yet.** Every setting is in
`AutoDogTuning` and can be changed in Panels Configurables without a new install, except where it
says otherwise. Change one thing at a time, and write good values into the code: Panels and the
diagnostics page forget them when the robot code restarts. Details: [autodog.md](autodog.md).

## Look here first

| What you see | Most likely | Try |
|---|---|---|
| Driver Station says "Ball camera: PROBLEM" | The webcam is unplugged, or not in the active configuration as `globalShutter` | Fix the configuration, INIT again |
| Picture dark, washed out, or balls flicker in and out | Exposure or gain | Move the exposure bar on the diagnostics page, then save the values (change 1) |
| POLLEN has the wrong color, or walls and floor count as balls | White balance, then the color thresholds | `camWhiteBalanceK` (change 2) |
| Drives next to the ball, or stops short of it | The camera position is still a placeholder | Measure it (open item 1) |
| Turns away from the ball | Camera upside down, or a turn sign | `camUpsideDown`; wheels-up test |
| Spins toward the center line first | Spin direction | Flip the sign of `autoSearchTurn` (change 3) |
| Spins, then parks without chasing; status "nothing to chase" | It never saw POLLEN in time | Check "Balls in view"; raise `autoNoBallS` (change 4) or the size of `autoSearchTurn` |
| Ignores red and blue NECTAR | On purpose | `chaseMode` (change 5) |
| Sees POLLEN but will not go to it | It is behind a FLOWER or the HIVE, near a wall, or near the center line | Changes 6 to 8 |
| Touches the HIVE or a FLOWER | Clearance too small for the robot | Raise `autoHiveClearanceM` or `autoFlowerClearanceM` |
| Chase ends at once with "robot left its area" | `autoCenterClearanceM` above 0.31, or a wrong starting pose | Change 8; check the starting spot |
| Does not shoot a second time | It never had a ball to chase, or time ran out | "Second shot" on the telemetry; change 9 |
| Does not reach the parking spot in time | Too little time kept | Raise `autoParkReserveS` (change 9) |
| Pauses before driving back or parking | Working out a way around the HIVE takes the Control Hub a moment | Set `autoHiveClearanceM` to 0 to compare |

## The changes

| # | Change | Setting now | To undo |
|---|---|---|---|
| 1 | Exposure and gain are fixed, not the camera's choice. Best of 25 tried on the robot, but the ball count still varied. | `camLock` true, `camExposureMs` 5, `camGain` 205 | `camLock` false: all automatic, white balance too |
| 2 | White balance is fixed, because the camera faces the wall when it would choose. 4600 K is what it reported on 2026-12-29; not compared with other values. | `camWhiteBalanceK` 4600 | 0 |
| 3 | The search spins clockwise, toward the own half. It used to spin toward the center line. Same sign for red and blue. | `autoSearchTurn` -0.25 | 0.25 |
| 4 | It looks for a ball longer before giving up, because it starts facing the wall. | `autoNoBallS` 5 | 2 |
| 5 | It chases POLLEN only. This is also the starting mode of "Auto Dog Chase" (dpad changes it there). | `chaseMode` "pollen" | "ball" |
| 6 | It drives around FLOWERS, and skips balls behind them. | `autoFlowerClearanceM` 0.40 | 0 |
| 7 | It drives around the HIVE's two side frames, and skips balls behind them. | `autoHiveClearanceM` 0.35 | 0 |
| 8 | The chase ends short of the center line (G402). | `autoCenterClearanceM` 0.28 | Do not turn off for a match |
| 9 | After the chase it drives back and shoots again, if there is time, then parks. | `autoSecondShot` true, `autoScoreReserveS` 7, `autoParkReserveS` 8 | `autoSecondShot` false |

Changes 1 and 2 take effect at once, the others at the next START.

## Still open

1. **Camera position**, when the robot is finished: `camForwardM`, `camLeftM`, `camHeightM`,
   `camPitchDownDeg`, `camUpsideDown`. The values in the code are placeholders. The camera is on the intake side.
2. **Robot length and width**, bumpers included. The clearances in 6, 7 and 8 are guesses until then.
   The center clearance must be at least half the length, and the starting spot allows 0.31 m at most.
3. **HIVE position.** The side frames stand 0.60 m to the red and blue side of the FIELD's center and are
   1.0 m long. This was measured in the NCSSM simulator's FIELD model, not on our field: check with a tape measure.
4. **Other robots** are not seen or avoided.

## Order for the final test

1. Diagnostics page: steady picture, and only POLLEN circled as POLLEN.
2. A ball at a measured spot shows at that spot on the map.
3. "Auto Dog Chase" with the wheels off the floor, then on the floor with one ball.
4. "Auto Dog TEST" with the wheels off the floor, then without balls, then with one, then with several.
   Keep a hand on STOP and nobody else on the field.

Write down which step failed and the "Auto dog", "Second shot" and "Camera lock" telemetry lines.
