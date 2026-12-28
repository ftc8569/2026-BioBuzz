#!/bin/sh
# Stress test of the simulated autos: many runs each, with small random changes to what the simulator guessed.
# Local only: nothing is sent to a robot. Usage: tools/sim/stress.sh [runs per auto, default 200] [seed, default 1228]
# Writes src/test/resources/sim/stress.json (checked in) and TeamCode/build/sim/stress-runs.csv (every run).
# Run tools/sim/replay.sh afterwards to put the result on the replay page.
cd "$(dirname "$0")/../.." || exit 1
export SIM_STRESS_RUNS="${1:-200}"
export SIM_STRESS_THREADS="${SIM_STRESS_THREADS:-2}"
export SIM_STRESS_SEED="${2:-1228}"
export SIM_STRESS_DATE="$(date +%F)"
./gradlew -I tools/sim/stress-heap.init.gradle :TeamCode:testDebugUnitTest --max-workers=1 --rerun --tests '*SimStressRunner*'
result=$?
[ -f TeamCode/build/sim/stress-runs.csv ] && echo "Every run: $PWD/TeamCode/build/sim/stress-runs.csv"
exit $result
