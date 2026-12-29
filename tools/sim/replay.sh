#!/bin/sh
# Runs every simulated OpMode and writes the replay page. Local only: nothing is sent to a robot.
cd "$(dirname "$0")/../.." || exit 1
page="$PWD/TeamCode/build/sim/replay.html"
rm -f "$page"
./gradlew :TeamCode:testDebugUnitTest --rerun --tests '*SimulationTest*'
result=$?
# The page is written when a check fails too: that is when it is most useful.
[ -f "$page" ] && echo "Replay: $page"
[ -f "$page" ] && [ "$1" != --no-open ] && command -v open >/dev/null && open "$page"
exit $result
