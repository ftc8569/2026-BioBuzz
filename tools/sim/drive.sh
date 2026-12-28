#!/bin/sh
# Drive the match TeleOp on the simulated robot from a browser. Local only: nothing is sent to a robot.
# Usage: tools/sim/drive.sh [minutes, default 30]    SIM_DRIVE_PORT changes the port.
cd "$(dirname "$0")/../.." || exit 1
case "${1:-30}" in *[!0-9]*|0*) echo "Usage: $0 [minutes]" >&2; exit 2;; esac
export SIM_DRIVE_S=$((${1:-30} * 60))
export SIM_DRIVE_PORT="${SIM_DRIVE_PORT:-8569}"
echo "Open http://localhost:$SIM_DRIVE_PORT once the build has finished. Ctrl+C stops the simulator."
exec ./gradlew :TeamCode:testDebugUnitTest --rerun --tests '*SimLiveDrive*'
