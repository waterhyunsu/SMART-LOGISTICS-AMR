#!/usr/bin/env bash
# Build only. Keep stdout usable as FIELD_OWNER=$(bash .../build_motor_timer.sh).
set -eo pipefail
umask 077
if (( $# )) || [[ ${DXL_INCLUDE:+set} != "${DXL_LIBRARY:+set}" ]]; then
  echo "Set TB3_SOURCE and optionally both DXL_INCLUDE and DXL_LIBRARY. No arguments." >&2
  exit 2
fi
source /opt/ros/jazzy/setup.bash >&2
set -u
live=$(cd "$(dirname "$0")" && pwd -P)
source_dir=$(realpath -e "${TB3_SOURCE:?Set TB3_SOURCE to the reviewed turtlebot3_node source}")
include=$(realpath -e "${DXL_INCLUDE:-/opt/ros/jazzy/include}")
library=$(realpath -e "${DXL_LIBRARY:-/opt/ros/jazzy/lib/libdynamixel_sdk.so}")
if [[ ! -f "$include/dynamixel_sdk/dynamixel_sdk.h" || ! -f "$library" ]]; then
  echo "Check DXL_INCLUDE and DXL_LIBRARY for the same Jazzy SDK." >&2
  exit 2
fi
cd "$live/../../../.."
work=$(mktemp -d "${TMPDIR:-/tmp}/moveit-69.XXXXXXXX")
/usr/bin/python3 -B -s -m experiments.command_watchdog.stage_driver \
  "$source_dir" "$work/node" --hardware-build >&2
cmake -S "$live" -B "$work/build" -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DMOVEIT_DRIVER_INCLUDE="$work/node/include" -DMOVEIT_DXL_INCLUDE="$include" \
  -DMOVEIT_DXL_LIBRARY="$library" -DMOVEIT_MOTOR_TIMER=ON >&2
cmake --build "$work/build" --target field_owner live_sdk_bridge >&2
owner="$work/build/field_owner"
[[ $("$owner" --build-info) == 'field_owner MOVEIT_MOTOR_TIMER' ]]
printf '%s\n' "$owner"
