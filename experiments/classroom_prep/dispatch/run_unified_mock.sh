#!/bin/bash
# Fixed loopback server. Accept a dedicated local MOCK ledger and scenario only.
set -eo pipefail
if (( $# != 2 )) || [[ "$1" != /* || ! "$2" =~ ^(arrive|hold|lost-result)$ ]]; then
    echo 'Use: bash run_unified_mock.sh /absolute/path/to/a.sqlite arrive|hold|lost-result' >&2
    exit 2
fi
cd "$(dirname "$0")/../../.."
out="$(mktemp -d)"
echo "Isolated MOCK logs: $out"
exec env -i PATH=/usr/bin:/bin HOME="$out" LANG=C.UTF-8 /bin/bash -se -- "$1" "$2" <<'BASH'
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp SKIP_DEFAULT_XML=1 MOVEIT_RUN_AD_MOCK=1
export PYTHONPATH="$PWD/web_control:$PYTHONPATH"
exec python3 -B -m experiments.classroom_prep.dispatch.unified_mock --database "$1" --scenario "$2"
BASH
