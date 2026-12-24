#!/bin/bash
# run_unified_mock.sh 와 같은 격리 환경으로 stale_unified.py 실행. 사용: stale_unified.sh REPO /abs/a.sqlite scenario
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"   # bash -s 안에서는 $0 이 bash 라 여기서 정해 넘긴다
cd "$1"; out="$(mktemp -d)"; echo "logs $out"
exec env -i PATH=/usr/bin:/bin HOME="$out" LANG=C.UTF-8 /bin/bash -se -- "$1" "$2" "$3" "$here" <<'BASH'
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp SKIP_DEFAULT_XML=1 MOVEIT_RUN_AD_MOCK=1
export PYTHONPATH="$PWD/web_control:$PYTHONPATH"
exec python3 -B "$4/stale_unified.py" "$1" "$2" "$3"
BASH
