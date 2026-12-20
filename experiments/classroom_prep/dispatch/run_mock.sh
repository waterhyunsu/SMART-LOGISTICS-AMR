#!/bin/bash
# Repository fixtures only. No endpoint, domain or robot parameters.
set -eo pipefail
test_python=/usr/bin/python3
with_web=0
if [[ $# == 1 && "$1" == --with-web ]]; then
    if [[ "$VIRTUAL_ENV" != /* || ! -f "$VIRTUAL_ENV/pyvenv.cfg" || ! -x "$VIRTUAL_ENV/bin/python" ]]; then
        echo 'Activate a test venv with --system-site-packages and web dependencies.' >&2
        exit 2
    fi
    test_python="$VIRTUAL_ENV/bin/python"
    with_web=1
elif (( $# )); then
    echo 'Only --with-web is supported.' >&2
    exit 2
fi
cd "$(dirname "$0")/../../.."
if [[ ! -f ros2_ws/install/local_setup.bash ]]; then
    echo 'Build mission_manager and amr_navigation in ros2_ws first.' >&2
    exit 2
fi
out="$(mktemp -d)"
echo "MOCK evidence: $out"
exec env -i PATH=/usr/bin:/bin HOME="$out" LANG=C.UTF-8 TEST_PYTHON="$test_python" \
    MOVEIT_WEB_TEST="$with_web" /bin/bash -se <<'BASH'
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp SKIP_DEFAULT_XML=1
export MOVEIT_RUN_AD_MOCK=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export PYTHONPATH="$PWD/web_control:$PYTHONPATH"
p=experiments/classroom_sim/2026-12-14/planning
python3 -B experiments/classroom_prep/map/check_map.py "$p/maps/board_detour.yaml" "$p/waypoints.yaml" > "$HOME/d.json"
python3 -B -m experiments.classroom_prep.map.prepare_pair --sim-example "$HOME/pair" > "$HOME/b.json"
python3 -B -m experiments.classroom_prep.map.reconcile --sim-example "$HOME/pair" "$HOME/d.json" > "$HOME/checked.json"
cat "$HOME/checked.json"
"$TEST_PYTHON" -B -m pytest -v -p no:cacheprovider experiments/classroom_prep/dispatch --junitxml="$HOME/mock.xml"
BASH
