#!/bin/bash
# Fixed loopback server. Optionally expose all five bundled synthetic stops.
set -eo pipefail
if (( $# < 2 || $# > 3 )) || [[ "$1" != /* || ! "$2" =~ ^(arrive|hold|lost-result)$ ]] ||
   { (( $# == 3 )) && [[ "$3" != --classroom ]]; }; then
    echo 'Use: bash run_unified_mock.sh /absolute/path/to/a.sqlite arrive|hold|lost-result [--classroom]' >&2
    exit 2
fi
cd "$(dirname "$0")/../../.."
# Pass only the interpreter path, never the caller's ROS or Python settings.
mock_python=/usr/bin/python3
if [[ -n "$VIRTUAL_ENV" ]]; then
    if [[ "$VIRTUAL_ENV" != /* || ! -f "$VIRTUAL_ENV/pyvenv.cfg" || ! -x "$VIRTUAL_ENV/bin/python" ]]; then
        echo 'Activate a test venv with --system-site-packages and aiohttp.' >&2
        exit 2
    fi
    mock_python="$VIRTUAL_ENV/bin/python"
fi
out="$(mktemp -d)"
echo "Isolated MOCK logs: $out"
exec env -i PATH=/usr/bin:/bin HOME="$out" LANG=C.UTF-8 MOCK_PYTHON="$mock_python" /bin/bash -se -- "$@" <<'BASH'
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp SKIP_DEFAULT_XML=1 MOVEIT_RUN_AD_MOCK=1
export PYTHONPATH="$PWD/web_control:$PYTHONPATH"
exec "$MOCK_PYTHON" -B -m experiments.classroom_prep.dispatch.unified_mock --database "$1" --scenario "$2" "${@:3}"
BASH
