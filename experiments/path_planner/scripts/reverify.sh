#!/usr/bin/env bash
# One command for a handed-over map: measure both NavFn modes, then write the approach and stop-yaw tables.
#
#   bash experiments/path_planner/scripts/reverify.sh <scenario.yaml> <output folder> [repeat]
#
# The output folder has to be outside the repository: surveyed maps, waypoints and results stay private.
# PARAMS=<file> overrides the planner/costmap parameters (default: config/navfn_compare_real_draft.yaml).
# ROBOT_RADIUS=<m> overrides the radius subtracted for the body margin (default 0.22).
set -eo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
scenario="${1:?scenario yaml}"
out="${2:?output folder outside the repository}"
repeat="${3:-30}"
params="${PARAMS:-$here/../config/navfn_compare_real_draft.yaml}"
radius="${ROBOT_RADIUS:-0.22}"

mkdir -p "$out"
out="$(cd "$out" && pwd -P)"
repo="$(cd "$here/../../.." && pwd -P)"
case "$out/" in
  "$repo"/*) echo "reverify: $out is inside the repository; choose a folder outside it" >&2; exit 2 ;;
esac

before="$(ls "$out")"
bash "$here/run_planner_only.sh" "$scenario" --params "$params" --run-mode SIM --repeat "$repeat" --warmup 1 \
    --out "$out" --note "planner-only, Gazebo 미사용. reverify.sh"
exp="$(comm -13 <(echo "$before") <(ls "$out") | head -1)"
[ -n "$exp" ] || { echo "reverify: no new result folder in $out" >&2; exit 1; }
python3 "$here/approach_report.py" "$out/$exp" --scenarios "$scenario" --robot-radius "$radius" --svg > /dev/null
python3 "$here/yaw_proposal.py" "$out/$exp" --scenarios "$scenario" > /dev/null
echo "reverify: $out/$exp"
echo "  approach.md        성공률, 계획 거리, 계획 시간, 최소 여유, 마지막 접근 방향, 지점 주변 여유"
echo "  yaw_proposal.md    지점별 정차 방향 제안, HOME 왕복에서 도는 각도"
echo "  summary.md         상자를 둔 쌍(:blocked)의 차단 전후 결과"
