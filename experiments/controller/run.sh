#!/usr/bin/env bash
# One new world per trial. Source Jazzy and the built workspace first.
set -eu
cd "$(dirname "$0")"
out="${1:?absolute output directory}"
[[ $out = /* ]] || exit 2
mkdir "$out"
for trial in DWB1 RPP1 MPPI1 RPP2 MPPI2 DWB2 MPPI3 DWB3 RPP3 MPPI4 RPP4 DWB4 DWB5 MPPI5 RPP5; do
  echo "$trial"
  {
    git rev-parse HEAD
    git status --porcelain
    echo "scenario=S4-G8-HOME-bend-straight seed=not_set"
    sha256sum profiles.yaml paths.json ../airport_sim/{airport.launch.py,assets/airport.sdf.xacro}
    sha256sum "$(ros2 pkg prefix --share nav2_bringup)/params/nav2_params.yaml"
  } > "$out/$trial.inputs"
  export GZ_PARTITION="moveit_r3_${ROS_DOMAIN_ID}_${trial}_$$"
  setsid -w python3 -u bench.py "${trial%?}" "$out/$trial" >>"$out/run.log" 2>&1
done
