#!/usr/bin/env bash
# Run from the unzipped review folder. All output and Git objects stay in a new private directory.
set -euo pipefail
umask 077
here="$(cd "$(dirname "$0")" && pwd)"
for tool in git tar make g++ python3; do command -v "$tool" >/dev/null; done
python3 -c 'import pytest'
kit="${MOVEIT_KIT:-$HOME/moveit-opencr-test}"
export TB3_SOURCE="$kit/turtlebot3/turtlebot3_node"
test -d "$TB3_SOURCE" && test -f "$kit/DynamixelSDK/c++/build/linux64/Makefile" || { echo 'OpenCR PTY SDK 소스 폴더를 확인하세요.'; exit 2; }
out=$(mktemp -d "$HOME/moveit-pty-review.XXXXXX")
echo "결과 폴더 $out"
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 DXL_CPP="$out/sdk"
unset PYTHONPATH GIT_DIR GIT_WORK_TREE GIT_INDEX_FILE
cp -R "$kit/DynamixelSDK/c++" "$DXL_CPP"
make -B -C "$DXL_CPP/build/linux64" -j2 > "$out/build.log" 2>&1
git init -q --bare "$out/source.git"
cd "$out/source.git"
for sha in 0848892fe1fe72375dba8cd1505d834ad6d1dd0e e0d391ebf686247ee7086b9a2b342416b4c2bc4e; do
  git fetch -q --no-tags --depth=1 "${MOVEIT_SOURCE:-https://github.com/waterhyunsu/SMART-LOGISTICS-AMR.git}" "$sha"
  git cat-file -e "$sha^{commit}"
done
rc=0
for pair in "68 0848892" "72 e0d391e"; do
  read -r v sha <<< "$pair"
  mkdir "$out/$v"
  git archive "$sha" experiments/command_watchdog | tar -xf - -C "$out/$v"
  (cd "$out/$v" && python3 -m pytest -q -p no:cacheprovider experiments/command_watchdog/opencr --junitxml="$out/$v.xml") > "$out/$v.log" 2>&1 || rc=1
  tail -n 2 "$out/$v.log"
  for part in session driver_cycle; do
    g++ -std=c++17 -Wall -Wextra -Werror -pedantic -fsanitize=undefined -fno-sanitize-recover=all \
      "$out/$v/experiments/command_watchdog/continuous/${part}_test.cpp" -o "$out/$v-$part"
    "$out/$v-$part" || rc=1
  done
done
for pair in "compare_pty paired" "replay_delays replay" "reconnect_held retained"; do
  read -r name file <<< "$pair"
  python3 -B "$here/$name.py" "$out/$file.csv" || rc=1
done
echo "CHECK 또는 실행 오류가 있으면 종료 코드 1입니다. 원본과 이번 결과를 각각 보존하세요."
echo "$out"
exit "$rc"
