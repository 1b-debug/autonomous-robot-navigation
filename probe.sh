#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
cd "$(dirname "$0")"
out=$(realpath -m "${1:?输出目录}")
profile=${2:-planar}
scene=${3:-M01}
mkdir -p "$HOME/robotics-autonomy/log"
exec 9>"$HOME/robotics-autonomy/office.lock"
flock -n 9 || exit 73
export GZ_PARTITION=rover84 PYTHONDONTWRITEBYTECODE=1
mkdir "$out"
python3 rover/build.py "$out" --profile "$profile"
python3 scenes.py "$scene" "$out" --robot "$out/rover.sdf" "${@:4}"
gz sdf -k "$out/world.sdf"
setsid gz sim -r -s --seed 17 "$out/world.sdf" > "$out/gz.log" 2>&1 &
sim=$!
observer=
finish(){
    rc=$?
    trap - EXIT INT TERM
    if [ -n "$observer" ]; then kill -TERM "$observer" 2>/dev/null || true; fi
    for sig in INT TERM KILL; do
        kill -s "$sig" -- "-$sim" 2>/dev/null || break
        sleep 2
    done
    wait "$sim" || true
    echo "$rc" > "$out/exit"
    exit "$rc"
}
trap finish EXIT
trap 'exit 130' INT TERM
sleep 3
gz topic -l > "$out/topics"
python3 observe.py "$out" 11 > "$out/observe.log" 2>&1 &
observer=$!
sleep .5
python3 drive_test.py "$out" "$profile"
wait "$observer"
observer=
tail -2 "$out/truth.csv"
