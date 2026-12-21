#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
cd "$(dirname "$0")"
out="$(realpath -m "${1:?需要独立输出目录}")"
mkdir -p "$HOME/robotics-autonomy/log"
exec 9>"$HOME/robotics-autonomy/office.lock"
flock -n 9 || exit 73
mkdir "$out"
export ROS_DOMAIN_ID=84 GZ_PARTITION=office84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_LOG_DIR="$HOME/robotics-autonomy/log/$(basename "$out")"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
python3 office.py "$out"
date -Is > "$out/start"
setsid ros2 launch nav2_bringup tb3_simulation_launch.py use_rviz:=False headless:=True use_sim_time:=True x_pose:=-2.5 y_pose:=0.0 world:="$out/world.sdf" map:="$out/map.yaml" >"$out/launch.log" 2>&1 &
pid=$!
echo "$pid" > "$out/launch.pid"
finish() {
    rc=$?
    trap - EXIT INT TERM
    # setsid 创建专属会话，仅清理本次启动的进程组。僵尸进程不占用文件锁。
    members() {
        ps -eo sid=,pgid=,pid=,stat=,comm= | awk -v p="$pid" '$1==p && $2==p && $4 !~ /^Z/'
    }
    for sig in INT TERM KILL; do
        active="$(members)"
        [[ -n "$active" ]] || break
        printf '%s\n%s\n' "$sig" "$active" >> "$out/cleanup.log"
        kill -s "$sig" -- "-$pid" 2>/dev/null || true
        for n in {1..8}; do
            [[ -n "$(members)" ]] || break
            sleep 1
        done
    done
    if [[ -n "$(members)" ]]; then
        members >> "$out/cleanup.log"
        echo 74 > "$out/exit"
        exit 74
    fi
    wait "$pid" || true
    echo "$rc" > "$out/exit"
    date -Is > "$out/end"
    exit "$rc"
}
trap finish EXIT
trap 'exit 130' INT TERM
sleep 6
timeout -k 5 135 python3 -u navigate.py "$out" --ros-args -p use_sim_time:=true 2>&1 | tee "$out/navigate.log"
