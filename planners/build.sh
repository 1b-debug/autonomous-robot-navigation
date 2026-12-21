#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
src=$(cd "$(dirname "$0")" && pwd)
root=${1:-"$HOME/robotics-autonomy/planners"}
mkdir -p "$root"
cd "$root"
cmake -S "$src" -B build -DCMAKE_INSTALL_PREFIX="$PWD/install" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build -j1
cmake --install build
cat > install/setup.bash <<'EOF'
source /opt/ros/jazzy/setup.bash
_indoor_root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export AMENT_PREFIX_PATH="$_indoor_root${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$_indoor_root/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
unset _indoor_root
EOF
source install/setup.bash
ctest --test-dir build --output-on-failure
