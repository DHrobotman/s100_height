#!/usr/bin/env bash
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
if [[ -f "${S100_RUNTIME_ENV:-/opt/runtime/env.bash}" ]]; then
  source "${S100_RUNTIME_ENV:-/opt/runtime/env.bash}"
elif [[ -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
fi
if [[ -d "$PWD/.migration/deps/usr" ]]; then
  export CMAKE_PREFIX_PATH="$PWD/.migration/deps/usr:${CMAKE_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$PWD/.migration/deps/usr/lib:$PWD/.migration/deps/usr/lib/$(gcc -print-multiarch):${LD_LIBRARY_PATH:-}"
fi
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-3}"
export MAKEFLAGS="${MAKEFLAGS:--j4}"
colcon build --base-paths src --symlink-install --packages-select sapphire_ros2 lidar_elevation \
  --cmake-args -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON -DCMAKE_EXE_LINKER_FLAGS=-Wl,--disable-new-dtags -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=${BUILD_TESTING:-OFF} -DSAPPHIRE_ENABLE_LTO=OFF
