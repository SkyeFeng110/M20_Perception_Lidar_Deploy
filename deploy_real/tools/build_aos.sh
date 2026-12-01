#!/usr/bin/env bash
# Native AOS compilation and no-motor validation; never launches rl_deploy.
set -euo pipefail
m20_tools="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
m20_root="$(cd "$m20_tools/.." && pwd)"
m20_release="$m20_root/aos"
python3 "$m20_tools/check_board.py" aos
test -r /opt/ros/foxy/setup.bash
# ROS Foxy setup scripts may read unset environment variables.
set +u
source /opt/ros/foxy/setup.bash
set -u
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
mkdir -p "$m20_root/artifacts" "$m20_release/build"
# Invalidate previous readiness before making any build changes.
python3 "$m20_tools/mark_build.py" aos begin
cmake -S "$m20_release/src/drdds" -B "$m20_release/build/drdds" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$m20_release/install/drdds"
nice -n 19 prlimit --as=4294967296 -- cmake --build "$m20_release/build/drdds" --parallel 1
cmake --install "$m20_release/build/drdds"
export CMAKE_PREFIX_PATH="$m20_release/install/drdds:${CMAKE_PREFIX_PATH:-}"
export AMENT_PREFIX_PATH="$m20_release/install/drdds:${AMENT_PREFIX_PATH:-}"
cmake -S "$m20_release/src/M20_sdk_deploy" -B "$m20_release/build/m20_sdk_deploy" \
  -DBUILD_PLATFORM=arm -DM20_GOS_ONLY_CONTROL=ON -DBUILD_LEGACY_V11_BRIDGES=OFF \
  -DBUILD_REALSENSE_DEPTH_SOURCE=OFF -DCMAKE_BUILD_TYPE=Release \
  '-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG -ffp-contract=off' \
  -DCMAKE_INSTALL_PREFIX="$m20_release/install/m20_sdk_deploy"
nice -n 19 prlimit --as=4294967296 -- cmake --build "$m20_release/build/m20_sdk_deploy" --parallel 1 --target deployment_bundle
cmake -S "$m20_release/tools/deploy_cpp" -B "$m20_release/build/native_tools" \
  -DBUILD_TESTING=ON -DM20_BUILD_DEPLOYMENT_PROBE=ON
nice -n 19 prlimit --as=4294967296 -- cmake --build "$m20_release/build/native_tools" --parallel 1 \
  --target m20_deploy m20_deployment_probe m20_gos_resources_test m20_capture_window_test m20_probe_discovery_test m20_deploy_test
ctest --test-dir "$m20_release/build/native_tools" --output-on-failure
python3 "$m20_tools/validate_native.py" aos
python3 "$m20_tools/mark_build.py" aos complete
python3 "$m20_tools/release_hashes.py" aos
echo 'AOS_BUILD=PASS no_motor_commands controller_not_started'
