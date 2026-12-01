#!/usr/bin/env bash
# Rebuild registration, height-grid reader, sender, messages and supervisor.
set -euo pipefail
m20_tools="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
m20_root="$(cd "$m20_tools/.." && pwd)"
m20_release="$m20_root/gos"
m20_cpp="$m20_release/runtime/source/tools/gos_stairdetector_6d/cpp"
python3 "$m20_tools/check_board.py" gos
test -r /opt/ros/foxy/setup.bash
set +u
source /opt/ros/foxy/setup.bash
set -u
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
mkdir -p "$m20_release/build" "$m20_root/artifacts"
python3 "$m20_tools/mark_build.py" gos begin
cmake -S "$m20_release/messages/staircase_msgs" -B "$m20_release/build/staircase_msgs" \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$m20_release/install/staircase_msgs"
nice -n 19 prlimit --as=4294967296 -- cmake --build "$m20_release/build/staircase_msgs" --parallel 1
cmake --install "$m20_release/build/staircase_msgs"
export CMAKE_PREFIX_PATH="$m20_release/install/staircase_msgs:${CMAKE_PREFIX_PATH:-}"
export AMENT_PREFIX_PATH="$m20_release/install/staircase_msgs:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$m20_release/install/staircase_msgs/lib:${LD_LIBRARY_PATH:-}"
for m20_kind in height_grid_reader registration; do
  cmake -S "$m20_cpp/${m20_kind}_build" -B "$m20_release/build/$m20_kind" \
    -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O2 -DNDEBUG -ffp-contract=off'
done
nice -n 19 prlimit --as=4294967296 -- cmake --build "$m20_release/build/height_grid_reader" \
  --parallel 1 --target reader_height_grid sender model_height_grid_test height_grid_contract_test
nice -n 19 prlimit --as=4294967296 -- cmake --build "$m20_release/build/registration" --parallel 1 --target gos6d_registration
nice -n 19 prlimit --as=4294967296 -- g++ -std=c++17 -O2 -pthread \
  -I"$m20_release/native_tools" "$m20_release/native_tools/gos_only_main.cpp" \
  -ldl -o "$m20_release/native_tools/m20_deploy"
python3 "$m20_tools/validate_native.py" gos
python3 "$m20_tools/mark_build.py" gos complete
python3 "$m20_tools/release_hashes.py" gos
echo 'GOS_BUILD=PASS no_motor_commands'
