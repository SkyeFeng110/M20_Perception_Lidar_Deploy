#!/usr/bin/env bash
set -euo pipefail
m20_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
m20_python="${M20_PYTHON:-python3}"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
"$m20_python" "$m20_root/tools/check_integrity.py"
"$m20_python" "$m20_root/deploy_real/tools/check_model.py"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 "$m20_python" -m pytest -p no:cacheprovider \
  "$m20_root/deploy_mujoco/tests/test_contract.py" -q
m20_build="$(mktemp -d "${TMPDIR:-/tmp}/m20-offline.XXXXXXXX")"
trap 'rm -rf -- "$m20_build"' EXIT
cmake -S "$m20_root/deploy_real/tests" -B "$m20_build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$m20_build" --parallel 2
ctest --test-dir "$m20_build" --output-on-failure
