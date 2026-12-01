#!/usr/bin/env bash
set -euo pipefail
m20_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
exec "${M20_PYTHON:-python3}" "$m20_root/src/run.py" "$@"
