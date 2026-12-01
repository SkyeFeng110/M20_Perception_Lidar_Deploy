#!/usr/bin/env bash
set -euo pipefail
m20_tools="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
m20_root="$(cd "$m20_tools/.." && pwd)"
m20_mode="${1:?Usage: aos.sh aos-preflight|aos-run}"
case "$m20_mode" in aos-preflight|aos-run) ;; *) exit 2 ;; esac
python3 "$m20_tools/check_board.py" aos
python3 "$m20_tools/check_release.py" aos
m20_mac="$(python3 "$m20_tools/check_release.py" aos --mac)"
export LD_LIBRARY_PATH="$m20_root/aos/src/M20_sdk_deploy/third_party/onnxruntime/arm/lib:${LD_LIBRARY_PATH:-}"
export M20_ZERO_CMD_WHEEL_STOP=0
mkdir -p "$m20_root/artifacts"
exec "$m20_root/aos/native_tools/m20_deploy" "$m20_mode" --release "$m20_root/aos" \
  --probe "$m20_root/aos/runtime_probe/m20_deployment_probe" --expected-mac "$m20_mac"
