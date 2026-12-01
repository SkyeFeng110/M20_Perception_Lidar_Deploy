#!/usr/bin/env python3
"""Invalidate readiness before a rebuild; install validated native artifacts afterward."""
import argparse
import json
import shutil
from common import ROOT, sha
p = argparse.ArgumentParser(description=__doc__)
p.add_argument('role', choices=['aos', 'gos'])
p.add_argument('state', choices=['begin', 'complete'])
a = p.parse_args()
release = ROOT / a.role
path = release / (a.role.upper() + '_RELEASE_MANIFEST.json')
data = json.loads(path.read_text()) if path.exists() else {}
data.update(native_rebuild_required=True, offline_validation_complete=False)
if a.state == 'complete':
    if a.role == 'aos':
        binary = release / 'install/m20_sdk_deploy/lib/m20_sdk_deploy'
        binary.mkdir(parents=True, exist_ok=True)
        for name in ('rl_deploy', 'policy_smoke_test', 'staircase_observation_probe', 'gamepad_packet_tap_test'):
            shutil.copy2(release / 'build/m20_sdk_deploy' / name, binary / name)
        for name, folder in [('m20_deploy', 'native_tools'), ('m20_deployment_probe', 'runtime_probe')]:
            (release / folder).mkdir(exist_ok=True)
            shutil.copy2(release / 'build/native_tools' / name, release / folder / name)
        data['aos_elf_sha256'] = sha(binary / 'rl_deploy')
    else:
        binary = release / 'runtime/build'
        binary.mkdir(parents=True, exist_ok=True)
        for name in ('gos6d_reader', 'gos6d_sender'):
            shutil.copy2(release / 'build/height_grid_reader' / name, binary / name)
        shutil.copy2(release / 'build/registration/gos6d_registration', binary / 'gos6d_registration')
    data.update(native_rebuild_required=False, offline_validation_complete=True)
path.write_text(json.dumps(data, indent=2) + '\n')
