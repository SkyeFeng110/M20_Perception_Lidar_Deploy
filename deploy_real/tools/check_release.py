#!/usr/bin/env python3
import argparse
import json
import subprocess
from common import ROOT, board, sha
p = argparse.ArgumentParser(description='Verify native build readiness and complete release hashes')
p.add_argument('role', choices=['aos', 'gos'])
p.add_argument('--mac', action='store_true')
a = p.parse_args()
expected = board(a.role)
if a.mac:
    print(expected['mac'])
else:
    release = ROOT / a.role
    data = json.loads((release / (a.role.upper() + '_RELEASE_MANIFEST.json')).read_text())
    if data.get('native_rebuild_required') is not False or data.get('offline_validation_complete') is not True:
        raise SystemExit('Build and validate this release first')
    if a.role == 'aos' and sha(release / 'install/m20_sdk_deploy/lib/m20_sdk_deploy/rl_deploy') != data['aos_elf_sha256']:
        raise SystemExit('AOS executable differs from the validated build')
    subprocess.run(['sha256sum', '-c', '--quiet', 'RELEASE_SHA256SUMS'], cwd=release, check=True)
