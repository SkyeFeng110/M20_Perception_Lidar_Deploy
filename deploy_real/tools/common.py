"""Paths, board identity and release hashes; Python 3.8+ on ROS Foxy boards."""
import hashlib
import json
from pathlib import Path
import platform

ROOT = Path(__file__).resolve().parents[1]

def sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            value.update(block)
    return value.hexdigest()

def board(role):
    expected = json.loads((ROOT / 'config/boards.json').read_text())[role]
    path = Path('/sys/firmware/devicetree/base/serial-number')
    serial = path.read_bytes().rstrip(b'\0').decode() if path.exists() else ''
    macs = {p.read_text().strip().lower() for p in Path('/sys/class/net').glob('*/address')}
    if platform.machine() != 'aarch64' or serial != expected['serial'] or expected['mac'].lower() not in macs:
        raise SystemExit(role.upper() + ' board identity mismatch; verify config/boards.json')
    return expected

def refresh(release):
    release = Path(release)
    rows = []
    for path in sorted(release.rglob('*')):
        rel = path.relative_to(release)
        if rel.parts[0] == 'build' or any(part in ('artifacts', '__pycache__', '.runtime', 'incidents', 'log') for part in rel.parts):
            continue
        if path.name == 'RELEASE_SHA256SUMS' or path.name.startswith('.') or not path.is_file():
            continue
        rows.append(sha(path) + '  ' + rel.as_posix() + '\n')
    (release / 'RELEASE_SHA256SUMS').write_text(''.join(rows))
