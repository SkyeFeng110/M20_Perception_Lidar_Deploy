#!/usr/bin/env python3
"""Verify the portable source snapshot. Run before making local changes or building."""
import hashlib
from pathlib import Path

root = Path(__file__).resolve().parents[1]
count = 0
for line in (root / 'SHA256SUMS').read_text().splitlines():
    expected, relative = line.split('  ', 1)
    path = root / relative
    try:
        path.resolve().relative_to(root)
    except ValueError:
        raise SystemExit('External checksum path: ' + relative)
    if not path.is_file():
        raise SystemExit('Missing file: ' + relative)
    actual = hashlib.sha256(path.read_bytes()).hexdigest()
    if actual != expected:
        raise SystemExit('File changed: ' + relative)
    count += 1
print('SOURCE_INTEGRITY=PASS files=' + str(count))
