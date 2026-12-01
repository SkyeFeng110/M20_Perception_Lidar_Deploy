#!/usr/bin/env python3
import argparse
from common import ROOT, refresh
p = argparse.ArgumentParser(description='Refresh generated release checksums after native validation')
p.add_argument('role', choices=['aos', 'gos'])
a = p.parse_args()
refresh(ROOT / a.role)
