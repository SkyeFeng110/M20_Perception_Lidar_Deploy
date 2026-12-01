#!/usr/bin/env python3
import argparse
from common import board
p = argparse.ArgumentParser(description='Verify serial, MAC and aarch64 architecture')
p.add_argument('role', choices=['aos', 'gos'])
a = p.parse_args()
board(a.role)
print('BOARD_IDENTITY=PASS role=' + a.role)
