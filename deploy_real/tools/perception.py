#!/usr/bin/env python3
"""Launch the integrated raw relay and GOS perception sessions on their respective boards."""
import argparse
import json
import os
from pathlib import Path
import shlex
import subprocess
from datetime import datetime
from common import ROOT, board

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('role', choices=['aos', 'gos'])
a = p.parse_args()
expected = board(a.role)
config = json.loads((ROOT / 'config/boards.json').read_text())
if os.geteuid() != 0:
    raise SystemExit('Run from a board-local root tmux session')
# Keep continuous operation subject to the original board-local tmux gate.
if not os.environ.get('TMUX'):
    raise SystemExit('Enter a board-local root tmux session first')
for proc in Path('/proc').glob('[0-9]*/cmdline'):
    try:
        args = proc.read_bytes().split(b'\0')
    except OSError:
        continue
    if len(args) > 1 and args[1].endswith((b'/relay_lidar_packets.py', b'/run_lidar_source.py', b'/bridge_lio_qos.py')):
        raise SystemExit('Existing sensor helpers must be stopped before starting this copy')
    if a.role == 'gos' and args and args[0].endswith((b'/gos6d_sender', b'/gos6d_reader', b'/gos6d_registration')):
        raise SystemExit('Existing GOS workers must be stopped before starting this copy')
artifacts = ROOT / 'artifacts'
artifacts.mkdir(exist_ok=True)
stamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
sensor = ROOT / 'sensors' / a.role
network = config['network']
def launch(name, argv, ros=False):
    session = 'm20_' + name
    if subprocess.run(['tmux', 'has-session', '-t', session], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0:
        raise SystemExit('Session already exists: ' + session)
    prefix = 'source /opt/ros/foxy/setup.bash; ' if ros else ''
    if ros:
        prefix += 'export FASTRTPS_DEFAULT_PROFILES_FILE=' + shlex.quote(str(ROOT / 'gos/stage/direct_udp.xml')) + '; '
    command = prefix + 'exec ' + ' '.join(shlex.quote(str(v)) for v in argv)
    command += ' > ' + shlex.quote(str(artifacts / (name + '_' + stamp + '.log'))) + ' 2>&1'
    subprocess.run(['tmux', 'new-session', '-d', '-s', session, 'bash -c ' + shlex.quote(command)], check=True)
    print('TMUX=' + session)
if a.role == 'aos':
    launch('raw', ['python3', sensor / 'relay_lidar_packets.py', '--expected-mac', expected['mac'],
         '--expected-serial', expected['serial'], '--sensor-interface', network['sensor_interface'],
         '--board-interface', network['board_interface'], '--source-address', network['lidar_address'],
         '--source-mac', network['lidar_mac'], '--destination', config['gos']['address'],
         '--destination-mac', config['gos']['mac'], '--seconds', '0', '--output', artifacts / ('raw_' + stamp)])
else:
    subprocess.run(['python3', str(ROOT / 'tools/check_release.py'), 'gos'], check=True)
    launch('front', ['python3', sensor / 'run_lidar_source.py', '--expected-mac', expected['mac'],
         '--expected-serial', expected['serial'], '--sensor-interface', network['gos_interface'],
         '--dds-interface', 'lo', '--relay-input', '--seconds', '0', '--output', artifacts / ('source_' + stamp)], ros=True)
    launch('qos', ['python3', sensor / 'bridge_lio_qos.py', '--seconds', '0', '--output', artifacts / ('qos_' + stamp + '.json')], ros=True)
    output = artifacts / ('perception_' + stamp)
    launch('gos', [ROOT / 'gos/native_tools/m20_deploy', 'gos-run', '--runtime', ROOT / 'gos/runtime',
         '--stage', ROOT / 'gos/stage', '--output', output, '--expected-mac', expected['mac'],
         '--seconds', '0', '--diagnostics', 'off', '--acceptance', 'off'])
    (artifacts / 'perception_session.json').write_text(json.dumps({'output': str(output), 'tmux': 'm20_gos'}, indent=2) + '\n')
