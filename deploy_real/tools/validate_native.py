#!/usr/bin/env python3
"""Exercise production policy, state machine and registration without hardware factories."""
import argparse
import json
import os
from pathlib import Path
import subprocess
from common import ROOT, sha

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('role', choices=['aos', 'gos'])
a = p.parse_args()
release = ROOT / a.role
fixtures = ROOT / 'tests/fixtures'
output = ROOT / 'artifacts' / (a.role + '_no_motor')
output.mkdir(parents=True, exist_ok=True)
env = dict(os.environ, ROS_DOMAIN_ID='119', ROS_LOCALHOST_ONLY='1',
           RMW_IMPLEMENTATION='rmw_fastrtps_cpp', OMP_NUM_THREADS='1',
           OPENBLAS_NUM_THREADS='1', MKL_NUM_THREADS='1')
tests = []
if a.role == 'aos':
    binary = release / 'build/m20_sdk_deploy'
    model = release / 'policy/model.onnx'
    env.update(M20_POLICY_PATH=str(model), M20_V11_FEATURE_CONTRACT='v11_signed_edges_v2',
               M20_ZERO_CMD_WHEEL_STOP='0', M20_ALIGNMENT_MODEL_SHA256=sha(model))
    env['LD_LIBRARY_PATH'] = ':'.join([str(release / 'src/M20_sdk_deploy/third_party/onnxruntime/arm/lib'),
                                      str(release / 'install/drdds/lib'), env.get('LD_LIBRARY_PATH', '')])
    tests = [[binary / name] for name in ('perception_grace_test', 'grace_flat_scan_test',
                                         'r1_epoch_time_test', 'gamepad_parse_test',
                                         'staircase_packet_test', 'v11_observation_store_test')]
    tests += [[binary / 'perception_grace_incident_replay', fixtures / 'incident_packets.jsonl'],
              [binary / 'flat_reach_math_test', fixtures / 'flat_reach_fixture_70395_native120.txt'],
              [binary / 'flat_reach_runner_test', model, fixtures / 'flat_reach_fixture_70395_native120.txt'],
              [binary / 'native_contract_replay', model, fixtures / 'native_fixture_70395_native120.txt'],
              [binary / 'policy_smoke_test', model], [binary / 'policy_bundle_fixture', model]]
    for case in ('ascent', 'descent', 'flat', 'recovery', 'hard_fault'):
        tests.append([binary / 'perception_grace_worker_test', case, model])
    for case in ('expire_commit', 'expire_selection', 'expire_run', 'fault_recovery', 'publisher_expire', 'publisher_fault'):
        tests.append([binary / 'policy_bundle_worker_test', case, model])
    trace = output / 'alignment.jsonl'
    # These are generated fixtures, never robot recordings.
    for path in (trace, Path(str(trace) + '.paired.jsonl')):
        if path.exists():
            path.unlink()
    tests += [[binary / 'policy_alignment_bundle_fixture', model, trace],
              [binary / 'policy_alignment_check', trace, str(trace) + '.paired.jsonl', model]]
    for case in ('rl_lie_key', 'idle_lie_key', 'rl_reverse_damping', 'rl_source_expiry', 'rl_explicit_recovery'):
        tests.append([binary / 'staircase_fsm_no_motor_test', case, fixtures / 'fsm_fixture.json', output / (case + '.json')])
else:
    cpp = release / 'runtime/source/tools/gos_stairdetector_6d/cpp'
    includes = ['-I/usr/include/eigen3', '-I' + str(cpp),
                '-I' + str(release / 'runtime/source/src/M20_sdk_deploy/include/utils')]
    for name in ('registration_common_roi_test', 'registration_overlap_test', 'registration_motion_test', 'registration_recovery_test'):
        exe = output / name
        subprocess.run(['g++', '-std=c++17', '-O2', '-ffp-contract=off', '-pthread', *includes,
                        str(cpp / (name + '.cpp')), '-o', str(exe)], check=True)
        tests.append([exe] + ([fixtures / 'scene.json', fixtures / 'trigger.json', fixtures / 'previous.json']
                             if name == 'registration_common_roi_test' else []))
    tests += [[release / 'build/height_grid_reader' / name] for name in ('model_height_grid_test', 'height_grid_contract_test')]
with (output / 'validation.log').open('w') as log:
    for test in tests:
        command = list(map(str, test))
        log.write('$ ' + ' '.join(command) + '\n')
        log.flush()
        subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT, timeout=120, check=True)
print(json.dumps({'role': a.role, 'no_motor_checks': len(tests), 'passed': True}))
