#!/usr/bin/env python3
"""Check every Actor tensor and compare checkpoint inference with the bundled ONNX."""
import json
from pathlib import Path
import sys
import numpy as np
import onnx
from onnx import numpy_helper
import onnxruntime as ort
import torch
from common import ROOT, sha

policy = ROOT / 'aos/policy'
checkpoint = policy / 'model_70395_flat_high_speed.pt'
metadata = json.loads((policy / 'trained_metadata.json').read_text())
for path, key in [(checkpoint, 'checkpoint_sha256'),
                  (policy / 'training_params/env.yaml', 'm20_training_config_sha256'),
                  (policy / 'training_params/agent.yaml', 'm20_agent_config_sha256')]:
    if sha(path) != metadata[key]:
        raise SystemExit('Model/configuration hash mismatch: ' + str(path))
if sha(policy / 'model.onnx') != (policy / 'model.onnx.sha256').read_text().split()[0]:
    raise SystemExit('ONNX hash mismatch')
state = torch.load(checkpoint, map_location='cpu', weights_only=True)['actor_state_dict']
model = onnx.load(str(policy / 'model.onnx'))
onnx.checker.check_model(model)
weights = {v.name: numpy_helper.to_array(v) for v in model.graph.initializer}
expected = {str(layer) + '.' + field for layer in (0, 2, 4, 6) for field in ('weight', 'bias')}
if set(weights) != expected:
    raise SystemExit('Unexpected ONNX Actor tensors')
for name in expected:
    np.testing.assert_array_equal(weights[name], state['mlp.' + name].numpy())
torch.set_num_threads(1)
actor = torch.nn.Sequential(torch.nn.Linear(63, 512), torch.nn.ELU(),
                            torch.nn.Linear(512, 256), torch.nn.ELU(),
                            torch.nn.Linear(256, 128), torch.nn.ELU(), torch.nn.Linear(128, 16))
actor.load_state_dict({k[4:]: v for k, v in state.items() if k.startswith('mlp.')}, strict=True)
actor.eval()
options = ort.SessionOptions()
options.intra_op_num_threads = 1
options.inter_op_num_threads = 1
session = ort.InferenceSession(str(policy / 'model.onnx'), sess_options=options, providers=['CPUExecutionProvider'])
observations = np.random.default_rng(70395).normal(size=(128, 63)).astype(np.float32)
with torch.inference_mode():
    reference = actor(torch.from_numpy(observations)).numpy()
actual = np.concatenate([session.run(None, {session.get_inputs()[0].name: row[None]})[0] for row in observations])
np.testing.assert_allclose(actual, reference, rtol=2e-5, atol=2e-5)
print(json.dumps({'checkpoint': 70395, 'actor_tensors_exact': len(expected), 'samples': len(actual),
                  'max_abs_error': float(np.max(np.abs(actual-reference))), 'passed': True}))
