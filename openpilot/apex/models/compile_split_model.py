#!/usr/bin/env python3
"""Compile an older split driving model (driving_vision.onnx + driving_policy.onnx) for OP 1.0's modeld.

OP 1.0 runs one graph that takes the newest camera frames and keeps its own history. The 2025 models are two graphs
and left the history to modeld (InputQueues and DrivingModelFrame in openpilot 0.10.1). This puts both graphs and that
history into one artifact with 1.0's interface, so modeld runs it like the built-in model.

scripts/apex-build-model downloads the files and runs this on the comma.
"""
import argparse
import base64
import pickle

import numpy as np
from tinygrad import Context, Device, Tensor, TinyJit, dtypes
from tinygrad.nn.onnx import OnnxRunner

from examples.openpilot.compile_onnx import onnx_metadata
from examples.openpilot.helpers import allocate_inputs, benchmark, dump_pickle, load_pickle

SKIP = 4           # 20 Hz camera, 5 Hz model context
IMG = (6, 128, 256)
CONTEXT = 25       # 5 s of context
FEAT = 512
DESIRE = 8

VISION_INPUTS = {'img': (1, 2 * IMG[0], *IMG[1:]), 'big_img': (1, 2 * IMG[0], *IMG[1:])}
POLICY_INPUTS = {'desire_pulse': (1, CONTEXT, DESIRE), 'traffic_convention': (1, 2), 'features_buffer': (1, CONTEXT, FEAT)}


def output_slices(path) -> tuple[dict[str, slice], int, str]:
  metadata, shapes = onnx_metadata(path)
  return pickle.loads(base64.b64decode(metadata['output_slices'])), shapes['outputs'][1], metadata.get('model_checkpoint', '')


def main() -> None:
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('vision')
  parser.add_argument('policy')
  parser.add_argument('output')
  args = parser.parse_args()

  vision, policy = OnnxRunner(args.vision), OnnxRunner(args.policy)
  for runner, expected in ((vision, VISION_INPUTS), (policy, POLICY_INPUTS)):
    shapes = {k: tuple(v.shape) for k, v in runner.graph_inputs.items()}
    if shapes != expected:
      raise SystemExit(f"not a model this can wrap, its inputs are {shapes}")

  vision_slices, vision_len, vision_ckpt = output_slices(args.vision)
  policy_slices, policy_len, policy_ckpt = output_slices(args.policy)
  slices = {k: s for k, s in vision_slices.items() if k != 'pad'}
  slices |= {k: slice(s.start + vision_len, (policy_len if s.stop is None else s.stop) + vision_len)
             for k, s in policy_slices.items() if k != 'pad'}
  hidden = vision_slices['hidden_state']

  dev = Device.DEFAULT
  specs = {
    'new_img': ((2, *IMG), 'uint8', dev),
    'desire': ((DESIRE,), 'float32', dev),
    'traffic_convention': ((1, 2), 'float32', dev),
    'action_t': ((1, 2), 'float32', dev),
    'state_img_q': ((2, SKIP + 1, *IMG), 'uint8', dev),
    'state_desire_q': ((CONTEXT * SKIP, DESIRE), 'float32', dev),
    'state_feat_q': ((CONTEXT * SKIP, FEAT), 'float32', dev),
  }
  output_specs = {'outputs': ((1, vision_len + policy_len), 'float32', dev)} | \
                 {f'next_{k}': v for k, v in specs.items() if k.startswith('state_')}

  def forward(new_img, desire, traffic_convention, action_t, state_img_q, state_desire_q, state_feat_q):
    img_q = state_img_q[:, 1:].cat(new_img.unsqueeze(1), dim=1)
    # the frame from 0.2 s ago and the current one
    img, big_img = (img_q[i, 0].cat(img_q[i, -1], dim=0).unsqueeze(0) for i in range(2))
    vis = vision({'img': img, 'big_img': big_img})['outputs'].cast(dtypes.float32).contiguous()

    feat_q = state_feat_q[1:].cat(vis[:, hidden].reshape(1, FEAT), dim=0)
    desire_q = state_desire_q[1:].cat(desire.reshape(1, DESIRE), dim=0)
    pol = policy({
      'desire_pulse': desire_q.reshape(CONTEXT, SKIP, DESIRE).max(axis=1).unsqueeze(0).cast(dtypes.half),
      'features_buffer': feat_q[SKIP - 1::SKIP].unsqueeze(0).cast(dtypes.half),
      'traffic_convention': traffic_convention.cast(dtypes.half),
    })['outputs'].cast(dtypes.float32)
    # modeld always passes action_t, this model has no use for it
    out = vis.cat(pol, dim=1) + (action_t.sum() * 0)
    return {'outputs': out, 'next_state_img_q': img_q, 'next_state_desire_q': desire_q, 'next_state_feat_q': feat_q}

  def make_inputs(seed):
    rng = np.random.default_rng(seed)

    def initialize(arrays):
      for v in arrays.values():
        v[...] = rng.integers(0, 256, v.shape, dtype=np.uint8) if v.dtype == np.uint8 else rng.standard_normal(v.shape)
    return allocate_inputs(specs, initialize) | {'output_buffers': allocate_inputs(output_specs)}

  @TinyJit(prune=True)
  def run(output_buffers, **inputs):
    out = forward(**inputs)
    Tensor.realize(*(output_buffers[k].assign(v) for k, v in out.items()))

  inputs = make_inputs(42)
  with Context(DEBUG=1):
    expected = benchmark(run, **inputs)
  for _ in range(2):
    np.testing.assert_equal(benchmark(run, **inputs), expected)
  with np.testing.assert_raises(AssertionError):
    np.testing.assert_equal(benchmark(run, **make_inputs(43)), expected)

  dump_pickle({
    'metadata': {
      'metadata': {'output_slices': base64.b64encode(pickle.dumps(slices)).decode(), 'model_checkpoint': f'{vision_ckpt} {policy_ckpt}'},
      'input_shapes': {k: v[0] for k, v in specs.items()}, 'output_shapes': {k: v[0] for k, v in output_specs.items()},
    },
    'run': run, 'input_specs': specs, 'output_specs': output_specs,
  }, args.output)

  loaded = load_pickle(args.output, out_of_band=True)
  np.testing.assert_equal(benchmark(loaded['run'], **make_inputs(42)), expected)
  for i in range(5):
    benchmark(loaded['run'], cb=lambda t, i=i: print(f"  [{i}] {t * 1e3:.1f} ms"), **inputs)


if __name__ == '__main__':
  main()
