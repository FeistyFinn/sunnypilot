"""
Copyright (c) 2026-, Zeph Leggett.

Adapted from zoompilot (github.com/zoompilot/zoompilot, openpilot/sunnypilot/jetlink_adapter/tests/test_tinygrad.py@48fb2d7) by this fork.
Licensed under the MIT License; the full permission notice is in NOTICE.md in the root directory.

The small model's reset at a hand-back, on this fork's tinygrad: after the big model drove, the small model drives on
from a zeroed history, cleared in place on the buffers its JIT captured (nothing allocated or compiled on the failure
frame). Stock modeld swaps each recurrent state with its next_ output after every frame (openpilot #39534), so the
reset must zero both buffers of each pair: one captured before the first frame zeroes the wrong one after an odd
number of frames, and the small model would drive on a history as stale as the big model's whole stint.
"""
import ast
import os
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from tinygrad import Context, Tensor

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot import jetlink_adapter

ROOT = Path(__file__).resolve().parents[4]
# what the adapter's small_reset reads of stock modeld's ModelState
READ = ('input_queues', 'state_pairs', 'packed_input', 'outputs', 'prev_desire')


def state(*shape, dtype=np.float32):
  return Tensor(np.zeros(shape, dtype=dtype)).contiguous().realize()


def assigned(path: Path, cls: str) -> set[str]:
  """Every self.<attr> a class of `path` assigns."""
  tree = ast.parse(path.read_text())
  node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls)
  return {n.attr for n in ast.walk(node) if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Store)
          and isinstance(n.value, ast.Name) and n.value.id == 'self'}


def small_reset(model):
  """The reset of `model`, captured as jetlink does before the frame loop: the adapter's, else jetlink's own."""
  from jetlink.openpilot.warp import prepare_reset
  return jetlink_adapter.adapter().small_reset(model) or prepare_reset(model)


def stock_model(outputs: bool):
  """Stock modeld's ModelState as small_reset sees it: two recurrent states and their next_ outputs, as separate
  buffers (#39534), a desire queue that is not a state, the packed host upload and the desire edge."""
  queues = {'state_img_q': state(5, 6, 2, 4, dtype=np.uint8), 'state_feat_q': state(8, 1, 16)}
  pairs = {name: f'next_{name}' for name in queues}
  model = SimpleNamespace(input_queues={**queues, 'desire': state(8)}, state_pairs=pairs, packed_input=np.ones(64, np.uint8),
                          prev_desire=np.ones(8))
  if outputs:
    model.outputs = {pairs[name]: state(*q.shape, dtype=q.numpy().dtype) for name, q in queues.items()}
  return model


def swap(model) -> None:
  # stock modeld after each frame (modeld.py ModelState.run): the state it wrote becomes the one the next frame reads
  for name, next_name in model.state_pairs.items():
    model.input_queues[name], model.outputs[next_name] = model.outputs[next_name], model.input_queues[name]


class TestSmallReset(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    if sys.platform == 'darwin' and 'HCQ_RUNTIME_DEV' not in os.environ:
      # as modeld's SConscript compiles on a Mac: Apple's clang for tinygrad's CPU helper runtime, no libLLVM.
      # A ContextVar is the process's, so it is put back after the test
      self.enterContext(Context(HCQ_RUNTIME_DEV='CPU:CLANG'))

  def test_stock_modelds_swapped_state_clears_whichever_buffer_is_read(self):
    # a reset captured before the first frame must clear the pair, after an even and an odd number of frames alike
    model = stock_model(outputs=True)
    reset = small_reset(model)
    checked = set()
    for frames in range(1, 5):
      swap(model)
      for name, next_name in model.state_pairs.items():
        model.input_queues[name].assign(7).realize()
        model.outputs[next_name].assign(7).realize()
      model.packed_input.fill(1)
      model.prev_desire.fill(1)
      reset()
      for name, next_name in model.state_pairs.items():
        np.testing.assert_array_equal(model.input_queues[name].numpy(), 0, err_msg=f'{name} after {frames} frames')
        np.testing.assert_array_equal(model.outputs[next_name].numpy(), 0, err_msg=f'{next_name} after {frames} frames')
      np.testing.assert_array_equal(model.packed_input, 0)
      np.testing.assert_array_equal(model.prev_desire, 0)
      checked.add(frames % 2)
    self.assertEqual(checked, {0, 1})

  def test_the_reset_keeps_every_buffers_identity(self):
    # the small model's JIT is linked to its buffers: a reset that made new ones would leave it reading the old
    model = stock_model(outputs=True)
    identities = {**{k: id(v) for k, v in model.input_queues.items()}, **{k: id(v) for k, v in model.outputs.items()}}
    reset = small_reset(model)
    for _ in range(3):
      reset()
      self.assertEqual({**{k: id(v) for k, v in model.input_queues.items()}, **{k: id(v) for k, v in model.outputs.items()}},
                       identities)

  def test_a_model_state_without_outputs_gets_jetlinks_own_reset(self):
    # the layout before #39534, or one this adapter does not know: Stock's reset of the input states
    model = stock_model(outputs=False)
    reset = small_reset(model)
    for name in model.state_pairs:
      model.input_queues[name].assign(7).realize()
    reset()
    for name in model.state_pairs:
      np.testing.assert_array_equal(model.input_queues[name].numpy(), 0)
    np.testing.assert_array_equal(model.packed_input, 0)
    np.testing.assert_array_equal(model.prev_desire, 0)

  def test_it_reads_what_stock_modelds_model_state_has(self):
    # a sync that renames one of these silently drops the reset to Stock's one-half reset, or breaks it
    self.assertLessEqual(set(READ), assigned(ROOT / 'openpilot/selfdrive/modeld/modeld.py', 'ModelState'))
    # and the swap it is written for is still there
    run = (ROOT / 'openpilot/selfdrive/modeld/modeld.py').read_text()
    self.assertTrue('self.input_queues[name], self.outputs[next_name] = self.outputs[next_name], self.input_queues[name]' in run)
