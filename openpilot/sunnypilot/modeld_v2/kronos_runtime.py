"""Loaded only for the pinned 3X Kronos experiment. Based on sunnypilot 81b724e2 (MIT)."""
import os

import numpy as np
from tinygrad.tensor import Tensor

from openpilot.common.basedir import BASEDIR
from openpilot.common.hardware import HARDWARE
from openpilot.common.hardware.hw import Paths
from openpilot.sunnypilot.modeld_v2.frame_fusion import frame_part
from openpilot.sunnypilot.modeld_v2.helpers import load_model, read_parts
from openpilot.sunnypilot.modeld_v2.model_adapters import NativeTinygradAdapter
from openpilot.sunnypilot.modeld_v2.speed_limit_input import SpeedLimitInput
from openpilot.sunnypilot.models import kronos
from openpilot.sunnypilot.models.helpers import _bundle_is_valid_locally


def fuse_kronos(parts, extras):
  if "input_specs" not in extras or extras["metadata"]["metadata"].get("view") != "foveated":
    raise ValueError("Expected native foveated Kronos model")
  warp = os.path.join(Paths.model_root(), kronos.WARP_FILE)
  kronos.check_warp(extras, read_parts(warp)[0]["run"][0])
  light = os.path.join(BASEDIR, "openpilot/sunnypilot/modeld_v2/models/driving_lightwarp_1928x1208_tinygrad.pkl")
  return frame_part(warp, parts, extras, light_warp_path=light)


class KronosAdapter(NativeTinygradAdapter):
  def __init__(self, path, bundle, cam_w, cam_h, chestnut):
    kronos.check_bundle(bundle, HARDWARE.get_device_type(), (cam_w, cam_h), chestnut)
    if path != os.path.join(Paths.model_root(), kronos.MODEL_FILE) or not _bundle_is_valid_locally(bundle):
      raise ValueError("Kronos model or camera transform failed verification")
    jits = load_model(path, extend=fuse_kronos)
    super().__init__(jits, cam_w, cam_h, "QCOM", "QCOM", "QCOM")
    self.action_curvature_speed = kronos.curvature_speed(self.vision_output_slices)
    self.road_context = SpeedLimitInput(self.numpy_inputs['speed_limit'].size) if 'speed_limit' in self.numpy_inputs else None

    # The normal adapter aliases each next-state output to its input. Give
    # this build its own second set of buffers, as in the upstream runtime.
    for name, next_name in self.state_pairs.items():
      shape, dtype, device = jits['output_specs'][next_name]
      if tuple(shape) != tuple(self.input_shapes[name][0]) or np.dtype(dtype) != self.input_shapes[name][1] or device != self.model_device:
        raise ValueError(f"Incompatible recurrent state {name}")
      self.outputs[next_name] = Tensor(np.zeros(shape, dtype=dtype), device=device).realize()

  def run(self):
    if 'fidx' in self.numpy_inputs:
      self.numpy_inputs['fidx'].fill(3.0)  # build 952 default
    result = super().run()
    for name, next_name in self.state_pairs.items():
      self.input_queues[name], self.outputs[next_name] = self.outputs[next_name], self.input_queues[name]
    return result
