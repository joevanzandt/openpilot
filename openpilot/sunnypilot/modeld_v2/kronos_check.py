"""Offroad smoke test. No sockets for camera capture, publication or vehicle control."""
import time

import numpy as np

from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.common.transformations.model import get_warp_matrix
from openpilot.sunnypilot.models import kronos
from openpilot.sunnypilot.models.fetcher import ModelParser


def main():
  params = Params()
  kronos.check_offroad(params)
  from openpilot.sunnypilot.modeld_v2.modeld import ModelState
  from openpilot.sunnypilot.modeld_v2.meta_20hz import Meta20hz
  from openpilot.sunnypilot.modeld_v2.fill_model_msg import PublishState, fill_model_msg, fill_pose_msg
  from openpilot.sunnypilot.modeld_v2.light_frame import get_light_warp_matrix

  candidate, = ModelParser.parse_models({"bundles": [kronos.manifest()]})
  state = ModelState(*kronos.CAMERA, check_bundle=candidate)
  if not state.kronos or not state.adapter.is_native or state.DEV != "QCOM" or state.constants.MODEL_FREQ != 20:
    raise RuntimeError("Expected a native 20 Hz QCOM model")
  state.warmup()
  cameras = DEVICE_CAMERAS["tizi", "ox03c10"]
  rpy = np.zeros(3, dtype=np.float32)
  frames, _, inputs = state.adapter.get_dummy_inputs()
  transforms = {"img": get_warp_matrix(rpy, cameras.narrow_road.intrinsics, False).astype(np.float32),
                "big_img": get_warp_matrix(rpy, cameras.wide_road.intrinsics, True).astype(np.float32),
                "light": get_light_warp_matrix(rpy, cameras.narrow_road.intrinsics)}
  inputs[state.desire_key] = np.zeros(state.constants.DESIRE_LEN, dtype=np.float32)
  inputs["traffic_convention"] = np.array([1., 0.], dtype=np.float32)
  inputs["action_t"] = np.array([.25, .55], dtype=np.float32)
  inputs["lateral_control_params"] = np.array([15., .175], dtype=np.float32)
  if state.road_context is not None:
    sm = messaging.SubMaster(["longitudinalPlanSP", "radarTracks"])
    inputs["speed_limit"] = state.road_context.update(sm).reshape(state.numpy_inputs["speed_limit"].shape)

  # Keep both synthetic images resident for timing. Re-uploading numpy arrays
  # would measure staging copies that the camera's shared buffers don't need.
  for i, pixels in enumerate(frames.values()):
    pixels[:] = np.arange(pixels.size, dtype=np.uint8) + i * 32
  state.run(frames, transforms, inputs)
  previous = log.ModelDataV2.Action()
  publish_state = PublishState()
  samples = []
  for i in range(48):
    kronos.check_offroad(params)
    start = time.monotonic()
    output = state.run({}, transforms, inputs)
    elapsed = time.monotonic() - start
    if i >= 8:
      samples.append(elapsed)
    if output is None or output["plan"].shape != (1, 33, 15) or output["lead"].shape != (1, 3, 6, 4):
      raise RuntimeError("Unexpected driving plan or lead output")
    if any(not np.isfinite(output[k]).all() for k in ("plan", "lead", "lead_prob", "pose")):
      raise RuntimeError("Non-finite Kronos output")
    action = state.get_action_from_model(output, previous, .25, .55, 15.)
    if not np.isfinite([action.desiredCurvature, action.desiredAcceleration]).all():
      raise RuntimeError("Non-finite Kronos action")
    # Exercise the same packing as modeld, without ever sending the messages.
    fill_model_msg(messaging.new_message("drivingModelData"), messaging.new_message("modelV2"), output,
                   action, publish_state, i, i, i, 0., time.monotonic_ns(), elapsed, True, Meta20hz)
    fill_pose_msg(messaging.new_message("cameraOdometry"), output, i, 0, time.monotonic_ns(), True)
    previous = action
  mean = sum(samples) / len(samples)
  print(f"Kronos 3X synthetic inference, {len(samples)} frames, mean {1000 * mean:.1f} ms, max {1000 * max(samples):.1f} ms", flush=True)
  if mean >= 1. / state.constants.MODEL_FREQ:
    raise RuntimeError("Synthetic inference exceeded the 20 Hz frame budget")


if __name__ == "__main__":
  main()
