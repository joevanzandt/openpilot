"""Offline tests. No network, persistent params, camera or vehicle required."""
import asyncio
import os
import tempfile
import unittest
from unittest import mock

from openpilot.sunnypilot.models import fetcher, kronos, manager
from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS, _bundle_artifacts


def candidate():
  bundle, = fetcher.ModelParser.parse_models({"bundles": [kronos.manifest()]})
  return bundle


class TestKronos(unittest.TestCase):
  def setUp(self):
    self.bundle = candidate()

  def test_catalog(self):
    current = mock.Mock(internalName="other", ref="other")
    with mock.patch.object(fetcher.HARDWARE, "get_device_type", return_value="tizi"):
      self.assertEqual(fetcher._device_bundles("qcom", []), [])
      self.assertEqual(fetcher._device_bundles("chestnut", [current]), [current])
      bundles = fetcher._device_bundles("qcom", [current, self.bundle])
      self.assertEqual([b.ref for b in bundles], ["other", kronos.REF])
      self.assertEqual(_bundle_artifacts(bundles[1]), [(kronos.MODEL_FILE, kronos.MODEL_HASH), (kronos.WARP_FILE, kronos.WARP_HASH)])
    with mock.patch.object(fetcher.HARDWARE, "get_device_type", return_value="mici"):
      self.assertEqual(fetcher._device_bundles("qcom", [current]), [current])
    with mock.patch.object(fetcher.HARDWARE, "get_device_type", side_effect=OSError("device unavailable")):
      self.assertEqual(fetcher._device_bundles("qcom", [current]), [current])

  def test_requires_matching_bundle(self):
    kronos.check_bundle(self.bundle, "tizi", kronos.CAMERA, False)
    for device, camera, big in [("mici", kronos.CAMERA, False), ("tizi", (1344, 760), False), ("tizi", kronos.CAMERA, True)]:
      with self.assertRaises(ValueError):
        kronos.check_bundle(self.bundle, device, camera, big)
    self.bundle.models[1].artifact.downloadUri.sha256 = "0" * 64
    with self.assertRaises(ValueError):
      kronos.check_bundle(self.bundle, "tizi", kronos.CAMERA, False)

  def test_image_size(self):
    warp = {"returns": {"tensors": [{"shape": (2, 6, 176, 256)}]}}
    extras = {"input_specs": {"new_img": ((2, 6, 176, 256), "|u1", "QCOM")}}
    kronos.check_warp(extras, warp)
    warp["returns"]["tensors"][0]["shape"] = (2, 6, 128, 256)
    with self.assertRaises(ValueError):
      kronos.check_warp(extras, warp)

  def test_action_marker(self):
    self.assertIsNone(kronos.curvature_speed({}))
    self.assertEqual(kronos.curvature_speed({"action_curvature_speed": slice(0, 12)}), 12)
    for speed in (0, -1, float("nan"), float("inf")):
      with self.assertRaises(ValueError):
        kronos.curvature_speed({"action_curvature_speed": slice(0, speed)})


class TestKronosSelection(unittest.TestCase):
  def setUp(self):
    self.temp = tempfile.TemporaryDirectory()
    self.addCleanup(self.temp.cleanup)
    self.patches = [mock.patch.object(manager.HARDWARE, "get_device_type", return_value="tizi"),
                    mock.patch.object(manager, "get_active_bundle", return_value=None), mock.patch.dict(os.environ, {"COMBINED_MODEL_PKL": ""})]
    for patch in self.patches:
      patch.start()
      self.addCleanup(patch.stop)
    self.m = manager.ModelManagerSP.__new__(manager.ModelManagerSP)
    self.m.params = mock.Mock()
    self.m.params.get.return_value = kronos.REF
    self.m.params.get_bool.return_value = True
    self.m.chestnut_present = False
    self.m._set_chestnut_alert = mock.Mock()
    self.m._report_status = mock.Mock()
    self.m._process_artifact = mock.AsyncMock()
    self.m._verify_kronos = mock.AsyncMock()

  def select(self):
    asyncio.run(self.m._download_bundle(candidate(), self.temp.name, "qcom"))

  def test_promote_only_after_both_files_and_check(self):
    def during_check():
      self.m.params.put.assert_not_called()
      self.assertEqual([c.args[0].fileName for c in self.m._process_artifact.await_args_list], [kronos.MODEL_FILE, kronos.WARP_FILE])
    self.m._verify_kronos.side_effect = during_check
    self.select()
    self.m._verify_kronos.assert_awaited_once()
    self.m.params.put.assert_called_once_with(ACTIVE_BUNDLE_KEYS["qcom"], mock.ANY, block=True)

  def test_failed_warp(self):
    self.m._process_artifact.side_effect = [None, ValueError("hash mismatch")]
    with self.assertRaises(ValueError):
      self.select()
    self.m._verify_kronos.assert_not_awaited()
    self.m.params.put.assert_not_called()

  def test_failed_gpu_check(self):
    self.m._verify_kronos.side_effect = RuntimeError("incompatible")
    with self.assertRaises(RuntimeError):
      self.select()
    self.m.params.put.assert_not_called()

  def test_parked_only(self):
    self.m.params.get_bool.return_value = False
    with self.assertRaises(RuntimeError):
      self.select()
    self.m._process_artifact.assert_not_awaited()
    self.m.params.put.assert_not_called()

  def test_cancel_or_replace_during_check(self):
    for ref in (None, "different"):
      self.m.params.get.return_value = kronos.REF
      self.m._verify_kronos.side_effect = lambda value=ref: setattr(self.m.params.get, "return_value", value)
      with self.assertRaises(manager.DownloadCancelled):
        self.select()
      self.m.params.put.assert_not_called()
