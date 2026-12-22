"""Pinned, optional comma 3X experiment from sunnypilot/sunnypilot#2144.

Weights from sunnypilot-models cf4d3a3a, driving_models_v26.json, QCOM build 952.
The matching camera transform is the LFS object in sunnypilot 81b724e2.
Keep it in the bundle so download, verification and cache cleanup cover both files.
"""
from __future__ import annotations

import math
import os
from urllib.parse import urlsplit

REF = "941e389b490aad1c9a62e2c06925755622f3083f"
NAME = "ALKV1.2"
CAMERA = (1928, 1208)
WARP_SHAPE = (2, 6, 176, 256)  # two 512 x 352 YUV420 images
MODEL_FILE = "driving_alpha_large_kronos_v1_2_december_20_2026_tinygrad.pkl"
MODEL_HASH = "0c2f778dab1c44f2fc927b4bbf1265e4d180efe05bfa3b097789052b27f9ee8c"
MODEL_URL = ("https://huggingface.co/datasets/sunnypilot/sunnypilot_models_v1/resolve/main/models/recompiled1/"
             f"model-Alpha%20large%20Kronos%20v1.2%20%28December%2020%2C%202026%29-952/{MODEL_FILE}")
BUILD_URL = MODEL_URL.replace("/resolve/main/", "/resolve/9800a95e55854e1f4a33c498fa2bbf629cbd1a04/")
WARP_FILE = "driving_foveatedwarp_1928x1208_tinygrad.pkl"
WARP_HASH = "91812fb32ba6a9e33ebe6d5d2c85e84b5cbecdd6c1344115ae82857ae3410254"
WARP_BYTES = 11679360
WARP_URL = f"https://huggingface.co/buckets/sunnypilot/sunnypilot-lfs/resolve/sha256/{WARP_HASH}"
ARTIFACTS = ((MODEL_FILE, MODEL_URL, MODEL_HASH), (WARP_FILE, WARP_URL, WARP_HASH))


def manifest() -> dict:
  return {
    "short_name": NAME, "display_name": "Alpha large Kronos v1.2 (December 20, 2026)",
    "is_20hz": True, "is_big": False, "ref": REF, "environment": "development", "runner": "tinygrad",
    "index": 86, "minimum_selector_version": "21", "generation": "12", "build_time": "2026-12-20T17:57:40Z",
    "overrides": {"folder": "Full frame experiment", "lat": ".0", "long": ".3"},
    "models": [{"type": "chunked", "artifact": {"file_name": name, "download_uri": {"url": url, "sha256": sha}}}
               for name, url, sha in ARTIFACTS],
  }


def is_kronos(bundle) -> bool:
  return getattr(bundle, "ref", None) == REF


def check_bundle(bundle, device: str, camera: tuple[int, int], chestnut: bool) -> None:
  if device != "tizi" or camera != CAMERA or chestnut:
    raise ValueError("Kronos v1.2 requires the comma 3X and its 1928 x 1208 cameras")
  files = tuple((m.artifact.fileName, m.artifact.downloadUri.uri, m.artifact.downloadUri.sha256) for m in bundle.models)
  if not is_kronos(bundle) or files != ARTIFACTS or bundle.generation != 12 or not bundle.is20hz or \
     {o.key: o.value for o in bundle.overrides} != manifest()["overrides"]:
    raise ValueError("Unexpected Kronos v1.2 bundle")


def check_warp(extras: dict, warp: dict) -> None:
  shape, _, device = extras["input_specs"]["new_img"]
  result, = warp["returns"]["tensors"]
  if device != "QCOM" or math.prod(shape) != math.prod(WARP_SHAPE) or tuple(result["shape"]) != WARP_SHAPE:
    raise ValueError("Kronos image input and 3X camera transform do not match")


def curvature_speed(slices: dict) -> float | None:
  # sunnypilot 81b724e2 encodes the fixed action divisor as a slice marker.
  if "action_curvature_speed" not in slices:
    return None
  speed = float(slices["action_curvature_speed"].stop)
  if not math.isfinite(speed) or speed <= 0:
    raise ValueError("Invalid action_curvature_speed marker")
  return speed


def check_offroad(params) -> None:
  if not params.get_bool("IsOffroad") or os.environ.get("COMBINED_MODEL_PKL"):
    raise RuntimeError("Kronos verification requires offroad mode and no model override")


def fetch_warp_from_lfs(path: str) -> None:
  """Mirror the build's lfs.py fallback for objects outside the public bucket."""
  import hashlib
  import tempfile
  import requests

  endpoint = "https://huggingface.co/sunnypilot/sunnypilot-lfs.git/info/lfs/objects/batch"
  media_type = "application/vnd.git-lfs+json"
  body = {"operation": "download", "transfers": ["basic"], "objects": [{"oid": WARP_HASH, "size": WARP_BYTES}]}
  with requests.post(endpoint, headers={"Accept": media_type, "Content-Type": media_type}, json=body, timeout=30) as response:
    response.raise_for_status()
    obj, = response.json()["objects"]
  action = obj["actions"]["download"]
  target = urlsplit(action["href"])
  host = target.hostname or ""
  if obj["oid"] != WARP_HASH or target.scheme != "https" or not (host == "huggingface.co" or host.endswith((".huggingface.co", ".hf.co"))):
    raise ValueError("Unexpected LFS object or host")
  with tempfile.TemporaryDirectory(dir=os.path.dirname(path)) as temp:
    partial = os.path.join(temp, WARP_FILE)
    digest = hashlib.sha256()
    with requests.get(action["href"], headers=action.get("header", {}), stream=True, timeout=30) as response, open(partial, "wb") as file:
      response.raise_for_status()
      for block in response.iter_content(128000):
        if file.tell() + len(block) > WARP_BYTES:
          raise ValueError("Oversized Kronos warp")
        digest.update(block)
        file.write(block)
    if os.path.getsize(partial) != WARP_BYTES or digest.hexdigest() != WARP_HASH:
      raise ValueError("Kronos warp verification failed")
    os.replace(partial, path)
