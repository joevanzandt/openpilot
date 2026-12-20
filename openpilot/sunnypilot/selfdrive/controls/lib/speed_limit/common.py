"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.sunnypilot import IntEnumBase


class Policy(IntEnumBase):
  car_state_only = 0
  map_data_only = 1
  car_state_priority = 2
  map_data_priority = 3
  combined = 4


class OffsetType(IntEnumBase):
  off = 0
  fixed = 1
  percentage = 2


class Mode(IntEnumBase):
  off = 0
  information = 1
  warning = 2
  assist = 3


def use_sunnypilot_sla(CP) -> bool:
  """Select one SLA owner for the whole drive, using the same CarParams in card and plannerd.

  opendbc groups the 2022 and 2023 Santa Fe Hybrid under one fingerprint. Only the
  openpilot-owned setpoint is in scope. Stock ACC and its button servo stay on zoompilot.
  """
  return bool(getattr(CP, "carFingerprint", None) == "HYUNDAI_SANTA_FE_HEV_2022"
              and CP.brand == "hyundai" and CP.openpilotLongitudinalControl and not CP.pcmCruise)
