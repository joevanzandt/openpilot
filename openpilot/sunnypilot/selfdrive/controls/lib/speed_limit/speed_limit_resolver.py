"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import time
from collections.abc import Callable
from typing import NamedTuple

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD, get_sanitize_int_param
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE, LIMIT_ADAPT_ACC
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.limits import COMMIT_FRAC, OP_LONG_COAST_A, get_planning_limits
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy, OffsetType, use_sunnypilot_sla
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.source_auto import AutoSource, CarLimitHold, car_shows_limit, is_auto

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source

ALL_SOURCES = tuple(SpeedLimitSource.schema.enumerants.values())

# The map publisher runs at 1 Hz. Match the GPS fuser's two-second fix timeout
# and never project an old distance through a prolonged publisher outage.
SANTA_FE_MAP_TIMEOUT = 2.0


class MapNotice(NamedTuple):
  stamp: int
  current: float
  ahead: float
  target: float
  distance: float
  seconds: float


class SpeedLimitResolver:
  limit_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  distance_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  v_ego: float
  speed_limit: float
  speed_limit_last: float
  speed_limit_final: float
  speed_limit_final_last: float
  distance: float
  source: custom.LongitudinalPlanSP.SpeedLimit.Source
  speed_limit_offset: float

  def __init__(self, CP=None, CP_SP=None):
    self.params = Params()
    self.frame = -1
    # swap to the upcoming lower limit once we are inside the braking distance the
    # platform can actually deliver (openpilot long coasts to it); the fixed LIMIT_ADAPT_ACC remains the no-CP fallback
    self._sunny_sla = use_sunnypilot_sla(CP)
    if CP is None or self._sunny_sla:
      self._adapt_acc = LIMIT_ADAPT_ACC
    else:
      a_budget = OP_LONG_COAST_A if CP.openpilotLongitudinalControl else get_planning_limits(CP).a_budget
      self._adapt_acc = -COMMIT_FRAC * a_budget

    self._car_reports = car_shows_limit(CP, CP_SP)
    self._car_hold = CarLimitHold()
    self._auto = AutoSource()

    self._gps_location_service = get_gps_location_service(self.params)
    self._map_approach: tuple[float, float, float] | None = None
    # Informational only. The advance tone never selects or delays a target.
    self.map_notice: MapNotice | None = None
    self._map_stamp = 0
    self._gps_stamp = 0
    self.limit_solutions = {}  # Store for speed limit solutions from different sources
    self.distance_solutions = {}  # Store for distance to current speed limit start for different sources

    self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
    self.policy = get_sanitize_int_param(
      "SpeedLimitPolicy",
      Policy.min().value,
      Policy.max().value,
      self.params
    )
    self._policy_to_sources_map = {
      Policy.car_state_only: [SpeedLimitSource.car],
      Policy.map_data_only: [SpeedLimitSource.map],
      Policy.car_state_priority: [SpeedLimitSource.car, SpeedLimitSource.map],
      Policy.map_data_priority: [SpeedLimitSource.map, SpeedLimitSource.car],
      Policy.combined: [SpeedLimitSource.car, SpeedLimitSource.map],
    }
    self.source = SpeedLimitSource.none
    for source in ALL_SOURCES:
      self._reset_limit_sources(source)

    self.is_metric = self.params.get_bool("IsMetric")
    self.offset_type = get_sanitize_int_param(
      "SpeedLimitOffsetType",
      OffsetType.min().value,
      OffsetType.max().value,
      self.params
    )
    self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

    self.speed_limit = 0.
    self.speed_limit_last = 0.
    self.speed_limit_final = 0.
    self.speed_limit_final_last = 0.
    self.speed_limit_offset = 0.

  def update_speed_limit_states(self) -> None:
    self.speed_limit_final = self.speed_limit + self.speed_limit_offset

    if self.speed_limit > 0.:
      self.speed_limit_last = self.speed_limit
      self.speed_limit_final_last = self.speed_limit_final

  @property
  def speed_limit_valid(self) -> bool:
    return self.speed_limit > 0.

  @property
  def speed_limit_last_valid(self) -> bool:
    return self.speed_limit_last > 0.

  def update_params(self):
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
      self.is_metric = self.params.get_bool("IsMetric")
      self.offset_type = self.params.get("SpeedLimitOffsetType", return_default=True)
      self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

  def _get_speed_limit_offset(self, limit: float | None = None) -> float:
    if self.offset_type == OffsetType.off:
      return 0
    elif self.offset_type == OffsetType.fixed:
      return float(self.offset_value * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS))
    elif self.offset_type == OffsetType.percentage:
      return float(self.offset_value * 0.01 * (self.speed_limit if limit is None else limit))
    else:
      raise NotImplementedError("Offset not supported")

  def _reset_limit_sources(self, source: custom.LongitudinalPlanSP.SpeedLimit.Source) -> None:
    self.limit_solutions[source] = 0.
    self.distance_solutions[source] = 0.

  def _get_from_car_state(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.car)
    limit = sm['carStateSP'].speedLimit
    self.limit_solutions[SpeedLimitSource.car] = limit if self._sunny_sla else self._car_hold.update(limit)
    self.distance_solutions[SpeedLimitSource.car] = 0.

  def _get_from_map_data(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.map)
    if self._sunny_sla:
      self._process_santa_fe_map(sm)
    else:
      self._process_map_data(sm)

  @property
  def using_map_preview(self) -> bool:
    return self.source == SpeedLimitSource.map and self._map_approach is not None

  def _process_santa_fe_map(self, sm: messaging.SubMaster) -> None:
    self.map_notice = None
    previous = self._map_approach
    self._map_approach = None
    gps = self._gps_location_service
    if not sm.valid['liveMapDataSP'] or not sm.valid[gps] or not sm[gps].hasFix:
      return

    # Both message headers use the monotonic clock. GPS payload time is UTC.
    # The distance belongs to the map publication, even when GPS updates faster.
    now = time.monotonic()
    map_stamp, gps_stamp = sm.logMonoTime['liveMapDataSP'], sm.logMonoTime[gps]
    map_age, gps_age = now - map_stamp / 1e9, now - gps_stamp / 1e9
    if not (map_stamp > 0 and gps_stamp > 0 and map_stamp >= self._map_stamp and gps_stamp >= self._gps_stamp and
            0. <= map_age < SANTA_FE_MAP_TIMEOUT and 0. <= gps_age < SANTA_FE_MAP_TIMEOUT):
      return
    self._map_stamp, self._gps_stamp = map_stamp, gps_stamp

    data = sm['liveMapDataSP']
    current, ahead = data.speedLimit, data.speedLimitAhead
    if not data.speedLimitValid or not math.isfinite(current) or current <= 0.:
      return
    self.limit_solutions[SpeedLimitSource.map] = current

    # A zero distance can mean missing coordinates. Predict the decision point
    # for audio only. For an increase the earliest possible point is the sign.
    reported = data.speedLimitAheadDistance
    if not (data.speedLimitAheadValid and math.isfinite(ahead) and ahead > 0. and math.isfinite(reported) and reported > 0.
            and math.isfinite(self.v_ego) and self.v_ego >= 0.):
      return

    remaining = max(0., reported - self.v_ego * map_age)
    if self.v_ego > 0. and ahead != current:
      lead = (ahead**2 - self.v_ego**2) / (2. * self._adapt_acc) if ahead < current and self.v_ego > ahead else 0.
      self.map_notice = MapNotice(map_stamp, current, ahead, ahead + self._get_speed_limit_offset(ahead),
                                  reported, (remaining - lead) / self.v_ego)
    if ahead >= current:
      return
    # Keep a corroborated reduction as the car slows. Recomputing the braking
    # distance alone could switch back to the higher limit before the sign.
    if previous is not None and previous[:2] == (current, ahead) and reported <= previous[2]:
      self._map_approach = previous
    elif self.v_ego > ahead and remaining <= (ahead**2 - self.v_ego**2) / (2. * self._adapt_acc):
      self._map_approach = (current, ahead, reported)
    else:
      return

    self.limit_solutions[SpeedLimitSource.map] = ahead
    self.distance_solutions[SpeedLimitSource.map] = remaining

  def _process_map_data(self, sm: messaging.SubMaster) -> None:
    gps_data = sm[self._gps_location_service]
    map_data = sm['liveMapDataSP']

    gps_fix_age = time.monotonic() - gps_data.unixTimestampMillis * 1e-3
    if gps_fix_age > LIMIT_MAX_MAP_DATA_AGE:
      return

    speed_limit = map_data.speedLimit if map_data.speedLimitValid else 0.
    next_speed_limit = map_data.speedLimitAhead if map_data.speedLimitAheadValid else 0.

    self._calculate_map_data_limits(sm, speed_limit, next_speed_limit)

  def _calculate_map_data_limits(self, sm: messaging.SubMaster, speed_limit: float, next_speed_limit: float) -> None:
    gps_data = sm[self._gps_location_service]
    map_data = sm['liveMapDataSP']

    distance_since_fix = self.v_ego * (time.monotonic() - gps_data.unixTimestampMillis * 1e-3)
    distance_to_speed_limit_ahead = max(0., map_data.speedLimitAheadDistance - distance_since_fix)

    self.limit_solutions[SpeedLimitSource.map] = speed_limit
    self.distance_solutions[SpeedLimitSource.map] = 0.

    # FIXME-SP: this is not working as expected
    if 0. < next_speed_limit < self.v_ego:
      adapt_time = (next_speed_limit - self.v_ego) / self._adapt_acc
      adapt_distance = self.v_ego * adapt_time + 0.5 * self._adapt_acc * adapt_time ** 2

      if distance_to_speed_limit_ahead <= adapt_distance:
        self.limit_solutions[SpeedLimitSource.map] = next_speed_limit
        self.distance_solutions[SpeedLimitSource.map] = distance_to_speed_limit_ahead

  def _get_source_solution_according_to_policy(self) -> custom.LongitudinalPlanSP.SpeedLimit.Source:
    # Let sunnypilot evaluate all five policies, including Map First and Combined.
    if not self._sunny_sla and is_auto(self.policy, self._car_reports):
      return self._auto.pick(self.limit_solutions[SpeedLimitSource.car], self.limit_solutions[SpeedLimitSource.map],
                             self.distance_solutions[SpeedLimitSource.map], self.v_ego)

    sources_for_policy = self._policy_to_sources_map[Policy(self.policy)]

    if Policy(self.policy) != Policy.combined:
      # They are ordered in the order of preference, so we pick the first that's non-zero
      for source in sources_for_policy:
        if self.limit_solutions[source] > 0.:
          return source
      return SpeedLimitSource.none

    sources_with_limits = [(s, limit) for s, limit in [(s, self.limit_solutions[s]) for s in sources_for_policy] if limit > 0.]
    if sources_with_limits:
      return min(sources_with_limits, key=lambda x: x[1])[0]

    return SpeedLimitSource.none

  def _resolve_limit_sources(self, sm: messaging.SubMaster) -> tuple[float, float, custom.LongitudinalPlanSP.SpeedLimit.Source]:
    """Get limit solutions from each data source"""
    self._get_from_car_state(sm)
    self._get_from_map_data(sm)

    source = self._get_source_solution_according_to_policy()
    speed_limit = self.limit_solutions[source] if source else 0.
    distance = self.distance_solutions[source] if source else 0.

    return speed_limit, distance, source

  def update(self, v_ego: float, sm: messaging.SubMaster, *, defer_rise: Callable[[messaging.SubMaster], bool] | None = None) -> None:
    self.v_ego = v_ego
    self.update_params()

    self.speed_limit, self.distance, self.source = self._resolve_limit_sources(sm)
    self.speed_limit_offset = self._get_speed_limit_offset()

    if defer_rise is not None and defer_rise(sm):
      # Hold the complete previous solution so neither the planner nor card
      # can act on a single uncorroborated map increase.
      self.speed_limit = self.speed_limit_last
      self.speed_limit_offset = self.speed_limit_final_last - self.speed_limit_last
    self.update_speed_limit_states()

    self.frame += 1
