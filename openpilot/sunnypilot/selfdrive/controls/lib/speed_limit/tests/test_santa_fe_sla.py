"""Offline tests for the Santa Fe Hybrid Speed Limit Assist port. No car or CAN transport."""
from unittest.mock import Mock

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.assist_mirror import SpeedLimitAssistMirror
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode, Policy
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET
from openpilot.sunnypilot.system.params_migration_zp import _fold_speed_limit_sources

State = custom.LongitudinalPlanSP.SpeedLimit.AssistState
Button = car.CarState.ButtonEvent
MPH = CV.MPH_TO_MS


def platform(alpha=True, name=CAR.HYUNDAI_SANTA_FE_HEV_2022):
  fp = gen_empty_fingerprint()
  cp = CarInterface.get_params(name, fp, [], alpha, False, False)
  return cp, CarInterface.get_params_sp(cp, name, fp, [], alpha, False, False)


class TestSantaFeSLA(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put("SpeedLimitMode", int(Mode.assist), block=True)
    self.params.put_bool("IsMetric", False, block=True)
    self.params.put("SpeedLimitPolicy", int(Policy.map_data_only), block=True)
    self.params.put("SpeedLimitOffsetType", 0, block=True)
    self.params.put_bool("CustomAccIncrementsEnabled", False, block=True)
    self.cp, self.sp = platform()
    self.h = VCruiseHelper(self.cp, self.sp)
    self.p = LongitudinalPlannerSP(self.cp, self.sp, None)

  def test_sole_owner(self):
    assert not self.h.cruise_arbiter.applicable
    assert type(self.p.sla) is SpeedLimitAssist
    assert self.p._sla_owner(False) is self.p.sla
    assert self.p._sla_owner(True) is self.p.sla
    assert ".zoompilot." in type(self.p.scc.vision).__module__

  def test_stock_cruise_and_other_hyundais_keep_zoompilot(self):
    for cp, sp in (platform(False), platform(True, CAR.HYUNDAI_SANTA_FE_2022)):
      h = VCruiseHelper(cp, sp)
      assert h.cruise_arbiter.applicable and not h.sunny_sla
      assert isinstance(LongitudinalPlannerSP(cp, sp, None).sla, SpeedLimitAssistMirror)

  def test_adopt_lower_then_increment_from_accepted_speed(self):
    h = self.h
    h.v_cruise_kph = h.v_cruise_cluster_kph = 65 * CV.MPH_TO_KPH
    lp = custom.LongitudinalPlanSP()
    lp.speedLimit.resolver.speedLimitFinalLast = 45 * MPH
    lp.speedLimit.resolver.speedLimitValid = True
    cs = car.CarState(cruiseState={"available": True})

    def step(state, events=()):
      lp.speedLimit.assist.state = state
      cs.buttonEvents = list(events)
      h.update_speed_limit_assist(False, lp)
      h.update_v_cruise(cs, True, False)
      return round(h.v_cruise_cluster_kph * CV.KPH_TO_MPH)
    assert step(State.preActive, [Button(type=Button.Type.decelCruise, pressed=True)]) == 65
    assert step(State.preActive, [Button(type=Button.Type.decelCruise, pressed=False)]) == 65
    assert step(State.active) == 45
    assert step(State.active, [Button(type=Button.Type.accelCruise, pressed=True)]) == 45
    assert step(State.active, [Button(type=Button.Type.accelCruise, pressed=False)]) == 46

  def test_threshold_and_timeout(self):
    sla = self.p.sla

    def plan(limit, cluster, count=1):
      for _ in range(count):
        self.p.events_sp.clear()
        sla.update(True, False, 55 * MPH, 0., cluster * MPH, limit * MPH, limit * MPH, True, 0., self.p.events_sp)
      return sla.state
    assert plan(55, 55, 20) == State.active
    assert plan(65, 55) == State.active
    assert plan(45, 55) == State.preActive
    assert plan(45, 55, 100) == State.inactive
    assert not sla.is_active

  def test_named_alert_is_for_sunnypilot(self):
    warning = EVENTS_SP[custom.OnroadEventSP.EventName.speedLimitActive][ET.WARNING]
    assert warning(self.cp, car.CarState(), {}, False, 0, None).alert_text_1 == "Auto adjusting to speed limit"

  def test_source_policies_and_persistence(self):
    r = self.p.resolver
    source = custom.LongitudinalPlanSP.SpeedLimit.Source
    r.limit_solutions.update({source.car: 45 * MPH, source.map: 55 * MPH})
    cp_bytes = self.cp.to_bytes()
    for policy, expected in [(Policy.map_data_priority, source.map), (Policy.combined, source.car)]:
      r.policy = policy
      assert r._get_source_solution_according_to_policy() == expected
      params = Mock()
      saved = {"SpeedLimitPolicy": policy, "CarParamsPersistent": cp_bytes}
      params.get.side_effect = lambda key, **kw: saved[key]
      _fold_speed_limit_sources(params)
      params.put.assert_not_called()
      params.get.assert_any_call("CarParamsPersistent")
      saved["CarParamsPersistent"] = platform(False)[0].to_bytes()
      _fold_speed_limit_sources(params)
      params.put.assert_called_once_with("SpeedLimitPolicy", 2, block=True)
