"""Offline tests for the Santa Fe Hybrid Speed Limit Assist port. No car or CAN transport."""
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.parameterized import parameterized
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.assist_mirror import SpeedLimitAssistMirror
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode, OffsetType, Policy
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.santa_fe_assist import SantaFeSpeedLimitAssist
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET
from openpilot.sunnypilot.system.params_migration_zp import _fold_speed_limit_sources

Event = custom.OnroadEventSP.EventName
Tone = custom.SelfdriveStateSP.AudibleAlert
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
    assert type(self.p.sla) is SantaFeSpeedLimitAssist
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

  def _plan(self, now, limit, cluster, *, ego=30., pressed=0, toggle=0, enabled=True, timestamp=None):
    r = self.p.resolver
    r.speed_limit = limit * MPH
    r.speed_limit_offset = r._get_speed_limit_offset()
    r.update_speed_limit_states()
    sla = self.p.sla
    self.p.events_sp.clear()
    with patch("time.monotonic", return_value=now):
      sla.sample_buttons(pressed, now if timestamp is None else timestamp)
      sla.update_buttons(toggle)
      sla.update(enabled, False, ego * MPH, 0., cluster * MPH, r.speed_limit, r.speed_limit_final_last,
                 r.speed_limit_valid or r.speed_limit_last_valid, 0., self.p.events_sp)
    return sla.state

  def _engage(self, limit, cluster=None):
    for i in range(15):
      state = self._plan(10. + i * .05, limit, limit if cluster is None else cluster)
    assert state == State.active

  def test_equal_ten_uses_setpoint_in_slow_traffic(self):
    self._engage(35)
    assert self._plan(11., 45, 35, ego=12) == State.active
    self._plan(11.05, 45, 45)
    assert self._plan(11.1, 45, 45) == State.active
    assert self._plan(16., 35, 45, ego=12) == State.active

  def test_larger_highway_change_needs_confirmation(self):
    self._engage(55)
    assert self._plan(11., 70, 55) == State.preActive

  def test_fixed_offset_does_not_expand_allowance(self):
    self.p.resolver.offset_type = OffsetType.fixed
    self.p.resolver.offset_value = 5
    self._engage(55, 60)
    assert self._plan(11., 45, 60) == State.active
    assert self._plan(17., 56, 50) == State.preActive

  def test_percent_includes_unrounded_fraction_and_card_rounding(self):
    self.p.resolver.offset_type = OffsetType.percentage
    self.p.resolver.offset_value = 10
    rounded = round(49.5 * CV.MPH_TO_KPH, 1) * CV.KPH_TO_MPH
    self._engage(45, rounded)
    assert self._plan(11., 35, rounded) == State.active
    assert self._plan(16., 45.1, 38.5) == State.preActive

  def test_negative_percentage_shrinks_allowance(self):
    self.p.resolver.offset_type = OffsetType.percentage
    self.p.resolver.offset_value = -10
    self._engage(40, 36)
    assert self._plan(11., 50, 36) == State.active
    assert self._plan(16., 39, 45) == State.preActive

  def test_second_change_just_inside_window(self):
    self._engage(55)
    assert self._plan(11., 45, 55) == State.active
    self._plan(11.05, 45, 45)
    assert self._plan(11.1, 45, 45) == State.active
    assert self._plan(15.999, 35, 45) == State.preActive
    assert self._plan(16.1, 35, 45) == State.preActive

  def test_first_frame_after_handoff_and_fresh_confirmation(self):
    self._engage(35)
    plus = 1 << Button.Type.accelCruise
    assert self._plan(11., 45, 35) == State.active
    assert self._plan(11.05, 55, 45) == State.preActive
    assert self._plan(11.10, 55, 45) == State.preActive
    assert self._plan(11.15, 55, 45, pressed=plus) == State.preActive
    assert self._plan(11.20, 55, 45, toggle=plus) == State.active
    assert self._plan(16.1, 60, 55, toggle=plus) == State.preActive

  def test_reacquiring_the_same_limit_does_not_restart_timer(self):
    self._engage(45)
    assert self._plan(11., 55, 45) == State.active
    self._plan(11.05, 55, 55)
    assert self._plan(13., 0, 55) == State.active
    assert self._plan(14., 55, 55) == State.active
    assert self._plan(16., 65, 55) == State.active

  def test_disengagement_clears_repeat_guard(self):
    self._engage(35)
    assert self._plan(11., 45, 35) == State.active
    assert self._plan(11.1, 45, 45, enabled=False) == State.disabled
    for i in range(15):
      self._plan(12. + i * .05, 45, 45)
    assert self._plan(13., 55, 45) == State.active

  def test_release_before_sign_and_release_without_press_cannot_confirm(self):
    plus = 1 << Button.Type.accelCruise
    self._engage(35)
    assert self._plan(11., 35, 36, toggle=plus) == State.inactive
    assert self._plan(11.25, 45, 36, toggle=plus) == State.preActive
    assert self._plan(11.30, 45, 36, toggle=plus) == State.preActive
    assert self._plan(11.35, 45, 36) == State.preActive

  def test_held_button_cannot_accept_a_new_prompt(self):
    minus = 1 << Button.Type.decelCruise
    self._engage(55)
    assert self._plan(11., 35, 55, pressed=minus) == State.preActive
    assert self._plan(11.05, 35, 55, pressed=minus) == State.preActive
    assert self._plan(11.10, 35, 55, toggle=minus) == State.preActive
    assert self._plan(11.15, 35, 55, pressed=minus, toggle=minus) == State.preActive
    assert self._plan(11.20, 35, 55) == State.active

  def test_prompt_replacement_discards_downstroke(self):
    plus = 1 << Button.Type.accelCruise
    self._engage(30)
    self._plan(11., 45, 30)
    self._plan(11.05, 45, 30)
    self._plan(11.10, 45, 30, pressed=plus)
    assert self._plan(11.15, 55, 30, toggle=plus) == State.preActive
    assert self._plan(11.20, 55, 30, toggle=plus) == State.preActive

  def test_stale_samples_and_wrong_direction_cannot_confirm(self):
    plus, minus = 1 << Button.Type.accelCruise, 1 << Button.Type.decelCruise
    self._engage(35)
    self._plan(11., 55, 35)
    self._plan(11.05, 55, 35)
    self._plan(11.1, 55, 35, pressed=plus, timestamp=10.)
    assert self._plan(11.15, 55, 35, toggle=plus) == State.preActive
    self._plan(11.2, 55, 35, pressed=minus, toggle=plus)
    assert self._plan(11.25, 55, 35, toggle=plus | minus) == State.preActive

  def test_press_which_predates_prompt_keeps_manual_increment(self):
    h = self.h
    h.v_cruise_kph = h.v_cruise_cluster_kph = 35 * CV.MPH_TO_KPH
    lp = custom.LongitudinalPlanSP()
    lp.speedLimit.resolver.speedLimitValid = True
    lp.speedLimit.resolver.speedLimitFinalLast = 35 * MPH
    lp.speedLimit.assist.state = State.active
    cs = car.CarState(cruiseState={"available": True})
    cs.buttonEvents = [Button(type=Button.Type.accelCruise, pressed=True)]
    h.update_speed_limit_assist(False, lp)
    h.update_v_cruise(cs, True, False)
    lp.speedLimit.assist.state = State.preActive
    lp.speedLimit.resolver.speedLimitFinalLast = 55 * MPH
    cs.buttonEvents = [Button(type=Button.Type.accelCruise, pressed=False)]
    h.update_speed_limit_assist(False, lp)
    h.update_v_cruise(cs, True, False)
    assert round(h.v_cruise_cluster_kph * CV.KPH_TO_MPH) == 36

  def _map(self, now=11., *, current=55., ahead=45., feet=300., ego=55., gps_age=0., map_age=0.,
           fix=True, valid=True, gps_valid=True, car_limit=0., utc=1797800000000):
    r = self.p.resolver
    gps = r._gps_location_service
    sm = Mock()
    sm.valid = {gps: gps_valid, 'liveMapDataSP': valid}
    sm.logMonoTime = {gps: round((now - gps_age) * 1e9), 'liveMapDataSP': round((now - map_age) * 1e9)}
    sm.__getitem__ = Mock(side_effect={
      gps: SimpleNamespace(unixTimestampMillis=utc, hasFix=fix),
      'carStateSP': SimpleNamespace(speedLimit=car_limit * MPH),
      'liveMapDataSP': SimpleNamespace(speedLimit=current * MPH, speedLimitValid=current > 0.,
                                       speedLimitAhead=ahead * MPH, speedLimitAheadValid=ahead > 0.,
                                       speedLimitAheadDistance=feet * .3048),
    }.__getitem__)
    with patch("time.monotonic", return_value=now):
      r.update(ego * MPH, sm)
    return r.speed_limit / MPH

  @parameterized.expand(['gpsLocation', 'gpsLocationExternal'])
  def test_age_belongs_to_map_sample(self, gps):
    r = self.p.resolver
    r._gps_location_service = gps
    # A half-second-old GPS message cannot move a brand new 350 ft reading inside 328 ft.
    assert self._map(feet=350., gps_age=.5) == pytest.approx(55.)
    assert self._map(11.5, feet=350., map_age=.5, utc=0) == pytest.approx(45.)
    assert r.distance == pytest.approx(350. * .3048 - 55. * MPH * .5)
    assert r.using_map_preview

  @parameterized.expand([
    {'fix': False}, {'valid': False}, {'gps_valid': False}, {'map_age': 2.}, {'gps_age': 2.},
    {'map_age': -.01}, {'gps_age': -.01}, {'map_age': 11.}, {'gps_age': 11.},
    {'current': 0.}, {'current': float("inf")},
  ])
  def test_map_requires_live_gps_and_map(self, bad):
    assert self._map(**bad) == 0.
    assert not self.p.resolver.using_map_preview
    assert self._map(12.) == pytest.approx(45.)

  def test_reordered_readings_cannot_change_target(self):
    assert self._map() == pytest.approx(45.)
    assert self._map(11.1, map_age=.2, ahead=35.) == 0.
    assert self._map(11.1, gps_age=.2, ahead=35.) == 0.
    assert self._map(11.2) == pytest.approx(45.)

  @parameterized.expand([
    {'feet': 0.}, {'feet': -1.}, {'feet': float("inf")}, {'feet': float("nan")},
    {'ahead': 0.}, {'ahead': float("nan")}, {'ahead': 65., 'ego': 70.},
    {'ego': float("nan")}, {'ego': 40.}, {'ego': 0.},
  ])
  def test_bad_or_higher_preview_keeps_current_zone(self, bad):
    assert self._map(**bad) == pytest.approx(55.)
    assert not self.p.resolver.using_map_preview

  def test_approach_does_not_oscillate_as_car_slows(self):
    assert self._map(feet=330.) == pytest.approx(55.)
    assert self._map(11.05, feet=330., map_age=.05) == pytest.approx(45.)
    assert self._map(12., feet=245., ego=51.) == pytest.approx(45.)
    assert self._map(13., feet=175., ego=45.) == pytest.approx(45.)
    assert self._map(14., feet=120., ego=40.) == pytest.approx(45.)
    assert self.p.resolver.using_map_preview
    assert self._map(16., current=45., ahead=55., feet=80., ego=60.) == pytest.approx(45.)
    assert not self.p.resolver.using_map_preview
    assert self._map(18., current=55., ahead=0.) == pytest.approx(55.)

  def test_receding_or_replaced_zone_clears_approach(self):
    assert self._map() == pytest.approx(45.)
    assert self._map(12., feet=900., ego=42.) == pytest.approx(55.)
    assert self._map(13., feet=200., ahead=35.) == pytest.approx(35.)
    assert self._map(14., feet=100., ahead=65.) == pytest.approx(55.)
    assert not self.p.resolver.using_map_preview

  def test_preview_withdrawal_after_gps_loss_needs_new_press(self):
    self._engage(55)
    assert self._plan(11., self._map(), 55) == State.active
    self._plan(11.05, self._map(11.05), 45)
    assert self._plan(11.1, self._map(11.1), 45) == State.active
    self._plan(12., self._map(12., fix=False), 45)
    assert self._plan(17., self._map(17., ahead=0.), 45) == State.preActive
    plus = 1 << Button.Type.accelCruise
    assert self._plan(17.05, 55, 45) == State.preActive
    assert self._plan(17.10, 55, 45, pressed=plus) == State.preActive
    assert self._plan(17.15, 55, 45, toggle=plus) == State.active

  def test_lower_preview_cannot_auto_raise_a_lower_setpoint(self):
    self._engage(40)
    assert self._plan(11., self._map(), 40) == State.preActive

  @parameterized.expand([(4.95, State.preActive), (5., State.active), (7.2, State.active)])
  def test_timing_between_two_reductions(self, gap, expected):
    self._engage(55)
    assert self._plan(11., self._map(), 55) == State.active
    self._plan(11.05, self._map(11.05), 45)
    assert self._plan(11.1, self._map(11.1), 45) == State.active
    assert self._plan(15., self._map(15., current=45., ahead=35., feet=409., ego=45.), 45) == State.active
    when = 11. + gap
    assert self._plan(when, self._map(when, current=45., ahead=35., feet=250., ego=45.), 45) == expected

  def test_vehicle_policy_and_map_fallback(self):
    for policy, expected in [(Policy.car_state_only, 55.), (Policy.car_state_priority, 55.),
                             (Policy.map_data_priority, 45.), (Policy.combined, 45.)]:
      self.params.put("SpeedLimitPolicy", int(policy), block=True)
      self.p.resolver.policy = policy
      assert self._map(car_limit=55.) == pytest.approx(expected)
      assert self.p.resolver.using_map_preview == (expected == 45.)
      assert self._map(car_limit=55., fix=False) == pytest.approx(55.)
      assert not self.p.resolver.using_map_preview

  def test_large_advance_drop_needs_confirmation(self):
    self._engage(55)
    assert self._plan(11., self._map(ahead=35., feet=500.), 55) == State.preActive

  def test_after_new_zone_is_current_next_increase_is_ordinary(self):
    self._engage(55)
    assert self._plan(11., self._map(), 55) == State.active
    self._plan(11.05, self._map(11.05), 45)
    self._plan(11.10, self._map(11.10), 45)
    assert self._plan(15., self._map(15., current=45., ahead=55., feet=80.), 45) == State.active
    assert self._plan(17., self._map(17., current=55., ahead=0.), 45) == State.active

  def test_same_preview_keeps_its_guard_across_a_map_gap(self):
    self._engage(55)
    self._plan(11., self._map(), 55)
    self._plan(11.05, self._map(11.05), 45)
    self._plan(11.10, self._map(11.10), 45)
    assert self._plan(12., self._map(12., valid=False), 45) == State.active
    assert self._plan(13., self._map(13., feet=120.), 45) == State.active
    assert self._plan(17., self._map(17., ahead=0.), 45) == State.preActive

  def _feed(self, now, limit, cluster, *, stamp=None, valid=True, session=None, pressed=0, ahead=0., distance=0., ego=20.):
    r, sla = self.p.resolver, self.p.sla
    gps = r._gps_location_service
    sm = Mock()
    sm.valid = {gps: True, 'liveMapDataSP': valid}
    sm.logMonoTime = {gps: round(now * 1e9), 'liveMapDataSP': round((now if stamp is None else stamp) * 1e9)}
    sm.__getitem__ = Mock(side_effect={
      gps: SimpleNamespace(hasFix=True),
      'carState': car.CarState(vCruiseCluster=cluster * CV.MPH_TO_KPH),
      'carControl': car.CarControl(enabled=True),
      'carStateSP': custom.CarStateSP(),
      'liveMapDataSP': custom.LiveMapDataSP(speedLimit=limit * MPH, speedLimitValid=True, speedLimitAhead=ahead * MPH,
                                            speedLimitAheadValid=ahead > 0., speedLimitAheadDistance=distance),
    }.__getitem__)
    self.p.events_sp.clear()
    with patch("time.monotonic", return_value=now):
      sla.sample_buttons(pressed, now)
      sla.prepare(custom.CarStateSP().zoompilot.cruiseSession if session is None else session, True, False, cluster * MPH)
      r.update(ego * MPH, sm, defer_rise=sla.defer_map_rise)
      sla.update(True, False, ego * MPH, 0., cluster * MPH, r.speed_limit, r.speed_limit_final_last,
                 r.speed_limit_valid or r.speed_limit_last_valid, r.distance, self.p.events_sp)
    return sla.state, r.speed_limit_final_last / MPH

  def _percent(self, value):
    self.params.put("SpeedLimitOffsetType", int(OffsetType.percentage), block=True)
    self.params.put("SpeedLimitValueOffset", value, block=True)
    self.p.resolver.offset_type, self.p.resolver.offset_value = OffsetType.percentage, value

  @parameterized.expand([(55., 55.000005), (55.000005, 55.)])
  def test_two_adjacent_map_values_agree_at_percentage_boundary(self, first, second):
    self._percent(13)
    self._engage(45, 50.85)
    rounded = round(50.85 * CV.MPH_TO_KPH, 1) * CV.KPH_TO_MPH
    assert self._feed(11., first, rounded) == (State.active, pytest.approx(50.85))
    first_raw = self.p.sla._candidate[1]
    assert self._feed(12., second, rounded) == (State.active, pytest.approx(62.15))
    assert first_raw != self.p.resolver.speed_limit
    assert self.p.sla._automatic_change
    published = self.p.resolver.speed_limit_final_last
    assert self._feed(13., first, 62.15)[0] == State.active
    assert self.p.resolver.speed_limit_final_last == published
    assert not self.p.events_sp.names

  def test_distinct_map_values_still_need_a_pair_and_do_not_widen_the_step(self):
    self._percent(13)
    self._engage(45, 50.85)
    assert self._feed(11., 55, 50.85)[1] == pytest.approx(50.85)
    assert self._feed(12., 54.99, 50.85)[1] == pytest.approx(50.85)
    assert self._feed(13., 55.01, 50.85)[0] == State.preActive

  def _expire(self, limit, cluster):
    for i in range(101):
      state = self._feed(11. + .05 * i, limit, cluster, stamp=11. + i // 20)[0]
      assert state == (State.preActive if i < 100 else State.inactive)

  def test_timeout_keeps_actual_baseline_and_waits_for_two_fresh_map_rises(self):
    self._percent(13)
    self._engage(45, 50.85)
    rounded = round(50.85 * CV.MPH_TO_KPH, 1) * CV.KPH_TO_MPH
    self._expire(65, rounded)
    assert self._feed(17., 65, rounded, valid=False)[0] == State.inactive
    assert self._feed(18., 65, rounded)[0] == State.inactive
    assert self._feed(19., 55, rounded)[0] == State.inactive
    assert self._feed(19.5, 55, rounded, stamp=19.)[0] == State.inactive
    assert self._feed(20., 55, rounded) == (State.active, pytest.approx(62.15))
    assert self.p.sla._automatic_change and len(self.p.events_sp.names) == 1
    assert self._feed(21., 60, 62.15)[0] == State.preActive

  def test_timeout_skips_same_sign_even_if_offset_changes(self):
    self._engage(45)
    self._expire(60, 45)
    self._percent(-10)
    assert self._feed(17., 60, 45)[0] == State.inactive
    assert self._feed(18., 60, 45)[0] == State.inactive
    assert self._feed(19., 40, 45) == (State.active, pytest.approx(36.))

  def test_timeout_does_not_approve_a_large_step_from_retained_speed(self):
    self._engage(35)
    self._expire(55, 35)
    assert self._feed(17., 50, 35)[0] == State.preActive
    assert self._feed(18., 50, 35)[0] == State.preActive

  def test_ignored_initial_prompt_only_skips_that_limit(self):
    for i in range(120):
      state = self._plan(10. + .05 * i, 55, 35)
    assert state == State.inactive
    assert self._feed(17., 55, 35)[0] == State.inactive
    assert self._feed(18., 30, 35)[0] == State.active
    assert self.p.sla._automatic_change

  def test_manual_override_survives_timeout_and_matching_sign_until_fresh_confirmation(self):
    self._engage(45)
    assert self._feed(10.8, 45, 40)[0] == State.inactive
    self._expire(55, 40)
    assert self._feed(17., 40, 40)[0] == State.inactive
    assert self._feed(18., 35, 40)[0] == State.preActive
    minus = 1 << Button.Type.decelCruise
    assert self._plan(18.05, 35, 40) == State.preActive
    assert self._plan(18.10, 35, 40, pressed=minus) == State.preActive
    assert self._plan(18.15, 35, 40, toggle=minus) == State.active
    assert not self.p.sla._automatic_change
    assert self._feed(19., 35, 35)[0] == State.active
    assert self._feed(24., 30, 35)[0] == State.active
    assert self.p.sla._automatic_change

  @parameterized.expand([(False,), (True,)])
  def test_manual_adjustment_during_or_after_ignored_prompt_wins(self, after):
    self._engage(45)
    if after:
      self._expire(65, 45)
      assert self._feed(16.5, 65, 44)[0] == State.inactive
    else:
      assert self._feed(10.8, 65, 45)[0] == State.preActive
      for i in range(101):
        state = self._feed(11. + .05 * i, 65, 44, stamp=11. + i // 20)[0]
        assert state != State.active
      assert state == State.inactive
    assert self._feed(17., 40, 44)[0] == State.preActive
    assert self._plan(18., 40, 44, enabled=False) == State.disabled
    for i in range(15):
      state = self._plan(19. + i * .05, 40, 40)
    assert state == State.active

  def test_one_map_publication_repeated_twenty_times_never_raises_cruise(self):
    self._engage(35)
    for i in range(20):
      assert self._feed(11. + .05 * i, 45, 35, stamp=11.) == (State.active, pytest.approx(35.))
      assert not self.p.events_sp.names
    assert self._feed(12., 35, 35) == (State.active, pytest.approx(35.))

  @parameterized.expand([(0,), (10,), (-10,)])
  def test_two_map_publications_then_rapid_correction(self, value):
    self._percent(value)
    a, b = 35 * (1 + value / 100.), 45 * (1 + value / 100.)
    self._engage(35, a)
    assert self._feed(11., 45, a) == (State.active, pytest.approx(a))
    assert self._feed(12., 45, a) == (State.active, pytest.approx(b))
    assert len(self.p.events_sp.names) == 1
    self._feed(12.05, 45, b, stamp=12.)
    assert not self.p.events_sp.names
    assert self._feed(13., 35, b) == (State.active, pytest.approx(a))
    assert len(self.p.events_sp.names) == 1
    assert self._feed(14., 45, a)[0] == State.preActive

  def test_map_gap_or_replacement_restarts_count(self):
    self._engage(35)
    self._feed(11., 45, 35)
    self._feed(11.5, 45, 35, valid=False)
    assert self._feed(12., 45, 35)[1] == pytest.approx(35.)
    assert self._feed(14., 45, 35)[1] == pytest.approx(35.)
    assert self._feed(15., 40, 35)[1] == pytest.approx(35.)
    assert self._feed(16., 40, 35)[1] == pytest.approx(40.)

  @parameterized.expand([(40,), (55,), (30,)])
  def test_nonmatching_second_target_still_prompts_immediately(self, target):
    self._engage(35)
    self._feed(11., 45, 35)
    self._feed(12., 45, 35)
    assert self._feed(16.99, target, 45)[0] == State.preActive
    assert self._feed(17.1, target, 45)[0] == State.preActive

  def test_held_button_blocks_automatic_correction(self):
    self._engage(35)
    self._feed(11., 45, 35)
    self._feed(12., 45, 35)
    assert self._feed(13., 35, 45, pressed=1 << Button.Type.decelCruise)[0] == State.preActive

  def _card_hold(self, a, b, key, frames, *, automatic=True, elapsed=.5, after_timeout=False):
    h = self.h
    h.v_cruise_kph = h.v_cruise_cluster_kph = round(a * CV.MPH_TO_KPH, 1)
    cs = car.CarState(cruiseState={"available": True})
    lp = custom.LongitudinalPlanSP()
    lp.speedLimit.resolver.speedLimitValid = True

    def tick(t, pressed=None):
      cs.buttonEvents = [] if pressed is None else [Button(type=key, pressed=pressed)]
      with patch("time.monotonic", return_value=t):
        h.update_speed_limit_assist(False, lp)
        h.update_v_cruise(cs, True, False)
      return float(h.v_cruise_cluster_kph) * CV.KPH_TO_MPH
    lp.speedLimit.assist.state = State.active if automatic else State.preActive
    lp.speedLimit.resolver.speedLimitFinalLast = a * MPH
    tick(10.)
    if after_timeout:
      lp.speedLimit.assist.state = State.inactive
      lp.speedLimit.resolver.speedLimitFinalLast = 65 * MPH
      tick(10.5)
    lp.speedLimit.assist.state = State.active
    lp.speedLimit.resolver.speedLimitFinalLast = b * MPH
    assert tick(11.) == pytest.approx(b, abs=.04)
    start = 11. + elapsed
    tick(start, True)
    speeds = [tick(start + i * .01) for i in range(1, frames)]
    speeds.append(tick(start + frames * .01, False))
    msg = custom.CarStateSP()
    h.publish_sla_dismissal(msg)
    return speeds, msg.zoompilot.cruiseSession

  @parameterized.expand([(35, 45, Button.Type.decelCruise), (45, 35, Button.Type.accelCruise)])
  def test_hold_consumed_once_and_next_distinct_limit_rearms(self, a, b, key):
    self._engage(a)
    self._feed(11., b, a)
    self._feed(12., b, a)
    samples, session = self._card_hold(a, b, key, 155)
    assert samples[:49] == pytest.approx([b] * 49, abs=.04)
    assert samples[49:] == pytest.approx([a] * 106, abs=.04)
    assert self._feed(13., b, a, session=session)[0] == State.inactive
    assert self._feed(14., b, a, valid=False)[0] == State.inactive
    assert self._feed(18., b, a)[0] == State.inactive
    self._feed(19., 40, a)
    assert self._feed(20., 40, a) == (State.active, pytest.approx(40.))

  def test_automatic_change_after_timeout_can_still_be_undone(self):
    speeds, _ = self._card_hold(35, 45, Button.Type.decelCruise, 65, after_timeout=True)
    assert speeds[-1] == pytest.approx(35., abs=.04)

  # The stock imperial long press rounds 72.4 km/h down to the next 8 km/h grid point.
  @parameterized.expand([(49, True, .2, 44.), (50, True, .2, 35.), (55, False, .2, 72. * CV.KPH_TO_MPH),
                         (55, True, 4.5, 72. * CV.KPH_TO_MPH)])
  def test_undo_boundaries_and_confirmed_changes(self, frames, automatic, elapsed, expected):
    speeds, _ = self._card_hold(35, 45, Button.Type.decelCruise, frames, automatic=automatic, elapsed=elapsed)
    assert speeds[-1] == pytest.approx(expected, abs=.04)

  @parameterized.expand([(61., Button.Type.accelCruise), (63., Button.Type.decelCruise)])
  def test_return_to_displayed_target_rearms_next_sign(self, manual, button):
    self._percent(13)
    self._engage(55, 62.15)
    release = 1 << button
    assert self._plan(11., 55, manual) == State.inactive
    assert self._plan(11.05, 55, manual, pressed=release) == State.inactive
    assert self._plan(11.1, 55, 62., toggle=release) == State.active
    assert not self.p.sla._automatic_change and not self.p.sla._manual
    assert self._feed(11.2, 55, 62.15)[0] == State.active
    assert self._feed(12., 65, 62.15) == (State.active, pytest.approx(62.15))
    assert self._feed(13., 65, 62.15) == (State.active, pytest.approx(73.45))
    assert self.p.sla._automatic_change

  def test_first_manual_step_away_at_half_unit_tie_stays_manual(self):
    self.params.put_bool("IsMetric", True, block=True)
    self.p.sla.is_metric = True
    self._percent(-10)
    self._engage(65 * CV.KPH_TO_MPH, 58.5 * CV.KPH_TO_MPH)
    minus = 1 << Button.Type.decelCruise
    assert self._plan(11., 65 * CV.KPH_TO_MPH, 57.5 * CV.KPH_TO_MPH, toggle=minus) == State.inactive
    both = minus | (1 << Button.Type.accelCruise)
    assert self._plan(12., 65 * CV.KPH_TO_MPH, 58.5 * CV.KPH_TO_MPH, toggle=both) == State.active

  def test_match_requires_valid_source_movement_and_corresponding_release(self):
    self._engage(55)
    minus = 1 << Button.Type.decelCruise
    assert self._plan(11., 55, 56.) == State.inactive
    assert self._plan(11.05, 55, 55.) == State.inactive
    assert self._plan(11.5, 55, 55., toggle=minus) == State.inactive
    assert self._plan(11.55, 55, 56., toggle=minus) == State.inactive
    assert self._plan(11.60, 0, 55.) == State.inactive
    assert self._plan(11.65, 55, 55.) == State.inactive
    assert self._plan(12., 50, 55.) == State.preActive

  @parameterized.expand(['wrong', 'stale', 'delay', 'held'])
  def test_manual_return_release_timing(self, case):
    self._engage(45)
    plus, minus = 1 << Button.Type.accelCruise, 1 << Button.Type.decelCruise
    assert self._plan(11., 45, 44) == State.inactive
    assert self._plan(11.1, 45, 45, pressed=plus if case == 'held' else 0) == State.inactive
    if case == 'held':
      for i in range(1, 5):
        assert self._plan(11.1 + i * .05, 45, 45, pressed=plus) == State.inactive
    now = 11.35 if case == 'held' else 11.15
    result = self._plan(now, 45, 45, toggle=minus if case == 'wrong' else plus, timestamp=10. if case == 'stale' else now)
    assert result == (State.active if case in ('delay', 'held') else State.inactive)

  def test_manual_return_does_not_bypass_step_threshold(self):
    self._engage(45)
    assert self._plan(11., 45, 44) == State.inactive
    assert self._plan(11.05, 45, 45, toggle=1 << Button.Type.accelCruise) == State.active
    assert self._feed(12., 60, 45)[0] == State.preActive

  def test_held_button_passing_through_target_does_not_rearm(self):
    self._engage(55)
    key = 1 << Button.Type.accelCruise
    assert self._plan(11., 55, 50.) == State.inactive
    assert self._plan(11.05, 55, 55., pressed=key) == State.inactive
    assert self._plan(11.1, 55, 60., pressed=key) == State.inactive
    assert self._plan(11.15, 55, 60., toggle=key) == State.inactive
    assert self._plan(12., 65, 60., toggle=key) == State.preActive

  def test_manual_return_preserves_repeat_guard_and_does_not_allow_undo_correction(self):
    self._engage(45)
    minus = 1 << Button.Type.decelCruise
    assert self._plan(11., 55, 45) == State.active
    assert self._plan(11.05, 55, 55) == State.active
    assert self._plan(11.5, 55, 56) == State.inactive
    assert self._plan(11.6, 55, 55, toggle=minus) == State.active
    assert self._plan(12., 45, 55, toggle=minus) == State.preActive

  def test_sign_matching_manual_setting_does_not_rearm_even_with_release(self):
    self._engage(55)
    assert self._plan(11., 55, 45.) == State.inactive
    assert self._plan(12., 45, 45., toggle=1 << Button.Type.decelCruise) == State.inactive
    assert self._plan(13., 40, 45.) == State.preActive

  @parameterized.expand([(45, 55), (55, 45)])
  def test_map_notice_then_change(self, current, ahead):
    self._percent(13)
    setting = current * 1.13
    self._engage(current, setting)
    v = current * MPH
    lead = max(0., (v**2 - (ahead * MPH)**2) / 2.)
    for now, eta in [(11., 2.5), (12., 1.5), (12.5, 1.5), (13., .5)]:
      result = self._feed(now, current, setting, stamp=int(now), ahead=ahead, distance=lead + eta * v, ego=current)
      assert result == (State.active, pytest.approx(setting))
      assert self.p.events_sp.names == ([Event.speedLimitPending] if now == 12. else [])
    if ahead > current:
      assert self._feed(14., ahead, setting)[1] == pytest.approx(setting)
      assert not self.p.events_sp.names
      result = self._feed(15., ahead, setting)
    else:
      result = self._feed(14., current, setting, ahead=ahead, distance=lead - 1., ego=current)
    assert result == (State.active, pytest.approx(ahead * 1.13))
    assert self.p.events_sp.names == [Event.speedLimitActive]

  @parameterized.expand(['same message', 'receding', 'no fix', 'replaced', 'large', 'held', 'manual', 'late'])
  def test_advance_notice_requires_a_reliable_eligible_approach(self, case):
    self._engage(45)
    first = 65 if case == 'large' else 55
    self._feed(11., 45, 45, ahead=first, distance=18. if case == 'receding' else 36.)
    assert not self.p.events_sp.names
    if case == 'manual':
      self._feed(11.1, 45, 44, ahead=55, distance=36., stamp=11.)
    self._feed(12., 45, 44 if case == 'manual' else 45, ahead=50 if case == 'replaced' else first,
               distance=4. if case == 'late' else 26., ego=45, stamp=11. if case == 'same message' else 12.,
               valid=case != 'no fix', pressed=(1 << Button.Type.accelCruise) if case == 'held' else 0)
    assert Event.speedLimitPending not in self.p.events_sp.names

  def test_pending_notice_is_audio_only_on_this_platform(self):
    alert = EVENTS_SP[Event.speedLimitPending][ET.WARNING]
    low = alert(self.cp, None, None, False, 0, None)
    assert low.audible_alert == Tone.promptSingleLow and not low.alert_text_1
    assert alert(platform(False)[0], None, None, False, 0, None).audible_alert == Tone.promptSingleHigh

  def test_sla_chime_releases_while_banner_remains(self):
    events = self.p.events_sp
    for event in (Event.speedLimitActive, Event.speedLimitChanged):
      events.add(event)
      alert, = events.create_alerts([ET.WARNING], [self.cp, car.CarState(), {}, False, 0, None])
      with patch("time.monotonic", return_value=10.):
        assert events.alert_sound(self.cp, alert) == Tone.promptSingleHigh
      events.clear()
      with patch("time.monotonic", return_value=10.15):
        assert events.alert_sound(self.cp, alert) == Tone.promptSingleHigh
      with patch("time.monotonic", return_value=10.25):
        assert events.alert_sound(self.cp, alert) == 0
      assert events.alert_sound(platform(False)[0], alert) == alert.audible_alert

  def test_more_important_warning_interrupts_and_cancels_tone(self):
    events = self.p.events_sp
    events.add(Event.speedLimitActive)
    alert, = events.create_alerts([ET.WARNING], [self.cp, car.CarState(), {}, False, 0, None])
    am = AlertManager()
    am.add_many(0, [alert])
    am.process_alerts(0, set())
    assert events.alert_sound(self.cp, am.current_alert) == Tone.promptSingleHigh
    events.clear()
    urgent = SimpleNamespace(alert_type="test/warning", event_type=ET.WARNING, priority=alert.priority + 1, duration=3, audible_alert=1)
    am.add_many(1, [urgent])
    am.process_alerts(1, set())
    assert events.alert_sound(self.cp, am.current_alert) == urgent.audible_alert
    am.process_alerts(6, set())
    assert am.current_alert is alert
    assert events.alert_sound(self.cp, am.current_alert) == 0
