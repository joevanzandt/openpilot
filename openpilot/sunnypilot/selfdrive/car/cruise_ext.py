"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import numpy as np

from openpilot.cereal import custom
from opendbc.car.structs import car
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.car.cruise_arbiter import CruiseArbiter
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.demand import icbm_demanded
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers import minimum_set_speed_ms
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.icbm_latch import IcbmLatch
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import ACTIVE_STATES as SESSION_ACTIVE_STATES
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import use_sunnypilot_sla
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import compare_cluster_target

ButtonType = car.CarState.ButtonEvent.Type
SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
IcbmState = custom.IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState
CruiseIntent = custom.CarStateZP.CruiseSession.CruiseIntent

CRUISE_BUTTON_TIMER = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0,
                       ButtonType.setCruise: 0, ButtonType.resumeCruise: 0,
                       ButtonType.cancel: 0, ButtonType.mainCruise: 0}

SLA_UNDO_WINDOW = 5.  # seconds from the actual automatic setpoint handoff

V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255

# Setpoint reconciliation for non-pcmCruiseSpeed (ICBM) cars: the stock ECU keeps the real
# set speed and steps it on wheel presses while openpilot integrates the same presses, so
# the two drift. Around a driver press the dash is the truth of the setpoint, adopted iff
# the plan source is cruise and ICBM is not mid-move. See docs/zoompilot/cruise-arbiter.md.
RECONCILE_SETTLE_TIME = 1.0  # s after the last press; absorbs the ECU's trailing long-press increment
RECONCILE_SETTLE_FRAMES = int(RECONCILE_SETTLE_TIME / DT_CTRL)
RECONCILE_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise)
# the dash must have been at rest when the press started (at the setpoint, or at an active
# SLA session's target); a dash in transit matches neither and is never adopted
RECONCILE_AGREE_KPH = 2 * CV.MPH_TO_KPH


def update_manual_button_timers(CS: car.CarState, button_timers: dict[car.CarState.ButtonEvent.Type, int]) -> None:
  # increment timer for buttons still pressed
  for k in button_timers:
    if button_timers[k] > 0:
      button_timers[k] += 1

  for b in CS.buttonEvents:
    if b.type.raw in button_timers:
      # Start/end timer and store current state on change of button pressed
      button_timers[b.type.raw] = 1 if b.pressed else 0


class VCruiseHelperSP:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> None:
    self.CP = CP
    self.CP_SP = CP_SP
    self.icbm_latch = IcbmLatch(CP, CP_SP)
    self.is_metric = False
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.params = Params()
    self.v_cruise_min = 0
    self.enabled_prev = False

    self.custom_acc_enabled = self.params.get_bool("CustomAccIncrementsEnabled")
    self.short_increment = self.params.get("CustomAccShortPressIncrement", return_default=True)
    self.long_increment = self.params.get("CustomAccLongPressIncrement", return_default=True)

    self.enable_button_timers = dict(CRUISE_BUTTON_TIMER)

    # Setpoint reconciliation (non-pcmCruiseSpeed cars)
    self.reconcile_frames = 0
    self.reconcile_allowed = False
    self.reconcile_floor = False  # a - press dismissed a session: floor to the dash at settle
    # An upward confirm on an ICBM car writes the limit into the setpoint before the ECU's dash
    # is there; until it arrives the adoption is provisional and a dismiss undoes it
    self.adoption_baseline_kph: float | None = None
    self.adoption_target_kph = 0.

    # Plan/actuation regime, updated from longitudinalPlanSP + carControlSP each frame
    self.lp_source = LongitudinalPlanSource.cruise
    self.icbm_state = IcbmState.inactive

    # Fixed for this drive. Only the selected car uses the upstream setpoint hooks below.
    self.sunny_sla = use_sunnypilot_sla(CP)
    self.cruise_arbiter = CruiseArbiter(CP, CP_SP)
    self.cruise_arbiter.read_params(self.params)

    # State for sunnypilot's planner-to-cruise handoff. The arbiter is passive on this path.
    self.sla_state = SpeedLimitAssistState.disabled
    self.prev_sla_state = SpeedLimitAssistState.disabled
    self.has_speed_limit = False
    self.speed_limit_final_last = 0.
    self.speed_limit_final_last_kph = 0.
    self.prev_speed_limit_final_last_kph = 0.
    self.req_plus = False
    self.req_minus = False
    self._sla_confirm_presses: set[int] = set()
    self._undo_from: float | None = None
    self._undo_until = 0.
    self._undo_button: int | None = None
    self._consumed_button: int | None = None
    self._dismissed_kph: float | None = None
    self._undo_allowed = False

  @property
  def pcm_cruise_speed(self) -> bool:
    """CarParamsSP.pcmCruiseSpeed as it stands this frame: False while ICBM drives the set speed."""
    return not self.icbm_latch.active

  @property
  def op_owns_set_speed(self) -> bool:
    """openpilot computes the set speed. Under ICBM the stock ECU steps it on SET- itself, so the
    gas-override clip to vEgo would put v_cruise above the dash and ICBM would chase that."""
    return not self.CP.pcmCruise or self.pcm_cruise_speed

  def read_custom_set_speed_params(self) -> None:
    self.custom_acc_enabled = self.params.get_bool("CustomAccIncrementsEnabled")
    self.short_increment = self.params.get("CustomAccShortPressIncrement", return_default=True)
    self.long_increment = self.params.get("CustomAccLongPressIncrement", return_default=True)
    # rides card's params thread, keeping param reads off the 100 Hz path
    self.cruise_arbiter.read_params(self.params)
    self.icbm_latch.demanded = icbm_demanded(self.CP, self.params)

  def update_v_cruise_delta(self, long_press: bool, v_cruise_delta: float) -> tuple[bool, float]:
    if not self.custom_acc_enabled:
      v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
      return long_press, v_cruise_delta

    # Apply user-specified multipliers to the base increment
    short_increment = np.clip(self.short_increment, 1, 10)
    long_increment = np.clip(self.long_increment, 1, 10)

    actual_increment = long_increment if long_press else short_increment
    round_to_nearest = actual_increment in (5, 10)
    v_cruise_delta = v_cruise_delta * actual_increment

    return round_to_nearest, v_cruise_delta

  def get_minimum_set_speed(self, is_metric: bool) -> None:
    self.is_metric = is_metric
    if self.pcm_cruise_speed:
      self.v_cruise_min = V_CRUISE_MIN
      return

    # the stock ECU keeps the setpoint, so its own floor applies
    self.v_cruise_min = minimum_set_speed_ms(self.CP_SP, is_metric) * CV.MS_TO_KPH

  def update_icbm_latch(self, CS: car.CarState, enabled: bool) -> None:
    # Quiet = disengaged with no cruise button down or changing. Both modes then hold the
    # dash's setpoint and every button timer (cruise.py's included, which only runs while
    # ICBM is active) has settled at zero, so nothing carries across the switch.
    buttons_quiet = not any(self.enable_button_timers.values()) and \
                    not any(b.type.raw in self.enable_button_timers for b in CS.buttonEvents)
    if not self.icbm_latch.update(enabled or CS.cruiseState.enabled or not buttons_quiet):
      return
    cloudlog.event("icbm activation", active=self.icbm_latch.active)
    self._clear_reconcile()
    self.adoption_baseline_kph = None
    self.get_minimum_set_speed(self.is_metric)
    self.cruise_arbiter.set_icbm_active(self.icbm_latch.active)

  def _clear_reconcile(self) -> None:
    self.reconcile_frames = 0
    self.reconcile_allowed = False
    self.reconcile_floor = False

  def update_enabled_state(self, CS: car.CarState, enabled: bool) -> bool:
    # tracked in both modes: the ICBM latch waits for them to settle
    update_manual_button_timers(CS, self.enable_button_timers)
    self.update_icbm_latch(CS, enabled)
    if self.sunny_sla:
      self._track_sla_undo(CS, enabled)
      # Decide at button-down. A press already in progress when the prompt opens
      # keeps its usual manual increment, even if it is released during the prompt.
      for b in CS.buttonEvents:
        if b.pressed:
          self._sla_confirm_presses.discard(b.type.raw)
          if enabled and self.sla_state == SpeedLimitAssistState.preActive and (
            (b.type.raw == ButtonType.accelCruise and self.req_plus) or
            (b.type.raw == ButtonType.decelCruise and self.req_minus)
          ):
            self._sla_confirm_presses.add(b.type.raw)

    # special enabled state for non pcmCruiseSpeed, unchanged for non pcmCruise
    if not self.pcm_cruise_speed:
      button_pressed = any(self.enable_button_timers[k] > 0 for k in self.enable_button_timers)

      if enabled and not self.enabled_prev:
        self.enabled_prev = not button_pressed
        enabled = False
      elif not enabled:
        self.enabled_prev = enabled

      enabled = enabled and self.enabled_prev

    # the arbiter runs on the enabled computed above, not the raw flag: on non-pcmCruiseSpeed
    # cars "enabled" is suppressed until the engaging button releases, and the session must
    # not start mid-engage-hold
    self.update_cruise_arbiter(CS, enabled)
    return enabled

  def _track_sla_undo(self, CS, enabled: bool) -> None:
    # The 100 Hz button owner also owns long-press repeats. Never turn a
    # press that began before the automatic adjustment into an undo.
    self._undo_allowed = (enabled and CS.cruiseState.available and not CS.cruiseState.standstill and
                          not CS.brakePressed and not CS.gasPressed and
                          not any(b.pressed and b.type.raw == ButtonType.cancel for b in CS.buttonEvents))
    if not enabled or not CS.cruiseState.available or self.sla_state == SpeedLimitAssistState.disabled:
      self._dismissed_kph = None
    if (not self._undo_allowed or self.sla_state != SpeedLimitAssistState.active or
        self.update_speed_limit_final_last_changed or time.monotonic() >= self._undo_until or
        self.v_cruise_kph != round(self.speed_limit_final_last_kph, 1)):
      self._undo_from = None
      self._undo_button = None

    for b in CS.buttonEvents:
      key = b.type.raw
      if not b.pressed or key not in RECONCILE_BUTTONS:
        continue
      if self._consumed_button == key:
        self._consumed_button = None
      if self._undo_from is not None:
        opposite = ButtonType.decelCruise if self._undo_from < self.v_cruise_kph else ButtonType.accelCruise
        if key == opposite and self._undo_button is None:
          self._undo_button = key
        else:
          self._undo_from = None
          self._undo_button = None

  def handle_sla_hold(self, key: int, long_press: bool) -> bool:
    if self._consumed_button == key:
      return True  # consume every repeat until a new button-down
    if self._undo_from is None or self._undo_button != key or not long_press:
      self._undo_from = None
      self._undo_button = None
      self._dismissed_kph = None
      return False

    self._set_setpoint(self._undo_from)
    self._dismissed_kph = self.v_cruise_kph
    self._undo_from = None
    self._undo_button = None
    self._consumed_button = key
    return True

  def publish_sla_dismissal(self, cs_sp) -> None:
    # This platform has no active arbiter. Use its existing card-to-planner
    # dismissal signal so the 20 Hz planner need not infer a hold from samples.
    if self.sunny_sla and self._dismissed_kph is not None:
      session = cs_sp.zoompilot.cruiseSession
      session.state = SpeedLimitAssistState.inactive
      session.lastIntent = CruiseIntent.dismiss
      session.vCap = float(self._dismissed_kph * CV.KPH_TO_MS)

  def update_speed_limit_assist_v_cruise_non_pcm(self) -> None:
    if not self.sunny_sla:
      return  # the arbiter updates the setpoint in update_cruise_arbiter
    if self.sla_state in SESSION_ACTIVE_STATES and (self.prev_sla_state not in SESSION_ACTIVE_STATES or
                                                    self.update_speed_limit_final_last_changed):
      before = self.v_cruise_kph
      self.v_cruise_kph = np.clip(round(self.speed_limit_final_last_kph, 1), self.v_cruise_min, V_CRUISE_MAX)
      # A changed target can also be adopted directly from inactive after an
      # undo or timeout. Driver confirmations always come from preActive.
      automatic = self.prev_sla_state in (SpeedLimitAssistState.active, SpeedLimitAssistState.inactive)
      if (automatic and self._undo_allowed and self.update_speed_limit_final_last_changed and
          self.v_cruise_min <= before <= V_CRUISE_MAX and before != self.v_cruise_kph and
          not any(self.enable_button_timers[k] for k in RECONCILE_BUTTONS)):
        self._undo_from = float(before)
        self._undo_until = time.monotonic() + SLA_UNDO_WINDOW
      self._dismissed_kph = None
    elif self.sla_state == SpeedLimitAssistState.preActive:
      self._dismissed_kph = None

    self.prev_sla_state = self.sla_state
    self.prev_speed_limit_final_last_kph = self.speed_limit_final_last_kph

  def reconcile_setpoint_with_dash(self, CS: car.CarState) -> None:
    if self.pcm_cruise_speed or not self.CP.pcmCruise:
      return

    if not CS.cruiseState.available or self.v_cruise_kph in (V_CRUISE_UNSET, -1):
      self.reconcile_frames = 0
      self.reconcile_floor = False
      return

    pressed = any(self.enable_button_timers[b] > 0 for b in RECONCILE_BUTTONS)
    if not pressed and self.reconcile_frames <= 0:
      return

    dash_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH  # the displayed number, what the buttons step
    if pressed:
      if any(self.enable_button_timers[b] == 1 for b in RECONCILE_BUTTONS):
        # verdict per press start, before the press's own ECU effect lands; the arbiter's
        # pre-frame snapshot is the session state the press was aimed at
        agree_setpoint = abs(dash_kph - self.v_cruise_kph) <= RECONCILE_AGREE_KPH
        sla_session = self.cruise_arbiter.state_prev_frame in SESSION_ACTIVE_STATES
        agree_sla = sla_session and abs(dash_kph - self.cruise_arbiter.slf_kph) <= RECONCILE_AGREE_KPH
        self.reconcile_allowed = agree_setpoint or agree_sla
        if self.cruise_arbiter.last_intent == CruiseIntent.dismiss and self.enable_button_timers[ButtonType.decelCruise] == 1:
          self.reconcile_floor = True
      self.reconcile_frames = RECONCILE_SETTLE_FRAMES
    else:
      self.reconcile_frames -= 1

    if self.reconcile_allowed:
      # never adopt while a limiter drives the plan, ICBM is stepping the dash, or a
      # confirm prompt is pending (the frozen dash is not the driver's answer)
      regime_ok = (self.lp_source == LongitudinalPlanSource.cruise
                   and self.icbm_state not in (IcbmState.increasing, IcbmState.decreasing)
                   and not self.cruise_arbiter.prompting)
      if regime_ok and dash_kph > 1:
        self._set_setpoint(dash_kph)

    if self.reconcile_floor and not pressed and self.reconcile_frames <= 0:
      # After a decrement dismisses a session, only lower the baseline to the settled dash
      # value so the servo cannot undo the driver's request.
      self.reconcile_floor = False
      if not self.cruise_arbiter.prompting and dash_kph > 1:
        self._set_setpoint(min(self.v_cruise_kph, dash_kph))

  def update_speed_limit_assist(self, is_metric, LP_SP: custom.LongitudinalPlanSP) -> None:
    if self.sunny_sla:
      resolver = LP_SP.speedLimit.resolver
      self.has_speed_limit = resolver.speedLimitValid or resolver.speedLimitLastValid
      self.speed_limit_final_last = LP_SP.speedLimit.resolver.speedLimitFinalLast
      self.speed_limit_final_last_kph = self.speed_limit_final_last * CV.MS_TO_KPH
      self.sla_state = LP_SP.speedLimit.assist.state
      self.req_plus, self.req_minus = compare_cluster_target(self.v_cruise_cluster_kph * CV.KPH_TO_MS,
                                                             self.speed_limit_final_last, is_metric)
      return

    self.cruise_arbiter.is_metric = is_metric
    # a plain copy of the resolver fields, so repeating it on an unchanged plan is a no-op
    self.cruise_arbiter.update_limit(LP_SP)

  @property
  def update_speed_limit_final_last_changed(self) -> bool:
    return self.has_speed_limit and bool(self.speed_limit_final_last_kph != self.prev_speed_limit_final_last_kph)

  def update_plan_regime(self, LP_SP: custom.LongitudinalPlanSP, CC_SP: custom.CarControlSP) -> None:
    # the plan/actuation regime the reconciler gates on; card feeds it right before the
    # reconciler runs (CardExt.update_v_cruise_post)
    self.lp_source = LP_SP.longitudinalPlanSource
    self.icbm_state = CC_SP.intelligentCruiseButtonManagement.state

  def update_speed_limit_assist_pre_active_confirmed(self, button_type) -> bool:
    if self.sunny_sla:
      return button_type in self._sla_confirm_presses

    # upstream's hook in the increment path: a confirm- or dismiss-owned press carries
    # session semantics, and the ECU's own step comes back via dash reconciliation, so
    # incrementing here would count it twice
    return self.cruise_arbiter.press_owned(button_type)

  def update_cruise_arbiter(self, CS: car.CarState, enabled: bool) -> None:
    if not self.cruise_arbiter.applicable:
      return

    v_cruise_prev = self.v_cruise_kph
    v_cruise_kph = self.cruise_arbiter.step(CS, enabled, self.v_cruise_kph, self.v_cruise_cluster_kph)
    if self.cruise_arbiter.adopted_this_frame:
      # the arbiter wrote the setpoint; on ICBM cars the ECU's own +1 from the confirm
      # press must not be re-adopted over it
      self._set_setpoint(v_cruise_kph)
      self._clear_reconcile()
      if not self.cruise_arbiter.op_owns_setpoint and self.v_cruise_kph > v_cruise_prev:
        self.adoption_baseline_kph = v_cruise_prev
        self.adoption_target_kph = self.v_cruise_kph
    elif self.adoption_baseline_kph is not None:
      self._settle_adoption(CS, enabled)

  def _set_setpoint(self, v_cruise_kph: float) -> None:
    self.v_cruise_kph = float(np.clip(round(v_cruise_kph, 1), self.v_cruise_min, V_CRUISE_MAX))
    self.v_cruise_cluster_kph = self.v_cruise_kph

  def _settle_adoption(self, CS: car.CarState, enabled: bool) -> None:
    """A dismiss before the dash reached a confirmed limit gives the confirm back: the setpoint
    returns to max(pre-confirm setpoint, dash), which the reconciler's agreement check then
    accepts, so the ECU's step from the press is followed. Left alone, the limit stays the
    setpoint the servo walks the dash to, 7 mph over what the driver dialed (route 0000011c
    t=1677.5). A curve-lowered dash falls back to the old baseline."""
    dash_kph = CS.cruiseState.speedCluster * CV.MS_TO_KPH
    if self.cruise_arbiter.last_intent == CruiseIntent.dismiss:
      self._set_setpoint(max(self.adoption_baseline_kph, dash_kph))
      self.adoption_baseline_kph = None
      return
    conv = 1. if self.is_metric else CV.KPH_TO_MPH
    if not enabled or round(dash_kph * conv) >= round(self.adoption_target_kph * conv) \
       or self.cruise_arbiter.state not in SESSION_ACTIVE_STATES:
      # arrived, disengaged (the ECU's setpoint takes over), or the session moved on to a
      # new limit's prompt: the driver's confirm stands
      self.adoption_baseline_kph = None
