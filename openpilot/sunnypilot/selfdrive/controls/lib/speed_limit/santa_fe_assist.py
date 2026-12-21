"""Confirmation policy for the Santa Fe Hybrid with an openpilot-owned set speed."""
import time

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import OffsetType
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import (
  CRUISE_BUTTONS_MINUS, CRUISE_BUTTONS_PLUS, PRE_ACTIVE_GUARD_PERIOD, SpeedLimitAssist, SpeedLimitAssistState as State, SpeedLimitSource,
)
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import MapNotice, SANTA_FE_MAP_TIMEOUT

Event = custom.OnroadEventSP.EventName
CruiseIntent = custom.CarStateZP.CruiseSession.CruiseIntent
AUTO_STEP = 10. * CV.MPH_TO_MS
NOTICE_MIN = 0.65  # allow the 0.46 s low sound to finish
NOTICE_MAX = 2.0  # seconds before the predicted decision
REPEAT_WINDOW = 5.  # seconds since the previous accepted change
PLUS = sum(1 << b for b in CRUISE_BUTTONS_PLUS)
MINUS = sum(1 << b for b in CRUISE_BUTTONS_MINUS)
BUTTONS = PLUS | MINUS
# Card stores a setpoint in 0.1 km/h steps. Allow half a step plus float32 wire precision.
WIRE_EPS = 1e-5
SETPOINT_EPS = 0.05 * CV.KPH_TO_MS + WIRE_EPS


class SantaFeSpeedLimitAssist(SpeedLimitAssist):
  def __init__(self, CP, CP_SP, resolver):
    super().__init__(CP, CP_SP)
    self.resolver = resolver
    self._previous_target = 0.
    self._previous_preview = False
    self._candidate: tuple[int, float, float, float] | None = None
    self._auto_from: float | None = None
    self._correction_allowed = False
    self._automatic_change = False
    self._dismissed: float | None = None
    self._dismissed_limit = 0.
    self._prompt_from = 0.
    self._manual = False
    self._manual_direction = 0
    self._manual_until = 0.
    self._last_toggle = 0
    self._approach: MapNotice | None = None
    self._approaching = False
    self._notice_given = False
    self._dismiss_seen = False
    self._override = False
    self._last_change = -float("inf")
    self._pressed = 0
    self._sample_time = 0.
    self._toggle = 0
    self._prompt_start = 0.
    self._neutral = False
    self._down = 0

  def update_buttons(self, release_toggle: int) -> None:
    # Do not feed the upstream half-second release cache on this path.
    self._toggle = release_toggle & BUTTONS

  def sample_buttons(self, pressed: int, timestamp: float) -> None:
    self._pressed = pressed & BUTTONS
    self._sample_time = timestamp

  @property
  def speed_limit_changed(self) -> bool:
    # Compare resolved targets, including offsets. Losing and reacquiring the
    # very same limit is not a second speed change.
    return self._speed_limit > 0. and abs(self._speed_limit_final_last - self._previous_target) > WIRE_EPS

  @property
  def v_cruise_cluster_changed(self) -> bool:
    # Card acknowledging our own setpoint must not interrupt the active session
    # or fire a duplicate activation chime.
    if self.state == State.active and abs(self.v_cruise_cluster - self._previous_target) <= SETPOINT_EPS:
      return False
    return super().v_cruise_cluster_changed

  def _baseline(self, cluster: float) -> float:
    # Recover the exact setpoint before card rounding, including after a skipped target.
    reference = self._previous_target if self._dismissed is None else self._dismissed
    if abs(cluster - reference) <= SETPOINT_EPS:
      return reference
    return cluster

  def _needs_press(self, current: float, target: float) -> bool:
    change = abs(target - current)
    if change <= SETPOINT_EPS:
      return False
    if self._pressed or self._override:
      return True
    if target > current and (self._previous_preview or self.resolver.using_map_preview):
      return True
    step = AUTO_STEP
    if self.resolver.offset_type == OffsetType.percentage:
      step *= 1. + self.resolver.offset_value / 100.
    if change > step + WIRE_EPS:
      return True
    # The only exception to the repeat guard is an exact downward correction
    # of our own automatic increase, with the increased setting still in effect.
    correction = (self._correction_allowed and self._auto_from is not None and target < current and
                  abs(target - self._auto_from) <= WIRE_EPS and abs(current - self._previous_target) <= SETPOINT_EPS)
    return not correction and time.monotonic() - self._last_change < REPEAT_WINDOW

  @property
  def apply_confirm_speed_threshold(self) -> bool:
    return self._needs_press(self._baseline(self.v_cruise_cluster), self._speed_limit_final_last)

  def prepare(self, session, long_enabled: bool, override: bool, cluster: float) -> None:
    self._override = override
    if not long_enabled or not self.enabled or override or self._pressed:
      self._correction_allowed = False
    if session.lastIntent != CruiseIntent.dismiss:
      self._dismiss_seen = False
    if not long_enabled or not self.enabled:
      self._dismissed = None
    elif (not self._manual and session.lastIntent == CruiseIntent.dismiss and not self._dismiss_seen and
          self.state in (State.active, State.inactive) and abs(session.vCap - cluster) <= SETPOINT_EPS and
          abs(cluster - self._previous_target) > SETPOINT_EPS):
      # Card consumed an undo hold. Suspend SLA for this one target, even
      # through a temporary map outage. A manual adjustment ends this exception.
      self._dismiss_seen = True
      self._dismissed = self._auto_from if self._auto_from is not None and abs(cluster - self._auto_from) <= SETPOINT_EPS else cluster
      self._dismissed_limit = self.resolver.speed_limit_last
      self._correction_allowed = False
      self.state = State.inactive

  def defer_map_rise(self, sm) -> bool:
    # Executed after source selection but before the resolver publishes a target.
    # Never postpone a prompt (especially one just inside the five-second window).
    r = self.resolver
    current = self._baseline(sm['carState'].vCruiseCluster * CV.KPH_TO_MS)
    target = r.speed_limit + r.speed_limit_offset
    prior, self._candidate = self._candidate, None
    if not sm['carControl'].enabled or not self.enabled or r.source != SpeedLimitSource.map:
      return False
    # Preserve an already published reading across float32 jitter. Publishing
    # a phantom change would request another chime and disarm card's undo.
    if (r.speed_limit > 0. and r.speed_limit_last > 0. and r.speed_limit != r.speed_limit_last and
        abs(r.speed_limit - r.speed_limit_last) <= WIRE_EPS and abs(target - r.speed_limit_final_last) <= WIRE_EPS):
      return True
    if ((self.state != State.active and self._dismissed is None) or
        (self._dismissed is not None and abs(r.speed_limit - self._dismissed_limit) <= WIRE_EPS) or
        r.speed_limit_last <= 0. or target <= current + SETPOINT_EPS or
        abs(target - self._previous_target) <= WIRE_EPS or self._needs_press(current, target)):
      return False

    stamp = sm.logMonoTime['liveMapDataSP']
    candidate = (stamp, r.speed_limit, target, current)
    # Adjacent float32 map readings can represent the same sign. Compare both
    # speeds at wire precision, still requiring an unchanged cruise baseline.
    if (prior is not None and 0 < stamp - prior[0] < SANTA_FE_MAP_TIMEOUT * 1e9 and
        abs(r.speed_limit - prior[1]) <= WIRE_EPS and abs(target - prior[2]) <= WIRE_EPS and current == prior[3]):
      return False
    self._candidate = candidate
    return True

  def _update_non_pcm_long_confirmed_state(self) -> bool:
    if self.state == State.preActive and self._speed_limit <= 0.:
      return False
    if not self._manual:
      if abs(self.v_cruise_cluster - self._speed_limit_final_last) <= SETPOINT_EPS:
        return True
      if self.state != State.preActive and self.target_set_speed_confirmed:
        return True
    if self.state != State.preActive or self.pre_active_timer <= 0:
      return False

    # Only a new press and release for this exact prompt counts. Require a neutral sample
    # after the prompt opens, including when a button was held across the change.
    released = self._toggle ^ self._release_toggle_prev
    self._release_toggle_prev = self._toggle
    age = time.monotonic() - self._sample_time
    if self._sample_time <= self._prompt_start or not 0. <= age <= 2 * DT_MDL:
      self._neutral = False
      self._down = 0
      return False

    required = PLUS if self._speed_limit_final_last > self.v_cruise_cluster else MINUS
    if not self._pressed:
      accepted = self._down != 0 and released == self._down and bool(released & required)
      self._neutral = True
      self._down = 0
      return accepted

    if self._neutral and not released and self._pressed & required and self._pressed.bit_count() == 1 and self._down in (0, self._pressed):
      self._down = self._pressed
    else:
      self._neutral = False
      self._down = 0
    return False

  def _manual_target_selected(self, moved: bool, changed: bool, released: int) -> bool:
    # A new sign matching a stationary setpoint must never clear an override.
    # Require a setpoint movement and the corresponding fresh button release.
    # The two messages can arrive a planner frame apart. A held button passing
    # through the target does not count until it is released on that setting.
    now = time.monotonic()
    if (not self._manual or self._state_prev != State.inactive or self.state != State.inactive or changed or self._override or
        self._speed_limit <= 0. or self.speed_limit_prev <= 0. or self.resolver.using_map_preview or
        self._previous_preview or not 0. <= now - self._sample_time <= 2 * DT_MDL):
      self._manual_direction = 0
      return False

    # Compare card's actual 0.1 km/h settings in display units. At half-unit
    # ties two adjacent settings can round to the same digit. A full step away
    # must still count as manual, even when both display the same number.
    target_kph = round(self._speed_limit_final_last * CV.MS_TO_KPH, 1)
    selected_kph = round(self.v_cruise_cluster * CV.MS_TO_KPH, 1)
    scale = 1. if self.is_metric else CV.KPH_TO_MPH
    step_kph = 1. if self.is_metric else round(CV.MPH_TO_KPH, 1)
    if round(selected_kph * scale) != round(target_kph * scale) or round(abs(selected_kph - target_kph), 1) >= step_kph:
      self._manual_direction = 0
      return False
    if moved:
      self._manual_direction = PLUS if self.v_cruise_cluster > self.v_cruise_cluster_prev else MINUS
      self._manual_until = now + 2 * DT_MDL
    if self._pressed and self._pressed.bit_count() == 1 and self._pressed & self._manual_direction:
      self._manual_until = now + 2 * DT_MDL
    elif self._pressed or now > self._manual_until:
      self._manual_direction = 0
    if released:
      match = not self._pressed and released.bit_count() == 1 and bool(released & self._manual_direction)
      self._manual_direction = 0
      return match
    return False

  def update_state_machine_non_pcm_long(self):
    self._automatic_change = False
    changed = self.speed_limit_changed
    manual_change = moved = False
    released = self._toggle ^ self._last_toggle
    self._last_toggle = self._toggle
    if not self.enabled or not self.long_enabled:
      self._dismissed = None
      self._manual = False
      self._candidate = None
    elif self.long_enabled_prev and self.v_cruise_cluster_prev > 0.:
      # Acknowledging our own change or undo is not a manual adjustment.
      moved = abs(self.v_cruise_cluster - self.v_cruise_cluster_prev) > SETPOINT_EPS
      expected = self._dismissed if self._dismissed is not None else self._previous_target
      manual_change = moved and abs(self.v_cruise_cluster - expected) > SETPOINT_EPS
      if manual_change:
        self._manual = True
        self._dismissed = None
        self._candidate = None
        self._correction_allowed = False
        if self.state == State.active:
          self.state = State.inactive

    if self._manual_target_selected(moved, changed, released):
      # Use the same active handoff as a matching initial engagement. No new
      # sign was accepted here, so preserve the repeat timer and never arm undo.
      self._manual = False
      self._correction_allowed = False
      self.state = State.active
      self._previous_target = self._speed_limit_final_last
      return True, True

    if self._dismissed is not None:
      if not changed or abs(self._speed_limit - self._dismissed_limit) <= WIRE_EPS:
        if self._speed_limit > 0.:
          self._previous_preview = self.resolver.using_map_preview
        return False, False
      # A new sign gets the usual checks against the setting actually retained.
      self._previous_target = self._dismissed
      self._dismissed = None
      self.state = State.active
    previous = self.state
    target = self._speed_limit_final_last
    new_prompt = changed or self.v_cruise_cluster_changed or (self._speed_limit > 0.) != (self.speed_limit_prev > 0.)
    if previous == State.preActive and (new_prompt or manual_change):
      self._start_prompt()

    enabled, active = super().update_state_machine_non_pcm_long()
    if self._manual and self.state == State.preActive and self.target_set_speed_confirmed:
      # No button direction is available when the displayed speeds coincide.
      # A coincidental match does not count as the driver's selection.
      self.state = State.inactive
      enabled, active = False, False
    if (self.state in (State.disabled, State.preActive) or self._pressed or self._override or
        (self.v_cruise_cluster_changed and abs(self.v_cruise_cluster - self._previous_target) > SETPOINT_EPS)):
      self._correction_allowed = False
    if self.state == State.disabled:
      self._last_change = -float("inf")
    elif self.state == State.preActive and previous != State.preActive:
      self._prompt_from = self._baseline(self.v_cruise_cluster)
      self._start_prompt()
    elif previous == State.preActive and self.state == State.inactive and not self._manual and self.pre_active_timer == 0:
      # An unanswered proposal skips this sign only. Keep the precise baseline
      # from before the prompt, never the setpoint we proposed but did not apply.
      self._dismissed = self._prompt_from
      self._dismissed_limit = self.resolver.speed_limit_last
    elif active and (previous == State.preActive or (previous == State.active and changed)):
      self._manual = False
      if abs(self.v_cruise_cluster - target) > SETPOINT_EPS:
        current = self._baseline(self.v_cruise_cluster)
        self._automatic_change = previous == State.active
        self._auto_from = current if self._automatic_change else None
        self._correction_allowed = self._automatic_change and target > current
        self._last_change = time.monotonic()
    if self._speed_limit > 0.:
      self._previous_preview = self.resolver.using_map_preview
    self._previous_target = target
    return enabled, active

  def _advance_notice(self) -> bool:
    # Confirm an approaching zone on consecutive map publications. Re-reading
    # the same message cannot corroborate it or produce repeated tones.
    notice = self.resolver.map_notice
    if (notice is None or self.resolver.source != SpeedLimitSource.map or self.resolver.using_map_preview or
        self._candidate is not None or self._manual or (self.state != State.active and self._dismissed is None)):
      self._approach = None
      self._approaching = self._notice_given = False
      return False
    prior, self._approach = self._approach, notice
    if (prior is None or abs(notice.current - prior.current) > WIRE_EPS or abs(notice.ahead - prior.ahead) > WIRE_EPS or
        abs(notice.target - prior.target) > WIRE_EPS or not 0 <= notice.stamp - prior.stamp < SANTA_FE_MAP_TIMEOUT * 1e9):
      self._approaching = self._notice_given = False
    elif notice.stamp > prior.stamp:
      self._approaching = notice.distance < prior.distance
    current = self._baseline(self.v_cruise_cluster)
    if (not self._approaching or self._notice_given or not NOTICE_MIN <= notice.seconds <= NOTICE_MAX or
        abs(notice.target - current) <= SETPOINT_EPS or self._needs_press(current, notice.target)):
      return False
    self._notice_given = True
    return True

  def update_events(self, events_sp) -> None:
    notice = self._advance_notice()
    # An offset-only adjustment can move the target without changing the sign.
    if self._automatic_change:
      self.update_active_event(events_sp)
    else:
      super().update_events(events_sp)
      if notice and self.state == self._state_prev:
        events_sp.add(Event.speedLimitPending)

  def _start_prompt(self) -> None:
    self._prompt_start = time.monotonic()
    self._release_toggle_prev = self._toggle
    self._neutral = False
    self._down = 0
    self.pre_active_timer = int(PRE_ACTIVE_GUARD_PERIOD[False] / DT_MDL)
