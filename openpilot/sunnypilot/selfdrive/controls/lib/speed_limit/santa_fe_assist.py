"""Confirmation policy for the Santa Fe Hybrid with an openpilot-owned set speed."""
import time

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import OffsetType
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import (
  CRUISE_BUTTONS_MINUS, CRUISE_BUTTONS_PLUS, PRE_ACTIVE_GUARD_PERIOD, SpeedLimitAssist, SpeedLimitAssistState as State,
)

AUTO_STEP = 10. * CV.MPH_TO_MS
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
    # If a new limit arrives on the same frame as card's acknowledgement of the last
    # target, run the repeat check. Otherwise retain the upstream state transitions.
    if self.state == State.active and self.speed_limit_changed and abs(self.v_cruise_cluster - self._previous_target) <= SETPOINT_EPS:
      return False
    return super().v_cruise_cluster_changed

  @property
  def apply_confirm_speed_threshold(self) -> bool:
    current = self.v_cruise_cluster
    if abs(current - self._previous_target) <= SETPOINT_EPS:
      current = self._previous_target  # recover the exact target before card's rounding
    step = AUTO_STEP
    if self.resolver.offset_type == OffsetType.percentage:
      step *= 1. + self.resolver.offset_value / 100.
    change = abs(self._speed_limit_final_last - current)
    if change <= SETPOINT_EPS:
      return False
    # If a preview disappears or its source changes before the zone arrives,
    # do not automatically raise cruise back to the old limit, even after 5 s.
    if (self._previous_preview or self.resolver.using_map_preview) and self._speed_limit_final_last > current:
      return True
    return bool(self._pressed or time.monotonic() - self._last_change < REPEAT_WINDOW or change > step + WIRE_EPS)

  def _update_non_pcm_long_confirmed_state(self) -> bool:
    if self.state == State.preActive and self._speed_limit <= 0.:
      return False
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

  def update_state_machine_non_pcm_long(self):
    previous = self.state
    target = self._speed_limit_final_last
    changed = self.speed_limit_changed
    new_prompt = changed or self.v_cruise_cluster_changed or (self._speed_limit > 0.) != (self.speed_limit_prev > 0.)
    if previous == State.preActive and new_prompt:
      self._start_prompt()

    enabled, active = super().update_state_machine_non_pcm_long()
    if self.state == State.disabled:
      self._last_change = -float("inf")
    elif self.state == State.preActive and previous != State.preActive:
      self._start_prompt()
    elif active and (previous == State.preActive or (previous == State.active and changed)):
      if abs(self.v_cruise_cluster - target) > SETPOINT_EPS:
        self._last_change = time.monotonic()
    if self._speed_limit > 0.:
      self._previous_preview = self.resolver.using_map_preview
    self._previous_target = target
    return enabled, active

  def _start_prompt(self) -> None:
    self._prompt_start = time.monotonic()
    self._release_toggle_prev = self._toggle
    self._neutral = False
    self._down = 0
    self.pre_active_timer = int(PRE_ACTIVE_GUARD_PERIOD[False] / DT_MDL)
