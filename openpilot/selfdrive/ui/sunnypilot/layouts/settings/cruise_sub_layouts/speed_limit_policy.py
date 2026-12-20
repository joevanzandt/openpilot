"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections.abc import Callable

import raylib_nb as rl
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import use_sunnypilot_sla
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import multiple_button_item_sp
from openpilot.system.ui.widgets.network import NavButton
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.sunnypilot.widgets import get_highlighted_description

SPEED_LIMIT_POLICY_BUTTONS = [tr("Car Only"), tr("Map Only"), tr("Auto")]

SPEED_LIMIT_POLICY_DESCRIPTIONS = [
  tr("Car Only: Use only the limit your car shows"),
  tr("Map Only: Use only the limit from the map"),
  tr("Auto: Follow the limit your car shows, and the map where it shows none. " +
     "The map also slows you before a lower limit ahead."),
]


SUNNY_SPEED_LIMIT_POLICY_BUTTONS = [tr("Car Only"), tr("Map Only"), tr("Car First"), tr("Map First"), tr("Combined")]

SUNNY_SPEED_LIMIT_POLICY_DESCRIPTIONS = [
  tr("Car Only: Use Speed Limit data only from Car"),
  tr("Map Only: Use Speed Limit data only from OpenStreetMaps"),
  tr("Car First: Use Speed Limit data from Car if available, else use from OpenStreetMaps"),
  tr("Map First: Use Speed Limit data from OpenStreetMaps if available, else use from Car"),
  tr("Combined: Use combined Speed Limit data from Car & OpenStreetMaps")
]


class SpeedLimitPolicyLayout(Widget):
  def __init__(self, back_btn_callback: Callable):
    super().__init__()
    self._back_button = NavButton(tr("Back"))
    self._back_button.set_click_callback(back_btn_callback)

    items = self._initialize_items()
    self._scroller = Scroller(items, line_separator=False, spacing=0)

  def _initialize_items(self):
    self._sunny_sla = use_sunnypilot_sla(ui_state.CP)
    self._speed_limit_policy = multiple_button_item_sp(
      title=lambda: tr("Speed Limit Source"),
      description=self._get_policy_description,
      buttons=SUNNY_SPEED_LIMIT_POLICY_BUTTONS if self._sunny_sla else SPEED_LIMIT_POLICY_BUTTONS,
      param="SpeedLimitPolicy",
      button_width=250,
    )

    items = [
      self._speed_limit_policy
    ]
    return items

  def _get_policy_description(self):
    descriptions = SUNNY_SPEED_LIMIT_POLICY_DESCRIPTIONS if self._sunny_sla else SPEED_LIMIT_POLICY_DESCRIPTIONS
    return get_highlighted_description(ui_state.params, "SpeedLimitPolicy", descriptions)

  def _render(self, rect):
    self._back_button.set_position(self._rect.x, self._rect.y + 20)
    self._back_button.render()

    content_rect = rl.Rectangle(rect.x, rect.y + self._back_button.rect.height + 40, rect.width, rect.height - self._back_button.rect.height - 40)
    self._scroller.render(content_rect)

  def show_event(self):
    # The UI may have been constructed before fingerprinting.
    if self._sunny_sla != use_sunnypilot_sla(ui_state.CP):
      self._scroller = Scroller(self._initialize_items(), line_separator=False, spacing=0)
    self._scroller.show_event()
    self._speed_limit_policy.show_description(True)
