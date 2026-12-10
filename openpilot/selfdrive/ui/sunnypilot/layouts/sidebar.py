"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

import raylib_nb as rl
import time
from dataclasses import dataclass
from openpilot.selfdrive.ui.ui_state import ui_state, ChestnutState
from openpilot.sunnypilot.sunnylink.api import UNREGISTERED_SUNNYLINK_DONGLE_ID
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr_noop
from openpilot.system.ui.lib.text_measure import measure_text_cached


PING_TIMEOUT_NS = 80_000_000_000  # 80 seconds in nanoseconds
METRIC_HEIGHT = 126
METRIC_MARGIN = 30
METRIC_START_Y = 300
HOME_BTN = rl.Rectangle(60, 860, 180, 180)

# [EGPU_ICON_SHRINK_20261208] The chestnut badge used to fill the whole 180x180 home button, which
# left only 2.5 px between the icon and the temperature line under it - white text right against a
# bright icon is unreadable. Shrink the badge and centre icon + text as one block inside the button.
CHESTNUT_ICON_WIDTH = 140
CHESTNUT_ICON_HEIGHT = 104

# [EGPU_INFO_20261207] The GPU badge only reports the sunnypilot chestnut state, so it goes green as
# soon as the dock enumerates. This line carries the real numbers underneath it: the SMU edge
# temperature and socket power, written by the modeld Sampler into /data/ford_params. Those two
# keys are not registered in params_keys.h, so the file has to be read directly instead of through
# Params.get(), which raises UnknownKeyName for them.
EGPU_INFO_FONT_SIZE = 34
EGPU_INFO_GAP = 10
EGPU_INFO_TTL = 1.0
EGPU_PARAM_DIRS = ("/data/ford_params", "/data/params/d", "/dev/shm/params")

# [EGPU_INFO_BIGGER_20261208] icon + gap + text, anchored to the top of HOME_BTN (860..1040) instead
# of centred in it: centring only leaves 16 px of slack, which is not enough room for a font this
# size, and the badge sat low enough that the numbers under it were hard to read at a glance.
# Icon 864..968, text 978..1012, 28 px of margin left underneath.
CHESTNUT_ICON_Y = HOME_BTN.y + 4
EGPU_INFO_Y = CHESTNUT_ICON_Y + CHESTNUT_ICON_HEIGHT + EGPU_INFO_GAP


def read_egpu_param(key: str) -> str | None:
  for d in EGPU_PARAM_DIRS:
    try:
      with open(f"{d}/{key}") as f:
        return f.read().strip()
    except OSError:
      continue
  return None


# Color scheme
class Colors:
  WHITE = rl.WHITE
  WHITE_DIM = rl.Color(255, 255, 255, 85)
  GRAY = rl.Color(84, 84, 84, 255)

  # Status colors
  GOOD = rl.WHITE
  WARNING = rl.Color(218, 202, 37, 255)
  DANGER = rl.Color(201, 34, 49, 255)
  PROGRESS = rl.Color(0, 134, 233, 255)
  DISABLED = rl.Color(128, 128, 128, 255)

  # UI elements
  METRIC_BORDER = rl.Color(255, 255, 255, 85)
  BUTTON_NORMAL = rl.WHITE
  BUTTON_PRESSED = rl.Color(255, 255, 255, 166)


@dataclass(slots=True)
class MetricData:
  label: str
  value: str
  color: rl.Color

  def update(self, label: str, value: str, color: rl.Color):
    self.label = label
    self.value = value
    self.color = color


class SidebarSP:
  def __init__(self):
    self._sunnylink_status = MetricData(tr_noop("SUNNYLINK"), tr_noop("OFFLINE"), Colors.WARNING)
    self._chestnut_green_img = gui_app.texture("icons_mici/chestnut_green.png", CHESTNUT_ICON_WIDTH, CHESTNUT_ICON_HEIGHT)
    self._chestnut_default_img = gui_app.texture("icons_mici/chestnut.png", CHESTNUT_ICON_WIDTH, CHESTNUT_ICON_HEIGHT)
    self._chestnut_orange_img = gui_app.texture("icons_mici/chestnut_orange.png", CHESTNUT_ICON_WIDTH, CHESTNUT_ICON_HEIGHT)
    # (monotonic, temp, power); refreshed at most once a second, never per frame
    self._egpu_info_cache: tuple[float, str | None, str | None] = (0.0, None, None)

  def _update_sunnylink_status(self):
    if not ui_state.params.get_bool("SunnylinkEnabled"):
      self._sunnylink_status.update(tr_noop("SUNNYLINK"), tr_noop("DISABLED"), Colors.DISABLED)
      return

    last_ping = ui_state.params.get("LastSunnylinkPingTime") or 0
    dongle_id = ui_state.params.get("SunnylinkDongleId")

    is_online = last_ping and (time.monotonic_ns() - last_ping) < PING_TIMEOUT_NS
    is_temp_fault = ui_state.params.get_bool("SunnylinkTempFault")
    is_registering = not is_temp_fault and dongle_id in (None, "", UNREGISTERED_SUNNYLINK_DONGLE_ID)

    # Determine status/color pair based on priority
    if last_ping:
      status, color = (tr_noop("ONLINE"), Colors.GOOD) if is_online else (tr_noop("ERROR"), Colors.DANGER)
    elif is_temp_fault:
      status, color = (tr_noop("FAULT"), Colors.WARNING)
    elif is_registering:
      status, color = (tr_noop("REGIST..."), Colors.PROGRESS)
    else:
      status, color = (tr_noop("OFFLINE"), Colors.DANGER)

    self._sunnylink_status.update(tr_noop("SUNNYLINK"), status, color)

  def _get_home_icon(self, default_img: rl.Texture) -> tuple[rl.Texture, rl.Vector2, float]:
    default_pos = rl.Vector2(HOME_BTN.x, HOME_BTN.y)
    state = ui_state.chestnut_state
    if state == ChestnutState.DISCONNECTED:
      return default_img, default_pos, 1.0

    if state == ChestnutState.LOADING:
      icon = self._chestnut_default_img
      opacity = 0.35 + 0.65 * (0.5 - 0.5 * math.cos(rl.get_time() * 6.0))
    elif state in (ChestnutState.UNCOMPILED, ChestnutState.FAILED):
      icon, opacity = self._chestnut_orange_img, 1.0
    else:
      icon, opacity = self._chestnut_green_img, 1.0

    x = HOME_BTN.x + (HOME_BTN.width - icon.width) / 2
    y = CHESTNUT_ICON_Y
    return icon, rl.Vector2(x, y), opacity

  def _draw_metrics_w_sunnylink(self, rect: rl.Rectangle, _temp, _panda, _connect):
    metrics = [_temp, _panda, _connect, self._sunnylink_status]
    start_y = int(rect.y) + METRIC_START_Y
    available_height = max(0, int(HOME_BTN.y) - METRIC_MARGIN - METRIC_HEIGHT - start_y)
    spacing = available_height / max(1, len(metrics) - 1)

    return metrics, start_y, spacing

  def _draw_chestnut_info(self, rect: rl.Rectangle) -> None:
    if ui_state.chestnut_state == ChestnutState.DISCONNECTED:
      return

    now = time.monotonic()
    t, temp, power = self._egpu_info_cache
    if now - t > EGPU_INFO_TTL:
      temp = read_egpu_param("dp_egpu_temp")
      power = read_egpu_param("dp_egpu_power")
      self._egpu_info_cache = (now, temp, power)

    parts = []
    if temp:
      parts.append(f"{temp}\u00b0C")
    if power:
      parts.append(f"{power}W")
    txt = " ".join(parts) if parts else "--"
    col = Colors.WHITE if parts else Colors.DISABLED

    # [EGPU_INFO_BIGGER_20261208] semi-bold: at this size the regular weight reads thin against a
    # bright badge, and these two numbers are meant to be caught with a glance off the road.
    w = measure_text_cached(self._font_bold, txt, EGPU_INFO_FONT_SIZE).x
    cx = HOME_BTN.x + HOME_BTN.width / 2
    rl.draw_text_ex(self._font_bold, txt, rl.Vector2(cx - w / 2, EGPU_INFO_Y), EGPU_INFO_FONT_SIZE, 0, col)
