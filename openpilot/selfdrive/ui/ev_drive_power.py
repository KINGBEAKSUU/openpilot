import math
import time

import pyray as rl

from openpilot.system.ui.lib.text_draw import draw_text_ui_style


def _ev_drive_power_kw(sm, started_frame, now):
  if not getattr(sm, "valid", {}).get("carState", False):
    return None
  if sm.recv_frame["carState"] < started_frame or not 0.0 <= now - sm.recv_time["carState"] <= 0.25:
    return None
  cs = sm["carState"]
  if not getattr(cs, "evDrivePowerEstimateValid", False) or not math.isfinite(cs.evDrivePowerEstimateKw):
    return None
  return cs.evDrivePowerEstimateKw


class EvDrivePowerDisplay:
  def __init__(self):
    self._power = None
    self._updated_at = 0.0
    self._started_frame = None

  def draw(self, sm, started_frame, rect, font):
    now = time.monotonic()
    power = _ev_drive_power_kw(sm, started_frame, now)
    if power is None:
      self._power = None
      return
    if self._power is None or self._started_frame != started_frame or now - self._updated_at >= 1.0:
      self._power = power
      self._updated_at = now
      self._started_frame = started_frame

    color = rl.WHITE
    if self._power > 0:
      color = rl.Color(255, 218, 64, 255)
    elif self._power < 0:
      color = rl.Color(112, 255, 200, 255)
    display_power = int(math.copysign(math.floor(abs(self._power) + 0.5), self._power))
    text = f"{display_power:+d} kW" if display_power else "0 kW"
    draw_text_ui_style(text, rect.x + rect.width - 3, rect.y + rect.height - 3, 24 * 0.85, color,
                       font=font, border_width=1.7, shadow_offset=2.0, align="right_bottom", y_offset=0.0)
