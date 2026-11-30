import math
import time

import pyray as rl

from openpilot.system.ui.lib.text_draw import draw_text_ui_style


def _ev_drive_power_kw(sm, started_frame):
  if not getattr(sm, "valid", {}).get("carState", False):
    return None
  if sm.recv_frame["carState"] < started_frame or not 0.0 <= time.monotonic() - sm.recv_time["carState"] <= 0.25:
    return None
  cs = sm["carState"]
  if not getattr(cs, "evDrivePowerEstimateValid", False) or not math.isfinite(cs.evDrivePowerEstimateKw):
    return None
  return cs.evDrivePowerEstimateKw


def draw_ev_drive_power(sm, started_frame, rect, font):
  power = _ev_drive_power_kw(sm, started_frame)
  if power is None:
    return

  color = rl.WHITE
  if power > 0:
    color = rl.Color(255, 218, 64, 255)
  elif power < 0:
    color = rl.Color(112, 255, 200, 255)
  display_power = round(power, 1)
  text = f"~ {display_power:+.1f} kW" if display_power else "~ 0.0 kW"
  draw_text_ui_style(text, rect.x + rect.width - 16, rect.y + rect.height - 40, 24, color,
                     font=font, border_width=2.0, align="right_top")
