import math
import time

import pyray as rl

from openpilot.system.ui.lib.text_draw import draw_text_ui_style


def ev_drive_power_text(sm, started_frame):
  if not getattr(sm, "valid", {}).get("carState", False):
    return None
  if sm.recv_frame["carState"] < started_frame or not 0.0 <= time.monotonic() - sm.recv_time["carState"] <= 0.25:
    return None
  cs = sm["carState"]
  if not getattr(cs, "evDrivePowerEstimateValid", False) or not math.isfinite(cs.evDrivePowerEstimateKw):
    return None
  power = round(cs.evDrivePowerEstimateKw, 1)
  return f"~ {power:+.1f} kW" if power else "~ 0.0 kW"


def draw_ev_drive_power(sm, started_frame, rect, font):
  text = ev_drive_power_text(sm, started_frame)
  if text is not None:
    draw_text_ui_style(text, rect.x + rect.width - 16, rect.y + rect.height - 40, 24, rl.WHITE,
                       font=font, border_width=2.0, align="right_top")
