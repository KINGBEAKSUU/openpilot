"""Map rendering demand from a fresh, actively running Jetlink nav model."""
import json
import math
from pathlib import Path
import time

STATUS = Path('/dev/shm/carrot-jetlink-model.json')


def _gv80_noa_active():
  try:
    from openpilot.common.params import Params
    from openpilot.common.noa_mutual_exclusion import should_mask_nav_map_for_gv80
    return should_mask_nav_map_for_gv80(Params())
  except Exception:
    return False


def jetlink_map_demand(path=STATUS, now=None):
  if _gv80_noa_active():
    return False
  try:
    value = json.loads(path.read_text())
    updated = value.get('updated')
    now = time.monotonic() if now is None else now
    return (value.get('active') is True and value.get('nav_model') is True and
            type(updated) in (int, float) and math.isfinite(updated) and 0 <= now - updated < 2.5)
  except (OSError, ValueError, TypeError, AttributeError):
    return False
