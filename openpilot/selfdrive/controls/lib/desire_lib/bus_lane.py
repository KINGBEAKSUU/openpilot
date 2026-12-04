"""Korea bus-only lane (버스전용차로) detection for automatic overtake gating.

Combines three complementary signals:
1. Gyeongbu Expressway (경부고속도로) dedicated Lane-1 bus-lane GPS corridor
   with Korea operating schedule (effective June 1, 2024):
   - Weekdays (Mon-Fri) 07:00-21:00 KST: Hannam Bridge South ~ Anseong IC
   - Weekends & KR public holidays 07:00-21:00 KST: Hannam Bridge South ~ Sintanjin IC
   - Lunar New Year (Seollal) & Chuseok holiday periods: extended 07:00-01:00 KST
   Only blocks moving into Lane 1 (current lane <= 2 or unknown); overtaking from
   Lane 3+ into Lane 2+ remains allowed.
2. Front-camera blue lane line detection (`leftLaneLine // 10 == 3`).
   Outside active Gyeongbu off-hours, a blue line on the immediate left blocks
   auto-overtake (with a short hold against transient color flickers).
3. External navigation SDI alert (`carrotMan.xSpdType == 9`, Bus-only lane zone).
"""

from datetime import date, datetime, timedelta
import math
from zoneinfo import ZoneInfo

KST = ZoneInfo("Asia/Seoul")

# Pure-mainline Gyeongbu Expressway centerline (OSM OSRM full geometry, RDP <= 100 m).
# Segment 1: Hannam Bridge South (한남대교 남단) -> Anseong IC (안성IC), active weekdays + weekends.
GYEONGBU_WEEKDAY_POLYLINE: tuple[tuple[float, float], ...] = (
  (37.51500, 127.01550),
  (37.50897, 127.01599),
  (37.47422, 127.02972),
  (37.43876, 127.06130),
  (37.39914, 127.10024),
  (37.38158, 127.10308),
  (37.24649, 127.10382),
  (37.23176, 127.10702),
  (37.21351, 127.09593),
  (37.17651, 127.09573),
  (37.14595, 127.08342),
  (37.13308, 127.08863),
  (37.11509, 127.11195),
  (37.07946, 127.12827),
  (37.07071, 127.13389),
  (37.03287, 127.13963),
  (37.01810, 127.14355),
  (36.99725, 127.15296),
)

# Segment 2: Anseong IC (안성IC) -> Sintanjin IC (신탄진IC), active weekends & public holidays.
GYEONGBU_WEEKEND_EXT_POLYLINE: tuple[tuple[float, float], ...] = (
  (36.99725, 127.15296),
  (36.98431, 127.15847),
  (36.94490, 127.18937),
  (36.88389, 127.18915),
  (36.86230, 127.18576),
  (36.84436, 127.17629),
  (36.83404, 127.17417),
  (36.82361, 127.16699),
  (36.80581, 127.16505),
  (36.79559, 127.16795),
  (36.77286, 127.17832),
  (36.76761, 127.18485),
  (36.76608, 127.20458),
  (36.76113, 127.21595),
  (36.75849, 127.21843),
  (36.74983, 127.21979),
  (36.74671, 127.22292),
  (36.74352, 127.23994),
  (36.73201, 127.26105),
  (36.73122, 127.26622),
  (36.73420, 127.28894),
  (36.72618, 127.30915),
  (36.72374, 127.32289),
  (36.71676, 127.34478),
  (36.71409, 127.34843),
  (36.70387, 127.34732),
  (36.68860, 127.35698),
  (36.68348, 127.36780),
  (36.67549, 127.37412),
  (36.65937, 127.37070),
  (36.62030, 127.38596),
  (36.60327, 127.41379),
  (36.59666, 127.42148),
  (36.58946, 127.42620),
  (36.57754, 127.42658),
  (36.55776, 127.43244),
  (36.53112, 127.43001),
  (36.52405, 127.43262),
  (36.51019, 127.42863),
  (36.47979, 127.43060),
  (36.47207, 127.42797),
  (36.46592, 127.41841),
  (36.46254, 127.41613),
  (36.44407, 127.41947),
  (36.44019, 127.41849),
)

GYEONGBU_LAT_MIN = 36.435
GYEONGBU_LAT_MAX = 37.520
GYEONGBU_LON_MIN = 127.005
GYEONGBU_LON_MAX = 127.440
GYEONGBU_CORRIDOR_MAX_DIST_M = 350.0
GYEONGBU_CORRIDOR_MAX_HEADING_DIFF_DEG = 45.0

BUS_LANE_START_HOUR = 7
BUS_LANE_END_HOUR = 21

# Fixed solar public holidays in South Korea (month, day).
KR_FIXED_HOLIDAYS: frozenset[tuple[int, int]] = frozenset({
  (1, 1),    # 신정
  (3, 1),    # 삼일절
  (5, 5),    # 어린이날
  (6, 6),    # 현충일
  (8, 15),   # 광복절
  (10, 3),   # 개천절
  (10, 9),   # 한글날
  (12, 25),  # 성탄절
})

# Lunar & substitute public holidays (2025-2028) for weekend-range extension.
KR_EXTRA_HOLIDAYS: frozenset[date] = frozenset({
  # 2025
  date(2025, 1, 28), date(2025, 1, 29), date(2025, 1, 30),
  date(2025, 3, 3), date(2025, 5, 6),
  date(2025, 10, 5), date(2025, 10, 6), date(2025, 10, 7), date(2025, 10, 8),
  # 2026
  date(2026, 2, 16), date(2026, 2, 17), date(2026, 2, 18),
  date(2026, 3, 2), date(2026, 5, 24), date(2026, 5, 25),
  date(2026, 8, 17),
  date(2026, 9, 24), date(2026, 9, 25), date(2026, 9, 26),
  date(2026, 10, 5),
  # 2027
  date(2027, 2, 6), date(2027, 2, 7), date(2027, 2, 8), date(2027, 2, 9),
  date(2027, 5, 13), date(2027, 8, 16),
  date(2027, 9, 14), date(2027, 9, 15), date(2027, 9, 16),
  date(2027, 10, 4), date(2027, 10, 11), date(2027, 12, 27),
  # 2028
  date(2028, 1, 26), date(2028, 1, 27), date(2028, 1, 28),
  date(2028, 5, 2),
  date(2028, 10, 2), date(2028, 10, 4), date(2028, 10, 5),
})

# Major holiday periods (Seollal & Chuseok, incl. eve) with extended 07:00-01:00 operation.
KR_MAJOR_HOLIDAY_DAYS: frozenset[date] = frozenset({
  # 2025 Seollal / Chuseok
  date(2025, 1, 27), date(2025, 1, 28), date(2025, 1, 29), date(2025, 1, 30),
  date(2025, 10, 4), date(2025, 10, 5), date(2025, 10, 6), date(2025, 10, 7), date(2025, 10, 8),
  # 2026 Seollal / Chuseok
  date(2026, 2, 15), date(2026, 2, 16), date(2026, 2, 17), date(2026, 2, 18),
  date(2026, 9, 23), date(2026, 9, 24), date(2026, 9, 25), date(2026, 9, 26),
  # 2027 Seollal / Chuseok
  date(2027, 2, 5), date(2027, 2, 6), date(2027, 2, 7), date(2027, 2, 8), date(2027, 2, 9),
  date(2027, 9, 13), date(2027, 9, 14), date(2027, 9, 15), date(2027, 9, 16),
  # 2028 Seollal / Chuseok
  date(2028, 1, 25), date(2028, 1, 26), date(2028, 1, 27), date(2028, 1, 28),
  date(2028, 10, 1), date(2028, 10, 2), date(2028, 10, 3), date(2028, 10, 4), date(2028, 10, 5),
})


def _segment_distance_and_bearing(lat: float, lon: float,
                                  a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float]:
  cos_lat = math.cos(math.radians((a[0] + b[0]) * 0.5))
  ax, ay = a[1] * 111320.0 * cos_lat, a[0] * 110540.0
  bx, by = b[1] * 111320.0 * cos_lat, b[0] * 110540.0
  px, py = lon * 111320.0 * cos_lat, lat * 110540.0
  dx, dy = bx - ax, by - ay
  l2 = dx * dx + dy * dy
  t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / l2)) if l2 > 0.0 else 0.0
  dist_m = math.hypot(px - (ax + t * dx), py - (ay + t * dy))
  bearing_deg = (math.degrees(math.atan2(dx, dy)) + 360.0) % 360.0
  return dist_m, bearing_deg


def _polyline_match(lat: float, lon: float, heading_deg: float | None,
                    polyline: tuple[tuple[float, float], ...]) -> bool:
  best_dist = math.inf
  best_bearing = 0.0
  for i in range(len(polyline) - 1):
    d, brg = _segment_distance_and_bearing(lat, lon, polyline[i], polyline[i + 1])
    if d < best_dist:
      best_dist = d
      best_bearing = brg
  if best_dist > GYEONGBU_CORRIDOR_MAX_DIST_M:
    return False
  if heading_deg is not None and math.isfinite(heading_deg):
    # Bidirectional alignment: matches either northbound or southbound along Gyeongbu,
    # while rejecting perpendicular crossing expressways (e.g. Yeongdong at Singal JC).
    diff = abs((heading_deg - best_bearing + 180.0) % 360.0 - 180.0)
    bidirectional_diff = min(diff, 180.0 - diff)
    if bidirectional_diff > GYEONGBU_CORRIDOR_MAX_HEADING_DIFF_DEG:
      return False
  return True


def gyeongbu_bus_lane_zone(lat: float, lon: float, heading_deg: float | None = None) -> str:
  """Return 'weekday' (Hannam-Anseong), 'weekend_ext' (Anseong-Sintanjin), or '' if outside."""
  if not (math.isfinite(lat) and math.isfinite(lon)):
    return ""
  if not (GYEONGBU_LAT_MIN <= lat <= GYEONGBU_LAT_MAX and GYEONGBU_LON_MIN <= lon <= GYEONGBU_LON_MAX):
    return ""
  if _polyline_match(lat, lon, heading_deg, GYEONGBU_WEEKDAY_POLYLINE):
    return "weekday"
  if _polyline_match(lat, lon, heading_deg, GYEONGBU_WEEKEND_EXT_POLYLINE):
    return "weekend_ext"
  return ""


def is_kr_weekend_or_holiday(day: date) -> bool:
  return (
    day.weekday() >= 5 or
    (day.month, day.day) in KR_FIXED_HOLIDAYS or
    day in KR_EXTRA_HOLIDAYS
  )


def gyeongbu_bus_lane_operating(zone: str, now_kst: datetime) -> bool:
  """True when the Gyeongbu Expressway bus-only lane is legally operating in `zone` at `now_kst`."""
  if zone not in ("weekday", "weekend_ext"):
    return False
  if now_kst.year < 2024:
    # Uninitialized system clock: fail-safe block inside the bus-lane corridor.
    return True

  today = now_kst.date()
  hour = now_kst.hour

  # Extended major holiday hours: 07:00 on major holiday through 01:00 next morning (full Hannam-Sintanjin).
  if hour < 1 and (today - timedelta(days=1)) in KR_MAJOR_HOLIDAY_DAYS:
    return True
  if today in KR_MAJOR_HOLIDAY_DAYS and hour >= BUS_LANE_START_HOUR:
    return True

  # Ordinary operating window: 07:00 <= t < 21:00 KST.
  if not (BUS_LANE_START_HOUR <= hour < BUS_LANE_END_HOUR):
    return False
  if zone == "weekday":
    return True
  return is_kr_weekend_or_holiday(today)


def extract_gps_position(carstate, carrotMan) -> tuple[float, float, float | None] | None:
  """Return (lat, lon, heading_deg_or_None) from stock vehicleGps or fused carrotMan GPS."""
  vgps = getattr(carstate, "vehicleGps", None)
  if vgps is not None and bool(getattr(vgps, "valid", False)):
    lat = float(getattr(vgps, "latitude", 0.0) or 0.0)
    lon = float(getattr(vgps, "longitude", 0.0) or 0.0)
    if math.isfinite(lat) and math.isfinite(lon) and (abs(lat) > 1.0 or abs(lon) > 1.0):
      hdg = float(getattr(vgps, "headingDeg", 0.0) or 0.0) if bool(getattr(vgps, "headingValid", False)) else None
      return lat, lon, hdg

  if carrotMan is not None:
    src = str(getattr(carrotMan, "positionSource", "") or "")
    lat = float(getattr(carrotMan, "xPosLat", 0.0) or 0.0)
    lon = float(getattr(carrotMan, "xPosLon", 0.0) or 0.0)
    if src != "none" and math.isfinite(lat) and math.isfinite(lon) and (abs(lat) > 1.0 or abs(lon) > 1.0):
      hdg = float(getattr(carrotMan, "xPosAngle", 0.0) or 0.0) if bool(getattr(carrotMan, "positionHeadingValid", False)) else None
      return lat, lon, hdg

  return None


def external_sdi_bus_lane_active(carrotMan) -> bool:
  """True when external navigation (e.g. CarrotMan/TMAP) reports a bus-only lane enforcement zone."""
  if carrotMan is None:
    return False
  sdi_type = int(getattr(carrotMan, "xSpdType", -1) or -1)
  sdi_dist = int(getattr(carrotMan, "xSpdDist", 0) or 0)
  if sdi_type == 9 and sdi_dist > 0:
    return True
  descr = str(getattr(carrotMan, "szSdiDescr", "") or "")
  return bool(sdi_dist > 0 and ("버스전용" in descr or "Bus-only" in descr))
