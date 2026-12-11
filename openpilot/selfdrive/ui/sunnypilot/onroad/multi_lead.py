"""
Ford multi-lead vehicle display (FORD_MULTI_LEAD_20261203).

Draws the nearest radar target in each of three lanes -- left lane, ego lane,
right lane -- as a car outline with its own absolute speed.

Data source: radarTracks.points (Car.RadarData), published by radard at 20 Hz.

Why NOT modelV2.leadsV3
-----------------------
leadsV3 holds ONE lead at three time offsets (LEAD_T_OFFSETS = [0, 2, 4]); it
is not three distinct vehicles.  Measured on route 0000014c--49718b5fa9--11:

    lead0  prob=0.24  x=17.5  v=3.97
    lead1  prob=0.09  x=16.8  v=3.83   <- same target, t = 2 s
    lead2  prob=0.02  x= 2.1  v=0.69   <- same target, t = 4 s

Why NOT radarState.leadLeft / leadRight
---------------------------------------
radard.get_lead_side() filters on dRel < SIDE_LEAD_D_MAX (10 m), so it is a
blind-spot detector, not an adjacent-lane lead.  Measured values on the same
route were dRel 5.5-6.8 m with vRel ~ -11 m/s, i.e. roadside clutter.

Clutter rejection
-----------------
MR76 reports guardrails and lamp posts as long-lived merged clusters whose
centroid sits at a constant range.  Measured on the same route:

    dRel 6.1 .. 9.8 m (constant) while vRel ~ -vEgo  ->  physically impossible

so every track must satisfy  d(range)/dt ~= vRel.  That single physical check
removes the whole roadside class without needing RCS or object class, neither
of which is carried by RadarData.RadarPoint.

Ford MR76 sign convention
-------------------------
opendbc/car/ford/radar_interface.py (DistLat -> yRel) documents
    yRel < 0 -> left,  yRel > 0 -> right
The stock UI already depends on this: onroad/model_renderer.py passes -yRel
into _map_to_screen(), where +y is left.

Scope
-----
Pure display.  Nothing here feeds controlsd, card, pandad or the safety model.
Toggle is stored in /data/ford_params/MultiLeadDisplay (0 = off, default off).

Fallback source (2026-12-06)
---------------------------
The factory CCM/MRR stopped transmitting on 2026-12-05 19:29:15, so radard
publishes no radarTracks at all and this display went blank.  When
radarTracks is missing, the tracker instead consumes the add-on MR76 stream
that mr76d already writes to /dev/shm/mr76_targets.json -- same bus, still
alive.  The two sources are never mixed: switching resets the tracker.

    MultiLeadLabel        0 = speed (default), 1 = distance, 2 = distance+speed
    MultiLeadMr76LatSign  1 = mr76d y matches radarTracks yRel (default),
                          -1 flips left/right if the MR76 is mounted mirrored

Distance tiers (2026-12-08)
---------------------------
Every lead is classified by range and the whole glyph reacts, so a closing
vehicle is readable at a glance without reading numbers:

    DANGER  d < 15 m    red, thickest outline, pulsing halo, biggest label
    NEAR    15-32 m     amber, medium outline
    FAR     d >= 32 m   teal, thin outline, smallest

A horizontal range bar under each car fills up as the gap shrinks, and the
label is two-tier (large distance, small speed) drawn above the car so it
never collides with the bottom edge at close range.
"""

import json
import math
import os
import time

import numpy as np
import raylib_nb as rl

from openpilot.common.constants import CV
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached

PARAM_KEY = "MultiLeadDisplay"
PARAM_DIRS = ("/data/ford_params", "/dev/shm/params", "/data/params/d")

LANE_LEFT, LANE_EGO, LANE_RIGHT = 0, 1, 2
N_LANES = 3

# --- geometry / filtering (metres) ---------------------------------------
EGO_HALF_WIDTH = 2.0      # |y| below this counts as the ego lane
LANE_OUTER = 4.3          # |y| above this is shoulder / guardrail territory
DIST_MIN = 5.0
DIST_MAX = 90.0
SPEED_SANE = 60.0         # reject |vRel| beyond this

# --- track quality --------------------------------------------------------
MIN_CONFIRM_SEC = 1.8     # a track must survive this long to be drawn
TRACK_TIMEOUT = 8         # frames without a valid update before dropping
RANGE_RATE_TOL = 6.0      # |d(range)/dt - vRel| above this = clutter
Y_JUMP_MAX = 0.60         # max lateral step per update

# --- animation ------------------------------------------------------------
ALPHA_RISE = 0.10
ALPHA_FALL = 0.06

# --- visual ---------------------------------------------------------------
FONT_SIZE = 54            # base size for the distance number
TEXT_GAP = 10
TEXT_COLOR = (255, 214, 10)   # fallback amber for the speed line

# --- distance tiers -------------------------------------------------------
TIER_DANGER, TIER_NEAR, TIER_FAR = 0, 1, 2
DANGER_D = 15.0           # m
NEAR_D = 32.0             # m

# per-tier: (r, g, b), outline thickness, size multiplier, label scale
_TIER_STYLE = {
  TIER_DANGER: ((242, 56, 56), 5.5, 1.05, 1.14),
  TIER_NEAR:   ((255, 172, 28), 4.0, 1.02, 1.00),
  TIER_FAR:    ((58, 205, 165), 3.0, 0.86, 0.88),
}

SIZE_MAX = 54.0           # hard cap so a close lead never swallows the view
PULSE_HZ = 2.2            # danger halo blink rate
CLOSING_VREL = -4.0       # m/s, closing faster than this adds a chevron

# [MULTI_LEAD_TEXTONLY_20261211] Numbers only. The halo, the car silhouette, the closing chevrons
# and the range bar are all skipped -- they are what sat under the speed/distance label. The label
# still uses sz/cy for its geometry, so the text stays exactly where it was on screen.
SHOW_CAR_GRAPHICS = False

# --- fallback source: MR76 (2026-12-06) ----------------------------------
# The factory CCM/MRR stopped transmitting on 2026-12-05 19:29:15, so radard
# publishes no radarTracks and this display went blank.  The add-on MR76 on
# the same bus is still alive; mr76d already tracks it and writes
# /dev/shm/mr76_targets.json as [(d, y, v, cls), ...] at ~20 Hz.
# Only used when radarTracks is missing -- never mixed with the fused source.
MR76_PATH = "/dev/shm/mr76_targets.json"
MR76_MAX_AGE = 0.35       # s, older than this is treated as no data
MR76_READ_TTL = 0.08      # s, don't re-parse the file every render frame
MR76_CONFIRM_SEC = 0.5    # mr76d already requires MIN_HITS, so shorter here
MR76_MATCH_D = 3.0        # m, nearest-neighbour gate when re-associating
MR76_MATCH_Y = 1.0        # m
MR76_LAT_SIGN_KEY = "MultiLeadMr76LatSign"
LABEL_KEY = "MultiLeadLabel"   # 0 = speed (default), 1 = distance, 2 = both


def _read_param(key, default=None):
  for d in PARAM_DIRS:
    try:
      with open(os.path.join(d, key)) as f:
        return f.read().strip()
    except Exception:
      continue
  return default


def multi_lead_enabled() -> bool:
  try:
    return int(float(_read_param(PARAM_KEY, "0"))) != 0
  except (TypeError, ValueError):
    return False


def _label_mode() -> int:
  try:
    return int(float(_read_param(LABEL_KEY, "0")))
  except (TypeError, ValueError):
    return 0


_MR76_CACHE = {"t": -1e9, "targets": None}


def read_mr76_targets():
  """Fresh [(d, y, v)] from mr76d, or None when unavailable/stale.

  Cached for MR76_READ_TTL so the 60 Hz render loop does not re-parse JSON.
  """
  now = time.monotonic()
  if now - _MR76_CACHE["t"] < MR76_READ_TTL:
    return _MR76_CACHE["targets"]

  _MR76_CACHE["t"] = now
  out = None
  try:
    with open(MR76_PATH) as f:
      data = json.load(f)
    age = time.time() - float(data.get("t", 0.0))
    if bool(data.get("fresh", False)) and age <= MR76_MAX_AGE:
      sign = float(_read_param(MR76_LAT_SIGN_KEY, "1") or "1")
      pts = []
      for item in data.get("targets") or []:
        if not isinstance(item, (list, tuple)) or len(item) < 3:
          continue
        pts.append((float(item[0]), float(item[1]) * sign, float(item[2])))
      out = pts
  except Exception:
    out = None

  _MR76_CACHE["targets"] = out
  return out


def lane_of(y_rel: float):
  """Ford convention: yRel < 0 is left, yRel > 0 is right."""
  ay = abs(y_rel)
  if ay > LANE_OUTER:
    return None
  if ay < EGO_HALF_WIDTH:
    return LANE_EGO
  return LANE_LEFT if y_rel < 0.0 else LANE_RIGHT


def tier_of(d: float) -> int:
  if d < DANGER_D:
    return TIER_DANGER
  if d < NEAR_D:
    return TIER_NEAR
  return TIER_FAR


class _Track:
  __slots__ = ("d", "y", "v", "age", "stale")

  def __init__(self):
    self.d = 0.0
    self.y = 0.0
    self.v = 0.0
    self.age = 0.0
    self.stale = 0

  def push(self, d: float, y: float, v: float, dt: float) -> bool:
    """Feed one observation.  Returns False when it is physically implausible."""
    if self.age > 0.0:
      # A rejected observation must NOT refresh the track, otherwise clutter
      # that is rejected forever would stay selected on a frozen last value.
      if abs(y - self.y) > Y_JUMP_MAX:
        return False
      if dt > 0.0 and abs((d - self.d) / dt - v) > RANGE_RATE_TOL:
        return False
    self.d = d
    self.y = y
    self.v = v
    self.age += dt
    self.stale = 0
    return True


class MultiLeadTracker:
  def __init__(self):
    self._tracks: dict[int, _Track] = {}
    self._alpha = [0.0] * N_LANES
    self._sel: list[_Track | None] = [None] * N_LANES
    self._last_now = 0.0
    self._next_id = 0

  def reset(self):
    self._tracks.clear()
    self._sel = [None] * N_LANES
    self._alpha = [0.0] * N_LANES
    self._last_now = 0.0
    self._next_id = 0

  def update(self, radar_tracks, v_ego: float, now: float):
    dt = now - self._last_now if self._last_now > 0.0 else 0.1
    self._last_now = now
    if not (0.02 <= dt <= 0.5):
      dt = 0.1

    # 1. ingest
    for p in radar_tracks.points:
      d = float(p.dRel)
      y = float(p.yRel)
      v = float(p.vRel)
      if not (np.isfinite(d) and np.isfinite(y) and np.isfinite(v)):
        continue
      if d < DIST_MIN or d > DIST_MAX or abs(y) > LANE_OUTER or abs(v) > SPEED_SANE:
        continue
      tid = int(p.trackId)
      t = self._tracks.get(tid)
      if t is None:
        t = _Track()
        self._tracks[tid] = t
      t.push(d, y, v, dt)

    # 2. age out
    for tid in list(self._tracks.keys()):
      t = self._tracks[tid]
      t.stale += 1
      if t.stale > TRACK_TIMEOUT:
        del self._tracks[tid]

    # 3. pick the nearest confirmed target per lane
    self._select(MIN_CONFIRM_SEC)

    # 4. fade
    self._fade()

  def update_from_targets(self, targets, now: float):
    """MR76 fallback: re-associate anonymous (d, y, v) tuples by proximity.

    mr76d does not expose track ids, so identity is maintained here with a
    greedy nearest-neighbour match.  The same physical gates as the radar
    path apply, so clutter behaves the same way.
    """
    dt = now - self._last_now if self._last_now > 0.0 else 0.1
    self._last_now = now
    if not (0.02 <= dt <= 0.5):
      dt = 0.1

    pool = list(self._tracks.items())
    used: set[int] = set()
    touched: set[int] = set()

    for d, y, v in targets:
      if not (np.isfinite(d) and np.isfinite(y) and np.isfinite(v)):
        continue
      if d < DIST_MIN or d > DIST_MAX or abs(y) > LANE_OUTER or abs(v) > SPEED_SANE:
        continue

      best_tid = None
      best_cost = 1e9
      for tid, t in pool:
        if tid in used:
          continue
        dd = abs(d - t.d)
        dy = abs(y - t.y)
        if dd > MR76_MATCH_D or dy > MR76_MATCH_Y:
          continue
        cost = dd + 2.0 * dy
        if cost < best_cost:
          best_cost = cost
          best_tid = tid

      if best_tid is None:
        t = _Track()
        t.push(d, y, v, 0.0)
        t.age = dt
        self._next_id += 1
        self._tracks[self._next_id] = t
        touched.add(self._next_id)
      else:
        used.add(best_tid)
        t = self._tracks[best_tid]
        if t.push(d, y, v, dt):
          touched.add(best_tid)
        else:
          # Rejected observation: drop the track instead of freezing it.
          self._tracks.pop(best_tid, None)

    for tid in list(self._tracks.keys()):
      if tid in touched:
        continue
      t = self._tracks[tid]
      t.stale += 1
      if t.stale > TRACK_TIMEOUT:
        del self._tracks[tid]

    self._select(MR76_CONFIRM_SEC)
    self._fade()

  def _select(self, confirm_sec: float):
    best: list[_Track | None] = [None] * N_LANES
    for t in self._tracks.values():
      if t.age < confirm_sec or t.stale > 1:
        continue
      lane = lane_of(t.y)
      if lane is None:
        continue
      cur = best[lane]
      if cur is None or t.d < cur.d:
        best[lane] = t
    self._sel = best

  def _fade(self):
    for i in range(N_LANES):
      if self._sel[i] is not None:
        self._alpha[i] = min(1.0, self._alpha[i] + ALPHA_RISE)
      else:
        self._alpha[i] = max(0.0, self._alpha[i] - ALPHA_FALL)

  def selected(self):
    return [(self._sel[i], self._alpha[i]) for i in range(N_LANES)]


_TRACKER = MultiLeadTracker()


# ---------------------------------------------------------------------------
# drawing helpers
# ---------------------------------------------------------------------------

def _draw_car_outline(cx: float, cy: float, sz: float, fill, line, thickness: float):
  """Convex hexagonal rear-view car silhouette centred on (cx, cy)."""
  w = sz * 0.42
  h = sz * 0.50
  pts = [
    rl.Vector2(cx - w, cy + h * 0.45),
    rl.Vector2(cx - w, cy - h * 0.10),
    rl.Vector2(cx - w * 0.62, cy - h * 0.55),
    rl.Vector2(cx + w * 0.62, cy - h * 0.55),
    rl.Vector2(cx + w, cy - h * 0.10),
    rl.Vector2(cx + w, cy + h * 0.45),
  ]
  rl.draw_triangle_fan(pts, len(pts), fill)
  for i in range(len(pts)):
    rl.draw_line_ex(pts[i], pts[(i + 1) % len(pts)], thickness, line)


def _draw_halo(cx: float, cy: float, sz: float, rgb, k: float, alpha: int):
  """Expanding ring used to make a DANGER lead impossible to miss.

  Kept tight (0.70x car size) so it never swallows the range bar or the label.
  """
  base = sz * 0.70
  radius = base * (1.0 + 0.45 * k)
  fade = int(alpha * (1.0 - k) * 0.55)
  if fade <= 0:
    return
  rl.draw_ring(rl.Vector2(cx, cy), radius * 0.80, radius, 0.0, 360.0, 28,
               rl.Color(rgb[0], rgb[1], rgb[2], fade))


def _draw_range_bar(cx: float, y: float, width: float, d: float, rgb, alpha: int):
  """Horizontal bar whose fill grows as the gap shrinks."""
  bar_h = 7.0
  x0 = cx - width * 0.5
  # trough: solid black so the fill reads over a red halo too
  rl.draw_rectangle_rounded(rl.Rectangle(x0, y, width, bar_h), 0.9, 4,
                            rl.Color(0, 0, 0, int(alpha * 0.80)))
  frac = float(np.clip(1.0 - (d - DIST_MIN) / (DIST_MAX - DIST_MIN), 0.06, 1.0))
  fw = max(3.0, width * frac)
  bright = (min(255, rgb[0] + 60), min(255, rgb[1] + 60), min(255, rgb[2] + 60))
  rl.draw_rectangle_rounded(rl.Rectangle(x0, y, fw, bar_h), 0.9, 4,
                            rl.Color(bright[0], bright[1], bright[2], alpha))
  # tip highlight
  rl.draw_rectangle_rounded(rl.Rectangle(x0 + fw - 3.0, y, 3.0, bar_h), 0.9, 4,
                            rl.Color(255, 255, 255, int(alpha * 0.9)))


def _draw_label_bg(x: float, y: float, w: float, h: float, alpha: int):
  """Dark rounded plate behind a label so it stays readable over any colour."""
  rl.draw_rectangle_rounded(rl.Rectangle(x - 7, y - 5, w + 14, h + 10), 0.32, 6,
                            rl.Color(0, 0, 0, int(alpha * 0.62)))


def _draw_closing_chevron(cx: float, cy: float, sz: float, rgb, alpha: int):
  """Two stacked down-chevrons above the car = closing fast."""
  w = sz * 0.30
  for k in range(2):
    yy = cy - sz * (0.72 + 0.16 * k)
    a = int(alpha * (1.0 - 0.35 * k))
    if a <= 0:
      continue
    p1 = rl.Vector2(cx - w, yy - w * 0.55)
    p2 = rl.Vector2(cx, yy)
    p3 = rl.Vector2(cx + w, yy - w * 0.55)
    rl.draw_line_ex(p1, p2, 4.0, rl.Color(rgb[0], rgb[1], rgb[2], a))
    rl.draw_line_ex(p2, p3, 4.0, rl.Color(rgb[0], rgb[1], rgb[2], a))


def _text(font, s: str, x: float, y: float, size: float, color, shadow_a: int):
  rl.draw_text_ex(font, s, rl.Vector2(x + 2, y + 2), size, 0,
                  rl.Color(0, 0, 0, shadow_a))
  rl.draw_text_ex(font, s, rl.Vector2(x, y), size, 0, color)


class _Target:
  """Plain view of one lead used by the renderer."""
  __slots__ = ("d", "y", "v")

  def __init__(self, d: float, y: float, v: float):
    self.d = d
    self.y = y
    self.v = v


_LAST_SRC = {"name": None}


def _use_source(name: str):
  """Reset the tracker when the data source changes so tracks never mix."""
  if _LAST_SRC["name"] != name:
    _TRACKER.reset()
    _LAST_SRC["name"] = name


def draw_multi_lead(renderer, sm, radar_state, rect) -> bool:
  """Returns True when this renderer owns the lead display this frame."""
  if not multi_lead_enabled():
    _TRACKER.reset()
    _LAST_SRC["name"] = None
    return False

  path = getattr(renderer, '_path', None)
  if path is None or path.raw_points.size == 0:
    return False

  raw = path.raw_points
  v_ego = float(sm['carState'].vEgo)
  cam_off = float(getattr(renderer, '_camera_offset', 0.0))
  z_off = float(getattr(renderer, '_path_offset_z', 0.0))

  if sm.valid['radarTracks']:
    _use_source('radar')
    now = float(sm.logMonoTime['radarTracks']) * 1e-9
    _TRACKER.update(sm['radarTracks'], v_ego, now)
  else:
    # Factory CCM is offline: fall back to the add-on MR76 (mr76d JSON).
    try:
      targets = read_mr76_targets()
    except Exception:
      targets = None
    if targets is None:
      _TRACKER.reset()
      _LAST_SRC["name"] = None
      return False
    _use_source('mr76')
    _TRACKER.update_from_targets(targets, time.monotonic())
    if all(t is None for t, _ in _TRACKER.selected()):
      return False

  lanes: list[list] = [[t, a] for t, a in _TRACKER.selected()]

  # The ego lane uses the fused lead (vision + radar) when radard has one: it
  # is far more reliable than an unfused radar track and is what the chevron
  # used to draw.
  if radar_state is not None and radar_state.leadOne.present and radar_state.leadOne.dRel <= DIST_MAX * 1.3:
    lo = radar_state.leadOne
    lanes[LANE_EGO] = [_Target(float(lo.dRel), float(lo.yRel), float(lo.vRel)), 1.0]

  metric = bool(ui_state.is_metric)
  multiplier = CV.MS_TO_KPH if metric else CV.MS_TO_MPH
  unit = 'km/h' if metric else 'mph'
  font = gui_app.font(FontWeight.SEMI_BOLD)
  mode = _label_mode()
  wall = time.monotonic()
  placed: list[tuple[float, float, float, float]] = []   # label collision boxes

  def _nudge(bx, by, bw, bh):
    """Push a label up until it no longer overlaps an already placed one."""
    for _ in range(4):
      hit = None
      for (px_, py_, pw_, ph_) in placed:
        if abs((bx + bw / 2) - (px_ + pw_ / 2)) < (bw + pw_) / 2 and \
           abs((by + bh / 2) - (py_ + ph_ / 2)) < (bh + ph_) / 2:
          hit = py_
          break
      if hit is None:
        break
      by = hit - bh - 6
    return by

  for lane, (track, alpha) in enumerate(lanes):
    if track is None or alpha <= 0.01:
      continue

    idx = renderer._get_path_length_idx(raw[:, 0], track.d)
    z = float(raw[idx, 2]) if idx < len(raw) else 0.0
    pt = renderer._map_to_screen(track.d, -track.y + cam_off, z + z_off)
    if pt is None:
      continue

    tier = tier_of(track.d)
    rgb, thickness, size_mul, label_mul = _TIER_STYLE[tier]

    # size: near cars are physically bigger, then the tier multiplier exaggerates it
    base_sz = float(np.clip((25 * 30) / (track.d / 3 + 30), 15.0, 30.0) * 2.35)
    sz = min(base_sz * size_mul, SIZE_MAX)

    cx = float(np.clip(pt[0], sz * 0.55, rect.width - sz * 0.55))
    cy = float(min(pt[1], rect.height - sz * 1.15))

    a = int(255 * alpha)

    # DANGER pulses; the ego lane is always filled more solidly than neighbours
    if SHOW_CAR_GRAPHICS:
      if tier == TIER_DANGER:
        pulse = 0.5 + 0.5 * math.sin(wall * 2.0 * math.pi * PULSE_HZ)
      else:
        pulse = 0.0

      fill_a = int(a * (0.55 if lane == LANE_EGO else 0.32))
      line_a = a
      if tier == TIER_DANGER:
        fill_a = int(fill_a * (0.70 + 0.45 * pulse))
        line_a = int(a * (0.72 + 0.28 * pulse))

      if tier == TIER_DANGER:
        _draw_halo(cx, cy, sz, rgb, pulse, a)

      fill = rl.Color(rgb[0], rgb[1], rgb[2], fill_a)
      line = rl.Color(min(255, rgb[0] + 20), min(255, rgb[1] + 20), min(255, rgb[2] + 20), line_a)
      _draw_car_outline(cx, cy, sz, fill, line, thickness)

      # closing fast -> chevrons above the car
      if track.v < CLOSING_VREL:
        _draw_closing_chevron(cx, cy, sz, rgb, a)

      # range bar just under the car
      bar_w = sz * 1.55
      bar_y = cy + sz * 0.62
      _draw_range_bar(cx, bar_y, bar_w, track.d, rgb, a)

    # --- label: distance (large) + speed (small), placed above the car ------
    dist_txt = f"{track.d:.0f}m"
    speed = max(0.0, (track.v + v_ego) * multiplier)
    spd_txt = f"{speed:.0f} {unit}"

    # Beyond 45 m the three lanes converge on screen; a full two-line label
    # would collide with its neighbours, so far leads show distance only.
    far_simple = track.d > 45.0
    d_size = float(np.clip(sz * 0.88, 18.0, 52.0)) * label_mul
    if far_simple:
      d_size = float(np.clip(d_size, 17.0, 24.0))

    if mode == 0 and not far_simple:
      ts = measure_text_cached(font, spd_txt, d_size, 0)
      bw, bh = ts.x, ts.y
      bx = float(np.clip(cx - bw / 2, 8, max(8, rect.width - bw - 8)))
      by = cy - sz * 0.58 - TEXT_GAP - bh
      if by < 6:
        by = cy + sz * 0.66 + 8
      by = _nudge(bx, by, bw, bh)
      placed.append((bx, by, bw, bh))
      _draw_label_bg(bx, by, bw, bh, a)
      _text(font, spd_txt, bx, by, d_size, rl.Color(255, 255, 255, a), int(a * 0.9))
    else:
      s_size = d_size * 0.50
      d_ts = measure_text_cached(font, dist_txt, d_size, 0)
      s_ts = measure_text_cached(font, spd_txt, s_size, 0)
      bw = d_ts.x if far_simple else max(d_ts.x, s_ts.x)
      bh = d_ts.y if far_simple else d_ts.y + s_ts.y + 2
      by = cy - sz * 0.58 - TEXT_GAP - bh
      if by < 6:
        by = cy + sz * 0.66 + 8
      bx = float(np.clip(cx - bw / 2, 8, max(8, rect.width - bw - 8)))
      by = _nudge(bx, by, bw, bh)
      placed.append((bx, by, bw, bh))
      _draw_label_bg(bx, by, bw, bh, a)
      _text(font, dist_txt, bx + (bw - d_ts.x) / 2, by, d_size,
            rl.Color(255, 255, 255, a), int(a * 0.9))
      if mode != 1 and not far_simple:
        _text(font, spd_txt, bx + (bw - s_ts.x) / 2, by + d_ts.y + 2, s_size,
              rl.Color(rgb[0], rgb[1], rgb[2], a), int(a * 0.85))

  return True
