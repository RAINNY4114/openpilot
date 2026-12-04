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
"""

import os

import numpy as np
import pyray as rl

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
FONT_SIZE = 54
TEXT_GAP = 10
TEXT_COLOR = (255, 214, 10)   # amber-yellow, reads well over any road surface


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


def lane_of(y_rel: float):
  """Ford convention: yRel < 0 is left, yRel > 0 is right."""
  ay = abs(y_rel)
  if ay > LANE_OUTER:
    return None
  if ay < EGO_HALF_WIDTH:
    return LANE_EGO
  return LANE_LEFT if y_rel < 0.0 else LANE_RIGHT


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

  def reset(self):
    self._tracks.clear()
    self._sel = [None] * N_LANES
    self._alpha = [0.0] * N_LANES
    self._last_now = 0.0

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
    best: list[_Track | None] = [None] * N_LANES
    for t in self._tracks.values():
      if t.age < MIN_CONFIRM_SEC or t.stale > 1:
        continue
      lane = lane_of(t.y)
      if lane is None:
        continue
      cur = best[lane]
      if cur is None or t.d < cur.d:
        best[lane] = t

    self._sel = best

    # 4. fade
    for i in range(N_LANES):
      if best[i] is not None:
        self._alpha[i] = min(1.0, self._alpha[i] + ALPHA_RISE)
      else:
        self._alpha[i] = max(0.0, self._alpha[i] - ALPHA_FALL)

  def selected(self):
    return [(self._sel[i], self._alpha[i]) for i in range(N_LANES)]


_TRACKER = MultiLeadTracker()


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


class _Target:
  """Plain view of one lead used by the renderer."""
  __slots__ = ("d", "y", "v")

  def __init__(self, d: float, y: float, v: float):
    self.d = d
    self.y = y
    self.v = v


def draw_multi_lead(renderer, sm, radar_state, rect) -> bool:
  """Returns True when this renderer owns the lead display this frame."""
  if not multi_lead_enabled():
    _TRACKER.reset()
    return False

  if not sm.valid['radarTracks']:
    return False

  path = getattr(renderer, '_path', None)
  if path is None or path.raw_points.size == 0:
    return False

  raw = path.raw_points
  v_ego = float(sm['carState'].vEgo)
  cam_off = float(getattr(renderer, '_camera_offset', 0.0))
  z_off = float(getattr(renderer, '_path_offset_z', 0.0))
  now = float(sm.logMonoTime['radarTracks']) * 1e-9

  _TRACKER.update(sm['radarTracks'], v_ego, now)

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

  for lane, (track, alpha) in enumerate(lanes):
    if track is None or alpha <= 0.01:
      continue

    idx = renderer._get_path_length_idx(raw[:, 0], track.d)
    z = float(raw[idx, 2]) if idx < len(raw) else 0.0
    pt = renderer._map_to_screen(track.d, -track.y + cam_off, z + z_off)
    if pt is None:
      continue

    sz = float(np.clip((25 * 30) / (track.d / 3 + 30), 15.0, 30.0) * 2.35)
    cx = float(np.clip(pt[0], sz * 0.5, rect.width - sz * 0.5))
    cy = float(min(pt[1], rect.height - sz * 1.1))

    a = int(255 * alpha)
    if lane == LANE_EGO:
      fill = rl.Color(201, 34, 49, int(a * 0.55))
      line = rl.Color(201, 34, 49, a)
    else:
      fill = rl.Color(90, 150, 220, int(a * 0.35))
      line = rl.Color(140, 190, 240, a)

    _draw_car_outline(cx, cy, sz, fill, line, 2.5)

    speed = max(0.0, (track.v + v_ego) * multiplier)
    text = f"{speed:.0f} {unit}"
    ts = measure_text_cached(font, text, FONT_SIZE, 0)
    tx = int(np.clip(cx - ts.x / 2, 8, max(8, rect.width - ts.x - 8)))
    ty = int(min(cy + sz * 0.62 + TEXT_GAP, rect.height - ts.y - 8))
    shadow = rl.Color(0, 0, 0, int(a * 0.85))
    rl.draw_text_ex(font, text, rl.Vector2(tx + 3, ty + 3), FONT_SIZE, 0, shadow)
    rl.draw_text_ex(font, text, rl.Vector2(tx, ty), FONT_SIZE, 0,
                    rl.Color(TEXT_COLOR[0], TEXT_COLOR[1], TEXT_COLOR[2], a))

  return True
