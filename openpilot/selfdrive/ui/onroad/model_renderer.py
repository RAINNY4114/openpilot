import colorsys
import os
import time
import numpy as np
import raylib_nb as rl
from dataclasses import dataclass, field
from openpilot.selfdrive.locationd.calibrationd import HEIGHT_INIT
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.polygon import draw_polygon, Gradient
from openpilot.system.ui.widgets import Widget

from openpilot.selfdrive.ui.sunnypilot.onroad.model_renderer import ChevronMetrics, ModelRendererSP
from openpilot.selfdrive.ui.sunnypilot.onroad.multi_lead import PARAM_DIRS, draw_multi_lead

CLIP_MARGIN = 500
MIN_DRAW_DISTANCE = 10.0
MAX_DRAW_DISTANCE = 100.0

STOCK_PATH_GRADIENT = Gradient(
  start=(0.0, 1.0),
  end=(0.0, 0.0),
  colors=[rl.Color(13, 248, 122, 102), rl.Color(114, 255, 92, 89), rl.Color(114, 255, 92, 0)],
  stops=[0.0, 0.5, 1.0],
)

# [FORD_LEAD_BOX_20261211] Occupancy box around the lead vehicle, ported from openpilot-lz/ford
# (`_update_lead_box`). It is NOT a pixel-accurate vision bbox: two points at +/- half_width_m
# around the lead's lateral offset are pushed through the same car-space transform as the path, so
# the box lands wherever the renderer already thinks that distance looks like. Radar first,
# modelV2.leadsV3 as the fallback -- the stock CCM/MRR is gone on this car and radard can go quiet.
FORD_LEAD_BOX_HALF_WIDTH_NEAR = 1.20    # m, used at FORD_LEAD_BOX_FULL_M
FORD_LEAD_BOX_HALF_WIDTH_FAR = 1.40     # m, used at FORD_LEAD_BOX_START_M
FORD_LEAD_BOX_HEIGHT_RATIO_NEAR = 0.70  # height = width * ratio, so the box stays car-shaped
FORD_LEAD_BOX_HEIGHT_RATIO_FAR = 0.62
FORD_LEAD_BOX_SMOOTH_NEAR = 0.55        # exponential smoothing, lower = snappier
FORD_LEAD_BOX_SMOOTH_FAR = 0.85
FORD_LEAD_BOX_START_M = 130.0           # beyond this the box is fully faded out
FORD_LEAD_BOX_FULL_M = 30.0             # inside this it is fully on
FORD_LEAD_BOX_TTC_START_S = 5.0
FORD_LEAD_BOX_TTC_FULL_S = 2.5
FORD_LEAD_BOX_MODEL_PROB = 0.55         # leadsV3 fallback confidence
FORD_LEAD_BOX_RGB_FAR = (255, 215, 0)   # gold
FORD_LEAD_BOX_RGB_NEAR = (255, 60, 0)   # orange-red
LEAD_BOX_KEY = "LeadBoxDisplay"         # /data/ford_params, 0 turns the box off

_LEAD_BOX_CFG = {"t": -1e9, "on": True}


def _read_ford_param(key: str, default: str) -> str:
  for d in PARAM_DIRS:
    try:
      with open(os.path.join(d, key)) as f:
        return f.read().strip()
    except OSError:
      continue
  return default


def _lead_box_enabled() -> bool:
  """Cached for a second: the toggle is a file, and this runs at render rate."""
  now = time.monotonic()
  if now - _LEAD_BOX_CFG["t"] > 1.0:
    _LEAD_BOX_CFG["t"] = now
    try:
      _LEAD_BOX_CFG["on"] = int(float(_read_ford_param(LEAD_BOX_KEY, "1"))) != 0
    except (TypeError, ValueError):
      _LEAD_BOX_CFG["on"] = True
  return bool(_LEAD_BOX_CFG["on"])


@dataclass
class ModelPoints:
  raw_points: np.ndarray = field(default_factory=lambda: np.empty((0, 3), dtype=np.float32))
  projected_points: np.ndarray = field(default_factory=lambda: np.empty((0, 2), dtype=np.float32))


@dataclass
class LeadVehicle:
  glow: list[tuple[float, float]] = field(default_factory=list)
  chevron: list[tuple[float, float]] = field(default_factory=list)
  fill_alpha: int = 0


class ModelRenderer(Widget, ChevronMetrics, ModelRendererSP):
  LANE_LINE_WIDTHS = (0.025, 0.025, 0.025, 0.025)
  ROAD_EDGE_WIDTH = 0.025

  def __init__(self):
    Widget.__init__(self)
    ChevronMetrics.__init__(self)
    ModelRendererSP.__init__(self)
    self._lane_line_probs = np.zeros(4, dtype=np.float32)
    self._road_edge_stds = np.zeros(2, dtype=np.float32)
    self._lead_vehicles = [LeadVehicle(), LeadVehicle()]
    self._path_offset_z = HEIGHT_INIT[0]
    self._counter = -1
    self._camera_offset = ui_state.params.get("CameraOffset", return_default=True) if ui_state.active_bundle else 0.0
    self._path_half_width = 0.9  # m

    # Initialize ModelPoints objects
    self._path = ModelPoints()
    self._lane_lines = [ModelPoints() for _ in range(4)]
    self._road_edges = [ModelPoints() for _ in range(2)]
    self._acceleration_x = np.empty((0,), dtype=np.float32)

    # [FORD_LEAD_BOX_20261211]
    self._lead_box_valid = False
    self._lead_box_alpha = 0.0
    self._lead_box_x = self._lead_box_y = self._lead_box_w = self._lead_box_h = 0.0
    self._lead_box_intensity = 0.0

    # Transform matrix (3x3 for car space to screen space)
    self._car_space_transform = np.zeros((3, 3), dtype=np.float32)
    self._transform_dirty = True
    self._clip_region = rl.Rectangle(0, 0, 0, 0)

    self._path_gradient = Gradient(
      start=(0.0, 1.0),  # Bottom of path
      end=(0.0, 0.0),  # Top of path
      colors=[],
      stops=[],
    )

  def set_transform(self, transform: np.ndarray):
    self._car_space_transform = transform.astype(np.float32)
    self._transform_dirty = True

  def _draw_offset(self) -> np.ndarray:
    return np.zeros(2, dtype=np.float32)

  def _render(self, rect: rl.Rectangle):
    sm = ui_state.sm

    # Check if data is up-to-date
    if not ui_state.received_since_started("extrinsicsCalibration") or not ui_state.received_since_started("modelV2"):
      return

    # Set up clipping region
    self._clip_region = rl.Rectangle(
      rect.x - CLIP_MARGIN, rect.y - CLIP_MARGIN, rect.width + 2 * CLIP_MARGIN, rect.height + 2 * CLIP_MARGIN
    )

    # Update state
    extrinsics_calibration = sm['extrinsicsCalibration']
    self._path_offset_z = extrinsics_calibration.height[0] if extrinsics_calibration.height else HEIGHT_INIT[0]

    if self._counter % 60 == 0:
      self._camera_offset = ui_state.params.get("CameraOffset", return_default=True) if ui_state.active_bundle else 0.0
    self._counter += 1
    self._path_half_width = self._get_path_half_width()

    model = sm['modelV2']
    radar_state = sm['radarState'] if sm.valid['radarState'] else None
    lead_one = radar_state.leadOne if radar_state else None
    render_lead_indicator = ui_state.has_longitudinal_control and radar_state is not None
    v_ego = float(sm['carState'].vEgo) if sm.valid['carState'] else 0.0

    # Update model data when needed
    model_updated = sm.updated['modelV2']
    if model_updated or sm.updated['radarState'] or self._transform_dirty:
      if model_updated:
        self._update_raw_points(model)

      path_x_array = self._path.raw_points[:, 0]
      if path_x_array.size == 0:
        return

      self._update_model(lead_one, path_x_array)
      # [FORD_LEAD_BOX_20261211] Runs off radarState too, and falls back to the model lead, so it
      # does not depend on longitudinal control or on the stock radar being alive.
      self._update_lead_box(lead_one, model, v_ego, path_x_array)
      if render_lead_indicator:
        self._update_leads(radar_state, path_x_array)
      self._transform_dirty = False

    # Draw elements
    self._draw_lane_lines()
    self._draw_path()
    self.blendful.draw(self._rect)
    self._draw_lead_box()

    if render_lead_indicator and radar_state:
      # FORD_MULTI_LEAD_20261203: when enabled this replaces the chevron display
      if not draw_multi_lead(self, sm, radar_state, self._rect):
        self._draw_lead_indicator()
        self.chevron_metrics.draw_lead_status(sm, radar_state, self._rect, self._lead_vehicles)

  def _update_raw_points(self, model):
    """Update raw 3D points from model data"""
    self._path.raw_points = np.array([model.position.x, np.array(model.position.y) + self._camera_offset, model.position.z], dtype=np.float32).T

    for i, lane_line in enumerate(model.laneLines):
      self._lane_lines[i].raw_points = np.array([lane_line.x, np.array(lane_line.y) + self._camera_offset, lane_line.z], dtype=np.float32).T

    for i, road_edge in enumerate(model.roadEdges):
      self._road_edges[i].raw_points = np.array([road_edge.x, np.array(road_edge.y) + self._camera_offset, road_edge.z], dtype=np.float32).T

    self._lane_line_probs = np.array(model.laneLineProbs, dtype=np.float32)
    self._road_edge_stds = np.array(model.roadEdgeStds, dtype=np.float32)
    self._acceleration_x = np.array(model.acceleration.x, dtype=np.float32)

  def _update_leads(self, radar_state, path_x_array):
    """Update positions of lead vehicles"""
    self._lead_vehicles = [LeadVehicle(), LeadVehicle()]
    leads = [radar_state.leadOne, radar_state.leadTwo]

    for i, lead_data in enumerate(leads):
      if lead_data and lead_data.present:
        d_rel, y_rel, v_rel = lead_data.dRel, lead_data.yRel, lead_data.vRel
        idx = self._get_path_length_idx(path_x_array, d_rel)

        # Get z-coordinate from path at the lead vehicle position
        z = self._path.raw_points[idx, 2] if idx < len(self._path.raw_points) else 0.0
        point = self._map_to_screen(d_rel, -y_rel + self._camera_offset, z + self._path_offset_z)
        if point:
          self._lead_vehicles[i] = self._update_lead_vehicle(d_rel, v_rel, point, self._rect)

  def _fade_lead_box(self, step: float) -> None:
    self._lead_box_intensity = 0.0
    self._lead_box_alpha = max(0.0, self._lead_box_alpha - step)
    if self._lead_box_alpha <= 0.0:
      self._lead_box_valid = False

  def _update_lead_box(self, radar_lead_one, model, v_ego: float, path_x_array) -> None:
    """[FORD_LEAD_BOX_20261211] Track the rounded box drawn around the lead vehicle."""
    if not _lead_box_enabled():
      self._lead_box_valid = False
      self._lead_box_alpha = 0.0
      return

    have_lead = False
    d_rel = y_rel = v_rel = 0.0

    if radar_lead_one is not None and (getattr(radar_lead_one, "status", False) or getattr(radar_lead_one, "present", False)):
      d_rel = float(radar_lead_one.dRel)
      y_rel = float(radar_lead_one.yRel)
      v_rel = float(getattr(radar_lead_one, "vRel", 0.0))
      have_lead = True
    else:
      try:
        ml = model.leadsV3[0]
        # capnp gives a scalar float here, but a 1-element array shows up in some builds and
        # numpy 2 raises on float(array) instead of warning -- take whichever shape arrives.
        p = ml.prob
        prob = float(p[0]) if hasattr(p, "__getitem__") else float(p)
        x0, y0, v0 = float(ml.x[0]), float(ml.y[0]), float(ml.v[0])
      except Exception:
        prob, x0, y0, v0 = 0.0, float("nan"), float("nan"), float("nan")
      if prob >= FORD_LEAD_BOX_MODEL_PROB and np.isfinite(x0) and np.isfinite(y0) and x0 > 0.0:
        # modelV2 y is left-positive, radar yRel is the opposite: flip so the mapping below stays.
        d_rel, y_rel, v_rel = x0, -y0, v0 - float(v_ego)
        have_lead = True

    if not have_lead or not (d_rel > 0.0 and np.isfinite(d_rel) and np.isfinite(y_rel)):
      self._fade_lead_box(0.20)
      return

    # Near or closing fast -> intensity 1; far and not closing -> 0 (box hidden).
    dist_i = float(np.clip(np.interp(d_rel, [FORD_LEAD_BOX_FULL_M, FORD_LEAD_BOX_START_M], [1.0, 0.0]), 0.0, 1.0))
    ttc_i = 0.0
    if v_rel < -0.1:
      ttc = d_rel / max(0.1, -v_rel)
      ttc_i = float(np.clip(np.interp(ttc, [FORD_LEAD_BOX_TTC_FULL_S, FORD_LEAD_BOX_TTC_START_S], [1.0, 0.0]), 0.0, 1.0))
    intensity = max(dist_i, ttc_i)

    if intensity <= 0.01:
      self._fade_lead_box(0.10)
      return

    idx = self._get_path_length_idx(path_x_array, d_rel)
    z_on_path = float(self._path_offset_z)
    if 0 <= idx < len(self._path.raw_points):
      z_on_path += float(self._path.raw_points[idx, 2])

    half_w = float(np.interp(d_rel, [FORD_LEAD_BOX_FULL_M, FORD_LEAD_BOX_START_M],
                             [FORD_LEAD_BOX_HALF_WIDTH_NEAR, FORD_LEAD_BOX_HALF_WIDTH_FAR]))
    y_center = -y_rel + self._camera_offset
    left_pt = self._map_to_screen(d_rel, y_center - half_w, z_on_path)
    right_pt = self._map_to_screen(d_rel, y_center + half_w, z_on_path)
    if left_pt is None or right_pt is None:
      self._fade_lead_box(0.15)
      return

    width_px = abs(float(right_pt[0]) - float(left_pt[0]))
    if not np.isfinite(width_px) or width_px < 8.0:
      self._fade_lead_box(0.15)
      return

    ratio = float(np.interp(d_rel, [FORD_LEAD_BOX_FULL_M, FORD_LEAD_BOX_START_M],
                            [FORD_LEAD_BOX_HEIGHT_RATIO_NEAR, FORD_LEAD_BOX_HEIGHT_RATIO_FAR]))
    height_px = width_px * ratio
    margin = max(6.0, width_px * 0.03)
    x = (float(left_pt[0]) + float(right_pt[0])) / 2.0 - width_px / 2.0 - margin
    y = (float(left_pt[1]) + float(right_pt[1])) / 2.0 - height_px
    w = width_px + 2.0 * margin
    h = height_px

    x = float(np.clip(x, self._rect.x, self._rect.x + self._rect.width - w))
    y = float(np.clip(y, self._rect.y, self._rect.y + self._rect.height - h))

    a = float(np.interp(intensity, [0.0, 1.0], [FORD_LEAD_BOX_SMOOTH_FAR, FORD_LEAD_BOX_SMOOTH_NEAR]))
    if self._lead_box_valid:
      self._lead_box_x = self._lead_box_x * a + x * (1.0 - a)
      self._lead_box_y = self._lead_box_y * a + y * (1.0 - a)
      self._lead_box_w = self._lead_box_w * a + w * (1.0 - a)
      self._lead_box_h = self._lead_box_h * a + h * (1.0 - a)
    else:
      self._lead_box_valid = True
      self._lead_box_x, self._lead_box_y, self._lead_box_w, self._lead_box_h = x, y, w, h

    self._lead_box_intensity = intensity
    self._lead_box_alpha = min(1.0, self._lead_box_alpha + 0.25)

  def _draw_lead_box(self) -> None:
    if not self._lead_box_valid or self._lead_box_alpha <= 0.01:
      return

    t = float(np.clip(self._lead_box_intensity, 0.0, 1.0))
    far, near = FORD_LEAD_BOX_RGB_FAR, FORD_LEAD_BOX_RGB_NEAR
    color = rl.Color(
      int(far[0] + t * (near[0] - far[0])),
      int(far[1] + t * (near[1] - far[1])),
      int(far[2] + t * (near[2] - far[2])),
      int(np.clip(self._lead_box_alpha * (110.0 + 145.0 * t), 0, 255)),
    )
    rl.draw_rectangle_rounded_lines_ex(
      rl.Rectangle(self._lead_box_x, self._lead_box_y, self._lead_box_w, self._lead_box_h), 0.10, 8, 3, color
    )

  def _update_model(self, lead, path_x_array):
    """Update model visualization data based on model message"""
    max_distance = np.clip(path_x_array[-1], MIN_DRAW_DISTANCE, MAX_DRAW_DISTANCE)
    max_idx = self._get_path_length_idx(self._lane_lines[0].raw_points[:, 0], max_distance)

    # Update lane lines using raw points
    for i, lane_line in enumerate(self._lane_lines):
      lane_line.projected_points = self._map_line_to_polygon(
        lane_line.raw_points, self.LANE_LINE_WIDTHS[i] * self._lane_line_probs[i], 0.0, max_idx, max_distance
      )

    # Update road edges using raw points
    for road_edge in self._road_edges:
      road_edge.projected_points = self._map_line_to_polygon(road_edge.raw_points, self.ROAD_EDGE_WIDTH, 0.0, max_idx, max_distance)
    self.blendful.update(self, max_idx, max_distance)

    # Update path using raw points
    if lead and lead.present:
      lead_d = lead.dRel * 2.0
      max_distance = np.clip(lead_d - min(lead_d * 0.35, 10.0), 0.0, max_distance)

    max_idx = self._get_path_length_idx(path_x_array, max_distance)
    self._path.projected_points = self._map_line_to_polygon(
      self._path.raw_points, self._path_half_width, self._path_offset_z, max_idx, max_distance, allow_invert=False
    )

    self._update_path_gradient()

  def _update_path_gradient(self):
    if not ui_state.has_longitudinal_control:
      return

    path_pts = self._path.projected_points + self._draw_offset()
    max_len = min(len(path_pts) // 2, len(self._acceleration_x))

    segment_colors = []
    gradient_stops = []

    i = 0
    while i < max_len:
      # Some points (screen space) are out of frame (rect space)
      track_y = path_pts[i][1]
      if track_y < self._rect.y or track_y > (self._rect.y + self._rect.height):
        i += 1
        continue

      # Calculate color based on acceleration (0 is bottom, 1 is top)
      lin_grad_point = 1 - (track_y - self._rect.y) / self._rect.height

      # speed up: 120, slow down: 0
      path_hue = np.clip(60 + self._acceleration_x[i] * 35, 0, 120)

      saturation = min(abs(self._acceleration_x[i] * 1.5), 1)
      lightness = np.interp(saturation, [0.0, 1.0], [0.95, 0.62])
      alpha = np.interp(lin_grad_point, [0.75 / 2.0, 0.75], [0.4, 0.0])

      # Use HSL to RGB conversion
      color = self._hsla_to_color(path_hue / 360.0, saturation, lightness, alpha)

      gradient_stops.append(lin_grad_point)
      segment_colors.append(color)

      # Skip a point, unless next is last
      i += 1 + (1 if (i + 2) < max_len else 0)

    # Store the gradient in the path object
    self._path_gradient = Gradient(
      start=(0.0, 1.0),  # Bottom of path
      end=(0.0, 0.0),  # Top of path
      colors=segment_colors,
      stops=gradient_stops,
    )

  def _update_lead_vehicle(self, d_rel, v_rel, point, rect):
    speed_buff, lead_buff = 10.0, 40.0

    # Calculate fill alpha
    fill_alpha = 0
    if d_rel < lead_buff:
      fill_alpha = 255 * (1.0 - (d_rel / lead_buff))
      if v_rel < 0:
        fill_alpha += 255 * (-1 * (v_rel / speed_buff))
      fill_alpha = min(fill_alpha, 255)

    # Calculate size and position
    sz = np.clip((25 * 30) / (d_rel / 3 + 30), 15.0, 30.0) * 2.35
    x = np.clip(point[0], 0.0, rect.width - sz / 2)
    y = min(point[1], rect.height - sz * 0.6)

    g_xo = sz / 5
    g_yo = sz / 10

    glow = [(x + (sz * 1.35) + g_xo, y + sz + g_yo), (x, y - g_yo), (x - (sz * 1.35) - g_xo, y + sz + g_yo)]
    chevron = [(x + (sz * 1.25), y + sz), (x, y), (x - (sz * 1.25), y + sz)]

    return LeadVehicle(glow=glow, chevron=chevron, fill_alpha=int(fill_alpha))

  def _draw_lane_lines(self):
    """Draw lane lines and road edges"""
    for i, lane_line in enumerate(self._lane_lines):
      if lane_line.projected_points.size == 0:
        continue

      alpha = np.clip(self._lane_line_probs[i], 0.0, 0.7)
      color = rl.Color(255, 255, 255, int(alpha * 255))
      draw_polygon(self._rect, lane_line.projected_points, color)

    for i, road_edge in enumerate(self._road_edges):
      if road_edge.projected_points.size == 0:
        continue

      alpha = np.clip(1.0 - self._road_edge_stds[i], 0.0, 1.0)
      color = rl.Color(255, 0, 0, int(alpha * 255))
      draw_polygon(self._rect, road_edge.projected_points, color)

  def _draw_path(self):
    if not self._path.projected_points.size:
      return

    if ui_state.rainbow_path and self._lateral_active:
      self.rainbow_path.draw_rainbow_path(self._rect, self._path)
      return

    if not ui_state.has_longitudinal_control:
      draw_polygon(self._rect, self._path.projected_points, gradient=STOCK_PATH_GRADIENT)
    elif len(self._path_gradient.colors) > 1:
      draw_polygon(self._rect, self._path.projected_points, gradient=self._path_gradient)
    else:
      draw_polygon(self._rect, self._path.projected_points, rl.Color(255, 255, 255, 30))

  def _draw_lead_indicator(self):
    # Draw lead vehicles if available
    for lead in self._lead_vehicles:
      if not lead.glow or not lead.chevron:
        continue

      rl.draw_triangle_fan(lead.glow, len(lead.glow), rl.Color(218, 202, 37, 255))
      rl.draw_triangle_fan(lead.chevron, len(lead.chevron), rl.Color(201, 34, 49, lead.fill_alpha))

  @staticmethod
  def _get_path_length_idx(pos_x_array: np.ndarray, path_distance: float) -> int:
    """Get the index corresponding to the given path distance"""
    if len(pos_x_array) == 0:
      return 0
    indices = np.where(pos_x_array <= path_distance)[0]
    return indices[-1] if indices.size > 0 else 0

  def _map_to_screen(self, in_x, in_y, in_z):
    """Project a point in car space to screen space"""
    input_pt = np.array([in_x, in_y, in_z])
    pt = self._car_space_transform @ input_pt

    if abs(pt[2]) < 1e-6:
      return None

    x, y = pt[0] / pt[2], pt[1] / pt[2]

    clip = self._clip_region
    if not (clip.x <= x <= clip.x + clip.width and clip.y <= y <= clip.y + clip.height):
      return None

    return (x, y)

  def _map_line_to_polygon(self, line: np.ndarray, y_off: float, z_off: float, max_idx: int, max_distance: float, allow_invert: bool = True) -> np.ndarray:
    """Convert 3D line to 2D polygon for rendering."""
    if line.shape[0] == 0:
      return np.empty((0, 2), dtype=np.float32)

    # Slice points and filter non-negative x-coordinates
    points = line[:max_idx + 1]

    # Interpolate around max_idx so path end is smooth (max_distance is always >= p0.x)
    if 0 < max_idx < line.shape[0] - 1:
      p0 = line[max_idx]
      p1 = line[max_idx + 1]
      x0, x1 = p0[0], p1[0]
      interp_y = np.interp(max_distance, [x0, x1], [p0[1], p1[1]])
      interp_z = np.interp(max_distance, [x0, x1], [p0[2], p1[2]])
      interp_point = np.array([max_distance, interp_y, interp_z], dtype=points.dtype)
      points = np.concatenate((points, interp_point[None, :]), axis=0)

    points = points[points[:, 0] >= 0]
    if points.shape[0] == 0:
      return np.empty((0, 2), dtype=np.float32)

    N = points.shape[0]
    # Generate left and right 3D points in one array using broadcasting
    offsets = np.array([[0, -y_off, z_off], [0, y_off, z_off]], dtype=np.float32)
    points_3d = points[None, :, :] + offsets[:, None, :]  # Shape: 2xNx3
    points_3d = points_3d.reshape(2 * N, 3)  # Shape: (2*N)x3

    # Transform all points to projected space in one operation
    proj = self._car_space_transform @ points_3d.T  # Shape: 3x(2*N)
    proj = proj.reshape(3, 2, N)
    left_proj = proj[:, 0, :]
    right_proj = proj[:, 1, :]

    # Filter points where z is sufficiently large
    valid_proj = (np.abs(left_proj[2]) >= 1e-6) & (np.abs(right_proj[2]) >= 1e-6)
    if not np.any(valid_proj):
      return np.empty((0, 2), dtype=np.float32)

    # Compute screen coordinates
    left_screen = left_proj[:2, valid_proj] / left_proj[2, valid_proj][None, :]
    right_screen = right_proj[:2, valid_proj] / right_proj[2, valid_proj][None, :]

    # Define clip region bounds
    clip = self._clip_region
    x_min, x_max = clip.x, clip.x + clip.width
    y_min, y_max = clip.y, clip.y + clip.height

    # Filter points within clip region
    left_in_clip = (
      (left_screen[0] >= x_min) & (left_screen[0] <= x_max) &
      (left_screen[1] >= y_min) & (left_screen[1] <= y_max)
    )
    right_in_clip = (
      (right_screen[0] >= x_min) & (right_screen[0] <= x_max) &
      (right_screen[1] >= y_min) & (right_screen[1] <= y_max)
    )
    both_in_clip = left_in_clip & right_in_clip

    if not np.any(both_in_clip):
      return np.empty((0, 2), dtype=np.float32)

    # Select valid and clipped points
    left_screen = left_screen[:, both_in_clip]
    right_screen = right_screen[:, both_in_clip]

    # Handle Y-coordinate inversion on hills
    if not allow_invert and left_screen.shape[1] > 1:
      y = left_screen[1, :]  # y-coordinates
      keep = y == np.minimum.accumulate(y)
      if not np.any(keep):
        return np.empty((0, 2), dtype=np.float32)
      left_screen = left_screen[:, keep]
      right_screen = right_screen[:, keep]

    return np.vstack((left_screen.T, right_screen[:, ::-1].T)).astype(np.float32)

  @staticmethod
  def _hsla_to_color(h, s, l, a):
    rgb = colorsys.hls_to_rgb(h, l, s)
    return rl.Color(
      int(rgb[0] * 255),
      int(rgb[1] * 255),
      int(rgb[2] * 255),
      int(a * 255)
    )
