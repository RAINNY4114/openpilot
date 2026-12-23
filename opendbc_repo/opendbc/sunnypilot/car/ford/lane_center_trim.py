"""BluePilot bp-7.1 angle-mode lane centering trim (curvature domain).

Ported from BluePilotDev/bluepilot-lateral bp-7.1 ``lane_center_trim.py``.
The correction is added to ``kappa_cmd`` before the deviation clip / gain /
path-angle limits, so it inherits every limiter.  Target is a confidence blend
of the model's own path and the lane-line center, plus the user offset; no
separate near-field/lead/blendful terms (those were device-side extensions in
the cur7/cur9 builds and are intentionally dropped here to match bp-7.1).
"""
import math
import numpy as np

# Laneline confidence blend -- ported verbatim from bp-7.1 lateral_curv_ext.py
_WIDTH_TOLERANCE_BP = (2.4, 2.8, 3.75, 4.25)
_WIDTH_TOLERANCE_V = (0.0, 0.81, 0.81, 0.59)
_STD_TOLERANCE_BP = (0.3, 0.5)
_STD_TOLERANCE_V = (0.81, 0.0)
_CONFIDENCE_BP = (0.6, 0.8)
_CONFIDENCE_V = (0.0, 1.0)

# Speed ramp: cur12 conservative (StarPilot-style).  Filled after replay sweep.
_SPEED_RAMP_BP = (0.0, 9.0, 15.0)
_SPEED_RAMP_V = (0.0, 0.0, 1.0)

# cur12 conservative lane-centering options (StarPilot Lane Centering 2.0):
# - lateral-error deadband before the pure-pursuit curvature law (kills small
#   straight-line corrections that caused the steering wheel to saw back and forth)
# - strength cap (authority ceiling)
# - fast 0.2 s fade-out of the trim when lane lines are unusable / model invalid
# - offset safety clamp: +/-0.3 m and never closer than 1.1 m to a lane line
_DEADBAND_M = 0.08
_MAX_GAIN = 0.30
_RELEASE_TAU_S = 0.2
_OFFSET_MAX_M = 0.3
_OFFSET_LINE_MARGIN_M = 1.1

_LOOKAHEAD_MIN_M = 8.0
_LOOKAHEAD_MAX_M = 35.0

# Hard ceiling on raw correction (1/m) -- fixed, not a feel knob in bp-7.1.
_MAX_RAW_CORRECTION = 0.004

# First-order smoothing time constant (s) -- bp-7.1 default.
_SMOOTH_TAU_S = 1.2

# Rate-of-change limit on applied correction (1/m per 20 Hz tick).
_CORRECTION_ROC_PER_TICK = 0.00015

# Compatibility names used by device replay tooling / old UI code.
_LINE_STD_BP = _STD_TOLERANCE_BP
_LINE_STD_V = _STD_TOLERANCE_V
_SINGLE_LINE_MIN_Q = 0.35
_WIDTH_CLIP = (2.7, 4.5)
_TRUST_RELEASE_TAU_S = 0.5
_WIDTH_LEARN_TAU_S = 2.0


def interp(x, xp, fp):
  return np.interp(x, xp, fp)


class LaneCenterTrim:
  def __init__(self, bend=None):
    self._bend = bend
    self._correction = 0.0
    self._trust = 0.0
    # Configuration (instance attrs so replay variants can override)
    self.full_mode = True
    self.max_raw = _MAX_RAW_CORRECTION
    self.tau_s = _SMOOTH_TAU_S
    self.roc_per_s = _CORRECTION_ROC_PER_TICK / 0.05
    self.speed_ramp_bp = _SPEED_RAMP_BP
    self.speed_ramp_v = _SPEED_RAMP_V
    self.deadband_m = _DEADBAND_M
    self.max_gain = _MAX_GAIN
    self.release_tau_s = _RELEASE_TAU_S
    self.offset_max = _OFFSET_MAX_M
    self.offset_line_margin = _OFFSET_LINE_MARGIN_M
    self._last_scale = 0.0
    self._last_width = None
    self.lookahead_min = _LOOKAHEAD_MIN_M
    self.lookahead_max = _LOOKAHEAD_MAX_M
    self.pos_gain = 1.0
    self.width_bp = _WIDTH_TOLERANCE_BP
    self.width_v = _WIDTH_TOLERANCE_V
    self.std_bp = _STD_TOLERANCE_BP
    self.std_v = _STD_TOLERANCE_V
    self.conf_bp = _CONFIDENCE_BP
    self.conf_v = _CONFIDENCE_V
    # Legacy attributes retained so old reload()/replay code does not crash.
    self.near_active = False
    self.near_gain = 0.0
    self.near_base = 0.0
    self.trust_floor = 0.0
    self.damping_t_s = 0.0
    self.latacc_cap = 4.0
    self.blendful_mode = 0
    self.blendful_from_modeld = True
    self.blendful_min_trust = 0.25
    self.blendful_gain = 1.0
    self.curve_tau_scale = 1.0
    self.curve_roc_scale = 1.0

  def reset(self):
    self._correction = 0.0
    self._trust = 0.0
    self.near_active = False

  @property
  def correction(self):
    return self._correction

  def _laneline_blend(self, model, lookahead, lane_full):
    self._last_scale = 0.0
    self._last_width = None
    if not lane_full:
      self._trust = 0.0
      return 0.0, 0.0
    try:
      lane_lines = model.laneLines
      probs = model.laneLineProbs
      stds = model.laneLineStds
      if len(lane_lines) < 3 or len(probs) < 3 or len(stds) < 3:
        return 0.0, 0.0
      left_x = np.asarray(lane_lines[1].x, dtype=float)
      left_y = np.asarray(lane_lines[1].y, dtype=float)
      right_x = np.asarray(lane_lines[2].x, dtype=float)
      right_y = np.asarray(lane_lines[2].y, dtype=float)
      if (left_x.size < 2 or left_x.size != left_y.size or
          right_x.size < 2 or right_x.size != right_y.size):
        return 0.0, 0.0
      if not (np.isfinite(left_x).all() and np.isfinite(left_y).all() and
              np.isfinite(right_x).all() and np.isfinite(right_y).all()):
        return 0.0, 0.0
      if not (np.all(np.diff(left_x) > 0) and np.all(np.diff(right_x) > 0)):
        return 0.0, 0.0
      if not all(np.isfinite(v) for v in (probs[1], probs[2], stds[1], stds[2])):
        return 0.0, 0.0
      left = float(np.interp(lookahead, left_x, left_y))
      right = float(np.interp(lookahead, right_x, right_y))
      width = right - left
      width_tolerance = float(np.interp(width, self.width_bp, self.width_v))
      std_tolerance = float(np.interp(max(float(stds[1]), float(stds[2])), self.std_bp, self.std_v))
      confidence = min(float(probs[1]), float(probs[2]), width_tolerance, std_tolerance)
      scale = float(np.clip(np.interp(confidence, self.conf_bp, self.conf_v), 0.0, 1.0))
      self._trust = scale
      self._last_scale = scale
      self._last_width = width
      center_y = 0.5 * (left + right)
      return scale, center_y
    except (AttributeError, IndexError, TypeError, ValueError):
      return 0.0, 0.0

  def _raw_correction(self, model, v_ego, offset, lane_full=True):
    try:
      pos_x = np.asarray(model.position.x, dtype=float)
      pos_y = np.asarray(model.position.y, dtype=float)
      if pos_x.size < 2 or pos_x.size != pos_y.size:
        return False, 0.0
      if not (np.isfinite(pos_x).all() and np.isfinite(pos_y).all() and np.all(np.diff(pos_x) > 0)):
        return False, 0.0
      lookahead = float(np.clip(v_ego, self.lookahead_min, self.lookahead_max))
      model_y = float(np.interp(lookahead, pos_x, pos_y))
    except (AttributeError, IndexError, TypeError, ValueError):
      return False, 0.0
    scale, laneline_center_y = self._laneline_blend(model, lookahead, lane_full)
    off = float(offset)
    if self.offset_max is not None:
      off = float(np.clip(off, -self.offset_max, self.offset_max))
    if self.offset_line_margin > 0.0 and self._last_width is not None and scale > 0.0:
      max_off = min(self.offset_max if self.offset_max is not None else 0.5,
                    max(0.0, 0.5 * self._last_width - self.offset_line_margin))
      off = float(np.clip(off, -max_off, max_off))
    target_y = model_y * (1.0 - scale) + laneline_center_y * scale
    error = (target_y + off) - model_y
    if self.deadband_m > 0.0:
      if abs(error) <= self.deadband_m:
        error = 0.0
      else:
        error = math.copysign(abs(error) - self.deadband_m, error)
    raw = self.pos_gain * 2.0 * error / (lookahead ** 2)
    return True, float(raw)

  def _fade(self, dt=0.05):
    """Fast fade-out of the trim (StarPilot 0.2 s release), bypassing the ROC."""
    if self.release_tau_s > 0.0:
      a = 1.0 - math.exp(-float(dt) / max(self.release_tau_s, 1e-3))
      self._correction = float((1.0 - a) * self._correction)
    else:
      self._correction = 0.0

  def update(self, kappa_cmd, model, v_ego, enabled, offset, gain, lat_active,
             lane_change, dt=0.05, blendful=None, lane_full=None, pause=False):
    if not enabled or not lat_active or lane_change or model is None:
      self.reset()
      return kappa_cmd
    if pause:
      self.reset()
      return kappa_cmd
    if lane_full is None:
      lane_full = self.full_mode
    speed_factor = float(np.interp(v_ego, self.speed_ramp_bp, self.speed_ramp_v))
    if speed_factor <= 0.0:
      if self.release_tau_s > 0.0:
        self._fade(dt)
        return kappa_cmd + self._correction
      self.reset()
      return kappa_cmd
    if not (np.isfinite(offset) and np.isfinite(gain)):
      self.reset()
      return kappa_cmd
    valid, raw = self._raw_correction(model, v_ego, offset, lane_full)
    if not valid:
      if self.release_tau_s > 0.0:
        self._fade(dt)
        return kappa_cmd + self._correction
      self.reset()
      return kappa_cmd
    if self.release_tau_s > 0.0 and lane_full and self._last_scale <= 1e-6:
      # lane lines unusable: fade the trim to zero (StarPilot behavior)
      self._fade(dt)
      return kappa_cmd + self._correction
    gain_eff = float(np.clip(gain, 0.0, min(1.0, self.max_gain)))
    target = float(np.clip(raw, -self.max_raw, self.max_raw)) * gain_eff * speed_factor
    alpha = 1.0 - math.exp(-float(dt) / max(self.tau_s, 1e-3))
    filtered = float(alpha * target + (1.0 - alpha) * self._correction)
    roc = self.roc_per_s * float(dt)
    self._correction = float(np.clip(filtered, self._correction - roc, self._correction + roc))
    return kappa_cmd + self._correction
