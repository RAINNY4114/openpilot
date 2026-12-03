#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LaneCenterTrim - angle-mode lane centering trim (BluePilot bp-7.0 algorithm).

A small curvature-domain correction toward the true lane-line center (plus an
optional user left/right bias), for path_angle-primary control.

The correction is added to kappa_cmd BEFORE the deviation clip / PSCM clamp /
DBC clip / soft ROC, so it inherits every one of those limiters automatically
instead of bypassing them.  Geometry: raw = 2*error / lookahead**2 (from
y ~= 1/2 * kappa * x**2), solved for the curvature that removes a lateral
position error at the lookahead distance.

[FORD_CURVE_TUNE_20261202] World-model assisted curve centering
----------------------------------------------------------------
On Ford/Lincoln realdata the old confidence gate used min(left_prob,
right_prob).  In bends the near-side line is routinely mis-detected (prob
0.2-0.5) while the far line stays strong (prob 0.75-0.9, std 0.15-0.25) and
its geometry is stable.  Taking the min dropped the whole lane-line blend to
zero exactly in the curve, so lane centering did nothing while the car cut
~0.8-1.1 m inside the lane.  Blendful's trust collapsed the same way.

This version keeps the same hard safety envelope but changes the estimator:

* per-line quality = prob * std_tolerance, so a sharp, confident line counts;
* one-line centering: a single good line plus a slowly learned lane width
  reconstructs the lane center (the Blendful / BluePilot single-line rule);
* trust has a slow release (~1.2 s), so short dropouts do not reset control;
* in bends, a near-field error term (car-to-center at x=0) is added using the
  world model's orientationRate curvature to decide how much to lean on it.
  The far-lookahead error alone is too small inside a steady bend.

Everything else is unchanged: low speed / inactive / lane change / invalid
input still disable the trim and reset it; the raw correction is clipped to
0.004 1/m, smoothed (tau 0.4 s) and rate limited (0.00020 per 20 Hz tick).
"""
import numpy as np
from numpy import interp

try:
  from openpilot.selfdrive.modeld.constants import ModelConstants
  _T_IDXS = np.array(ModelConstants.T_IDXS)
except Exception:
  _T_IDXS = None

# Laneline confidence blend (ported from lateral_curv_ext.py's path_offset blend)
# [FORD_BEND_CENTER_20261201] Ford/Lincoln realdata: upstream assumed 3.6-3.75m
# lanes; this model reports 2.6-3.4m, so the old 2.4-2.8m band fell in a dead zone.
_WIDTH_TOLERANCE_BP = (2.0, 2.4, 3.4, 4.4)
_WIDTH_TOLERANCE_V = (0.0, 0.90, 0.90, 0.60)
_STD_TOLERANCE_BP = (0.32, 0.52)
_STD_TOLERANCE_V = (0.82, 0.0)
_CONFIDENCE_BP = (0.45, 0.70)
_CONFIDENCE_V = (0.0, 1.0)

# Speed ramp (reuses curvature-mode centering authority envelope)
_SPEED_RAMP_BP = (0.0, 8.0, 12.0)  # m/s
_SPEED_RAMP_V = (0.0, 0.0, 1.0)

_LOOKAHEAD_MIN_M = 8.0
_LOOKAHEAD_MAX_M = 35.0
_MAX_RAW_CORRECTION = 0.004
_SMOOTH_TAU_S = 0.4
_CORRECTION_ROC_PER_TICK = 0.00004  # 0.004 1/m/s at the real 100 Hz rate

# --- world-model assisted curve centering -----------------------------------
# carcontroller.update() is called by card.py at Ratekeeper(100), i.e. 100 Hz
# (opendbc/car/interfaces.py:122).  These were 0.05 (20 Hz) and made every
# time constant 5x faster than designed.  [FORD_LCT_TICK_20261203]
_TICK_S = 0.01                    # 100 Hz control tick
_LINE_STD_BP = (0.20, 0.60)        # per-line std -> quality multiplier
_LINE_STD_V = (1.0, 0.0)
_SINGLE_LINE_MIN_Q = 0.35         # min per-line quality to reconstruct center
_TRUST_RELEASE_TAU_S = 1.2        # hold trust through short dropouts
_WIDTH_LEARN_TAU_S = 8.0          # slowly learn lane width from two good lines
_WIDTH_CLIP = (2.7, 4.5)
_NEAR_CURVE_BP = (0.003, 0.012)    # |model curvature| -> near-field weight
# 433k-frame realdata replay: enabling this made BOTH directions worse
# (left 0.2347->0.2237, right 0.2681->0.2646 with it off).  Kept disabled.
_NEAR_CURVE_V = (0.0, 0.0)
_NEAR_LOOKAHEAD_M = 6.0            # geometry scale for the near-field term


class LaneCenterTrim:
  def __init__(self):
    self._correction = 0.0
    self._trust = 0.0
    self._lane_width = 3.2         # conservative default, learned when both lines are good
    # BluePilot enable_lane_full_mode_ang: True = lane-line centering + offset;
    # False = keep only the in-lane offset on the model path.
    self.full_mode = True

  def reset(self) -> None:
    self._correction = 0.0
    self._trust = 0.0

  def update(self, kappa_cmd: float, model, v_ego: float, enabled: bool, offset: float,
             gain: float, lat_active: bool, lane_change: bool) -> float:
    """Return kappa_cmd nudged toward (lane-blend target + offset) when active.

    offset (m): positive shifts target left, negative right (y axis is +left).
    gain (0.0-1.0): authority; 0 disables effect without disabling detection.
    """
    if not enabled or not lat_active or lane_change or model is None:
      self.reset()
      return kappa_cmd

    speed_factor = float(interp(v_ego, _SPEED_RAMP_BP, _SPEED_RAMP_V))
    if speed_factor <= 0.0:
      self.reset()
      return kappa_cmd
    if not (np.isfinite(offset) and np.isfinite(gain)):
      self.reset()
      return kappa_cmd

    valid, raw = self._raw_correction(model, v_ego, offset)
    if not valid:
      # Let trust bleed off instead of snapping; a single lost frame in a bend
      # must not throw away the whole correction.
      self._trust *= float(np.exp(-_TICK_S / _TRUST_RELEASE_TAU_S))
      if self._trust < 0.02:
        self._correction = 0.0
      return kappa_cmd

    authority = float(np.clip(gain, 0.0, 1.0)) * speed_factor * self._trust
    target = float(np.clip(raw, -_MAX_RAW_CORRECTION, _MAX_RAW_CORRECTION)) * authority
    alpha = 1.0 - np.exp(-_TICK_S / _SMOOTH_TAU_S)
    filtered = float(alpha * target + (1.0 - alpha) * self._correction)
    self._correction = float(np.clip(filtered, self._correction - _CORRECTION_ROC_PER_TICK,
                                      self._correction + _CORRECTION_ROC_PER_TICK))
    return kappa_cmd + self._correction

  @property
  def correction(self) -> float:
    return self._correction

  @staticmethod
  def _finite_series(arr_x, arr_y):
    try:
      x = np.asarray(arr_x, dtype=float)
      y = np.asarray(arr_y, dtype=float)
      if x.size < 2 or x.size != y.size:
        return None
      if not (np.isfinite(x).all() and np.isfinite(y).all() and np.all(np.diff(x) > 0)):
        return None
      return x, y
    except (AttributeError, IndexError, TypeError, ValueError):
      return None

  def _raw_correction(self, model, v_ego: float, offset: float) -> tuple[bool, float]:
    # World-model path: the no-correction baseline, sampled in the model's own
    # x domain (which is distance in metres for this model).
    pos = self._finite_series(model.position.x, model.position.y)
    if pos is None:
      return False, 0.0
    px, py = pos
    if px[-1] < _LOOKAHEAD_MIN_M:
      return False, 0.0
    lookahead = float(np.clip(v_ego, _LOOKAHEAD_MIN_M, _LOOKAHEAD_MAX_M))
    model_y_la = float(np.interp(lookahead, px, py))

    if not self.full_mode:
      # Lanefull off: keep the original in-lane offset-only behaviour.  The
      # target is the model's own path, so the only error is the user bias.
      self._trust = 1.0
      return True, 2.0 * offset / (lookahead ** 2)

    trust, center_la, center_0 = self._laneline_estimate(model, lookahead)
    if trust <= 0.02:
      return False, 0.0

    e_la = (center_la + offset) - model_y_la
    raw = 2.0 * e_la / (lookahead ** 2)

    # Inside a bend the far-lookahead error nearly vanishes even when the car
    # is a metre off centre.  Blend in the near-field car-to-centre error,
    # weighted by the world model's own curvature at ~0.3 s.
    if _T_IDXS is not None:
      try:
        rates = np.asarray(model.orientationRate.z, dtype=float)
        if rates.size == _T_IDXS.size and np.isfinite(rates).all():
          curve = abs(float(np.interp(0.30, _T_IDXS, rates))) / max(float(v_ego), 0.1)
          near_w = float(np.clip(interp(curve, _NEAR_CURVE_BP, _NEAR_CURVE_V), 0.0, 1.0))
          raw += near_w * 2.0 * (center_0 + offset) / (_NEAR_LOOKAHEAD_M ** 2)
      except (AttributeError, IndexError, TypeError, ValueError):
        pass

    if not np.isfinite(raw):
      return False, 0.0
    return True, float(raw)

  def _laneline_estimate(self, model, lookahead: float) -> tuple[float, float, float]:
    """Return (trust, lane_center_at_lookahead, lane_center_at_zero).

    Uses both lines when both are credible; otherwise reconstructs the center
    from one credible line plus the slowly learned lane width.  Trust decays
    slowly so a brief dropout does not blank the controller.
    """
    if not self.full_mode:
      self._trust *= float(np.exp(-_TICK_S / _TRUST_RELEASE_TAU_S))
      return 0.0, 0.0, 0.0
    try:
      lines = model.laneLines
      probs = np.asarray(model.laneLineProbs, dtype=float)
      stds = np.asarray(model.laneLineStds, dtype=float)
      if len(lines) < 3 or probs.size < 3 or stds.size < 3:
        return 0.0, 0.0, 0.0
      left = self._finite_series(lines[1].x, lines[1].y)
      right = self._finite_series(lines[2].x, lines[2].y)
      if left is None or right is None:
        return 0.0, 0.0, 0.0
      if not (np.isfinite(probs[1]) and np.isfinite(probs[2]) and
              np.isfinite(stds[1]) and np.isfinite(stds[2])):
        return 0.0, 0.0, 0.0

      ql = float(np.clip(probs[1], 0.0, 1.0) *
                 float(np.clip(interp(float(stds[1]), _LINE_STD_BP, _LINE_STD_V), 0.0, 1.0)))
      qr = float(np.clip(probs[2], 0.0, 1.0) *
                 float(np.clip(interp(float(stds[2]), _LINE_STD_BP, _LINE_STD_V), 0.0, 1.0)))

      good_l = ql >= _SINGLE_LINE_MIN_Q
      good_r = qr >= _SINGLE_LINE_MIN_Q
      lx, ly = left
      rx, ry = right
      xs = (0.0, lookahead)

      if good_l and good_r:
        lv = np.array([float(np.interp(x, lx, ly)) for x in xs])
        rv = np.array([float(np.interp(x, rx, ry)) for x in xs])
        width = float(np.clip(rv[1] - lv[1], *_WIDTH_CLIP))
        if np.isfinite(width):
          a = 1.0 - np.exp(-_TICK_S / _WIDTH_LEARN_TAU_S)
          self._lane_width = float(a * width + (1.0 - a) * self._lane_width)
        centers = 0.5 * (lv + rv)
        q = ql + qr - ql * qr
      elif good_l:
        lv = np.array([float(np.interp(x, lx, ly)) for x in xs])
        centers = lv + 0.5 * self._lane_width
        q = ql * 0.85
      elif good_r:
        rv = np.array([float(np.interp(x, rx, ry)) for x in xs])
        centers = rv - 0.5 * self._lane_width
        q = qr * 0.85
      else:
        return 0.0, 0.0, 0.0

      if not np.isfinite(centers).all():
        return 0.0, 0.0, 0.0

      width_tol = float(np.clip(interp(self._lane_width, _WIDTH_TOLERANCE_BP,
                                       _WIDTH_TOLERANCE_V), 0.0, 1.0))
      q *= width_tol
      release = float(np.exp(-_TICK_S / _TRUST_RELEASE_TAU_S))
      self._trust = max(float(np.clip(q, 0.0, 1.0)), self._trust * release)
      return float(self._trust), float(centers[1]), float(centers[0])
    except (AttributeError, IndexError, TypeError, ValueError):
      return 0.0, 0.0, 0.0
