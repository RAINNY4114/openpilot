#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LaneCenterTrim - angle-mode lane centering trim (BluePilot bp-7.0 algorithm).

A small curvature-domain correction toward the true lane-line center (plus an
optional user left/right bias), for path_angle-primary control.

The correction is returned as an INCREMENT on top of the path curvature that the
caller already shaped (VLT blend / lane-change gain / damping / deviation clip).
The caller then applies one shared deviation budget to that increment, so the
trim can never spend more tracking error than the path stage itself is allowed
to -- which is what "inherits the deviation clip" was always supposed to mean.

Geometry: raw = 2*error / lookahead**2 (from y ~= 1/2 * kappa * x**2), solved for
the curvature that removes a lateral position error at the lookahead distance.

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
  world model's curvature to decide how much to lean on it.  The far-lookahead
  error alone is too small inside a steady bend.

Everything else is unchanged: low speed / inactive / lane change / invalid
input still disable the trim and reset it; the raw correction is clipped to
0.004 1/m, smoothed and rate limited.

[FORD_LAT_INTEGRATION_20261210] tick rate and shared bend state
---------------------------------------------------------------
Two structural bugs are fixed here.

1. The per-tick constants assumed a 100 Hz call rate.  `CarController.update()`
   runs at 100 Hz but `FordPathAngleGate.update()` -- the only caller -- is
   inside `frame % STEER_STEP == 0` with STEER_STEP = 5, i.e. 20 Hz.  A 0.05 s
   tick fed into a 0.01 s assumption made every time constant and the rate
   limit 5x slower than designed: the 0.4 s smoothing actually behaved as 2 s
   and the rate limit as 0.0008 1/m/s instead of 0.004.  The trim could not
   build up fast enough in a bend, which is why lane centring felt weak there
   no matter how the gains were raised.  Time constants are now declared in
   SECONDS and converted with the real dt supplied by the caller.

2. The "confirmed bend" gate was derived here from a second, independent copy of
   the model curvature, while the caller derived its own from a different
   lookahead.  Both now read one shared `BendState`, so the thresholds live in
   `lat_pipeline.py` and cannot drift apart.
"""
import numpy as np
from numpy import interp

from opendbc.sunnypilot.car.ford.lat_pipeline import BendState

# Laneline confidence blend (ported from lateral_curv_ext.py's path_offset blend)
# [FORD_BEND_CENTER_20261201] Ford/Lincoln realdata: upstream assumed 3.6-3.75m
# lanes; this model reports 2.6-3.4m, so the old 2.4-2.8m band fell in a dead zone.
_WIDTH_TOLERANCE_BP = (2.0, 2.4, 3.4, 4.4)
_WIDTH_TOLERANCE_V = (0.0, 0.90, 0.90, 0.60)

# Speed ramp (reuses curvature-mode centering authority envelope)
_SPEED_RAMP_BP = (0.0, 3.0, 6.0)  # m/s  [LCT_LOWSPEED_20261205] 20-40 km/h centering authority
_SPEED_RAMP_V = (0.0, 0.0, 1.0)

_LOOKAHEAD_MIN_M = 8.0
_LOOKAHEAD_MAX_M = 35.0
_MAX_RAW_CORRECTION = 0.004
_DEFAULT_TAU_S = 0.4
_DEFAULT_ROC_PER_S = 0.004        # 1/m per second

_LINE_STD_BP = (0.20, 0.60)       # per-line std -> quality multiplier
_LINE_STD_V = (1.0, 0.0)
_SINGLE_LINE_MIN_Q = 0.35         # min per-line quality to reconstruct center
_TRUST_RELEASE_TAU_S = 1.2        # hold trust through short dropouts
_WIDTH_LEARN_TAU_S = 8.0          # slowly learn lane width from two good lines
_WIDTH_CLIP = (2.7, 4.5)

# --- confirmed-curve authority boost [FORD_CURVE_GAIN_20261203] -------------
# 840-segment replay: at |kplan| 0.010-0.040 the car sits ~19 cm outside the
# lane because trust plus the smoothing/rate limit hold the correction below
# what the geometry asks for.  In a CONFIRMED bend (model curvature sustained
# ~0.6 s) lift the authority floor and respond faster; on straights the gate
# stays 0 so the previous smooth behaviour is untouched.
_CURVE_TRUST_FLOOR = 0.95         # authority floor while the gate is open
_CURVE_TAU_SCALE = 0.50           # smoothing tau multiplier
_CURVE_ROC_SCALE = 2.0            # rate-limit multiplier

# Total lateral-acceleration budget for plan + trim.  Smart Cruise Control
# Vision plans v so the model stays under 2.0 m/s^2 (_A_LAT_REG_MAX); the trim
# must not silently spend that headroom on top of it, which is what makes a
# bend feel over-steered.  2.8 sits above the planner target and below the
# 3.0 m/s^2 ISO comfort limit the angle gate uses.
_LAT_ACC_CAP = 2.8                # m/s^2

# --- near-field position term [FORD_LCT_NEAR_20261208] ----------------------
# In a steady bend the model path runs PARALLEL to the lane, just offset, so
# center_la - model_y_la is that offset and dividing it by lookahead**2 turns it
# into a very weak curvature ask - the trim goes quiet exactly where the car sits
# 4-13 cm toward the inside of the bend.  The x=0 error is the term that sees it.
# Gated by the shared bend state, so straights stay bit-identical.
_NEAR_LOOKAHEAD = (6.0, 12.0)     # m, speed mapped


class LaneCenterTrim:
  def __init__(self, bend: BendState | None = None):
    self._correction = 0.0
    self._trust = 0.0
    self._lane_width = 3.2         # conservative default, learned when both lines are good
    # authority of the near-field (x=0) position term; 0 reproduces the old behaviour
    self.near_gain = 0.0
    # BluePilot enable_lane_full_mode_ang: True = lane-line centering + offset;
    # False = keep only the in-lane offset on the model path.
    self.full_mode = True
    # seconds-based tuning, converted with the caller's real dt
    self.tau_s = _DEFAULT_TAU_S
    self.roc_per_s = _DEFAULT_ROC_PER_S
    # total lateral-acceleration budget for plan + trim; see _LAT_ACC_CAP
    self.latacc_cap = _LAT_ACC_CAP
    # shared bend estimate; own instance keeps the class usable stand-alone
    self._bend = bend if bend is not None else BendState()
    self._near_active = False

  def reset(self) -> None:
    self._correction = 0.0
    self._trust = 0.0
    self._near_active = False

  @property
  def correction(self) -> float:
    return self._correction

  @property
  def near_active(self) -> bool:
    """True when the closed-loop near-field term contributed on the last tick."""
    return self._near_active

  def update(self, kappa_cmd: float, model, v_ego: float, enabled: bool, offset: float,
             gain: float, lat_active: bool, lane_change: bool,
             dt: float = 0.05) -> float:
    """Return kappa_cmd plus the lane-centering increment.

    offset (m): positive shifts target left, negative right (y axis is +left).
    gain (0.0-1.0): authority; 0 disables effect without disabling detection.
    dt (s): real call period.  Everything inside is expressed in seconds.
    """
    dt = max(float(dt), 1e-3)
    self._near_active = False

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

    valid, raw = self._raw_correction(model, v_ego, offset, dt)
    if not valid:
      # Let trust bleed off instead of snapping; a single lost frame in a bend
      # must not throw away the whole correction.
      self._trust *= float(np.exp(-dt / _TRUST_RELEASE_TAU_S))
      if self._trust < 0.02:
        self._correction = 0.0
      return kappa_cmd

    g = self._bend.g_boost
    trust_eff = max(self._trust, _CURVE_TRUST_FLOOR * g)
    authority = float(np.clip(gain, 0.0, 1.0)) * speed_factor * trust_eff
    target = float(np.clip(raw, -_MAX_RAW_CORRECTION, _MAX_RAW_CORRECTION)) * authority

    # Never let the trim push total lateral acceleration past the budget the
    # speed planner is already using. Note this can be exactly zero when the plan
    # itself already sits at the cap, which mutes the trim in that bend by design.
    if v_ego > 1.0:
      room = max(self.latacc_cap / (v_ego * v_ego) - abs(kappa_cmd), 0.0)
      target = float(np.clip(target, -room, room))

    tau = self.tau_s * (1.0 - (1.0 - _CURVE_TAU_SCALE) * g)
    alpha = 1.0 - np.exp(-dt / max(tau, 1e-3))
    roc = self.roc_per_s * (1.0 + (_CURVE_ROC_SCALE - 1.0) * g) * dt
    filtered = float(alpha * target + (1.0 - alpha) * self._correction)
    self._correction = float(np.clip(filtered, self._correction - roc,
                                      self._correction + roc))
    return kappa_cmd + self._correction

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

  def _raw_correction(self, model, v_ego: float, offset: float, dt: float) -> tuple[bool, float]:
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

    trust, center_la, center_0 = self._laneline_estimate(model, lookahead, dt)
    if trust <= 0.02:
      return False, 0.0

    e_la = (center_la + offset) - model_y_la
    raw = 2.0 * e_la / (lookahead ** 2)

    # [FORD_LCT_NEAR_20261208] add the car-to-center error at x=0 while the bend
    # gate is open. e0 > 0 means the lane center is to the LEFT of the car, i.e. a
    # positive (leftward) curvature is what brings it back - same sign convention.
    if self.near_gain > 0.0 and self._bend.g_inset > 0.0:
      e0 = center_0 + offset
      l_near = float(np.clip(v_ego, *_NEAR_LOOKAHEAD))
      near = self._bend.g_inset * self.near_gain * 2.0 * e0 / (l_near ** 2)
      raw += near
      self._near_active = abs(near) > 1e-6

    if not np.isfinite(raw):
      return False, 0.0
    return True, float(raw)

  def _laneline_estimate(self, model, lookahead: float, dt: float) -> tuple[float, float, float]:
    """Return (trust, lane_center_at_lookahead, lane_center_at_zero).

    Uses both lines when both are credible; otherwise reconstructs the center
    from one credible line plus the slowly learned lane width.  Trust decays
    slowly so a brief dropout does not blank the controller.
    """
    if not self.full_mode:
      self._trust *= float(np.exp(-dt / _TRUST_RELEASE_TAU_S))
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
          a = 1.0 - np.exp(-dt / _WIDTH_LEARN_TAU_S)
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
      release = float(np.exp(-dt / _TRUST_RELEASE_TAU_S))
      self._trust = max(float(np.clip(q, 0.0, 1.0)), self._trust * release)
      return float(self._trust), float(centers[1]), float(centers[0])
    except (AttributeError, IndexError, TypeError, ValueError):
      return 0.0, 0.0, 0.0
