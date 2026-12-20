#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Ford lateral pipeline -- shared bend state + in-bend inset compensation.

WHY THIS FILE EXISTS
--------------------
Angle mode, lane-centring (LCT) and the in-bend "inset" trim grew up separately
and ended up as five stages that each derived their own idea of "is the car in a
bend" from a different quantity, with a different threshold and a different unit:

    stage              signal                 ramp
    -----------------  ---------------------  ------------------------------
    VLT taper          |k_plan|               0.0050 -> 0.0200  (inverse)
    inset (open loop)  |k_plan|               0.0008 -> full
    LCT near field     |k_model(t=0.30)|      0.0005 -> 0.0025
    LCT authority      |k_model(t=0.30)|      0.0025 -> 0.0080
    angle gate         lat_accel              0.90 / 0.65 hysteresis

No single threshold was wrong, but tuning one silently moved the effective
behaviour of the others: raising the LCT boost ramp also moved the point where
the near-field term was already at full authority, so a "straight-line feel"
change arrived bundled with a bend change and every A/B test was confounded.

`BendState` collapses that into one estimate, computed once per lateral tick and
shared by reference.  The mapping curves are numerically identical to the
originals, so this is a structural change, not a retune -- but from now on there
is exactly one block of numbers to edit and the stages cannot disagree.

`InsetTrim` merges the two implementations of the SAME physical correction:

  * open loop   -- `dp_lct_curve_bias`: kappa *= (1 - bias * ramp(|k|)).
                   Encodes the measured ~45*|k| m inward offset from the
                   453-route world-model scan.  Blind to what the car is doing.
  * closed loop -- LCT near-field term: 2*e0/l_near^2 from the lane lines.
                   Correct in principle, but needs a credible lane line.

Running both at once double-corrects.  That is exactly what happened while the
near-field term was being validated: `dp_lct_near` defaulted to 0 so only the
open-loop path ever ran, and nobody noticed the two would stack.  `InsetTrim`
gives the closed loop priority and fades the open loop to CLOSED_LOOP_YIELD
while the near-field term is actually contributing.

TICK RATE
---------
Everything here is expressed in SECONDS and converted per tick by the caller.
`FordPathAngleGate.update()` runs inside `frame % STEER_STEP == 0`, i.e. at
100 / STEER_STEP = 20 Hz -- not the 100 Hz the old per-tick constants assumed.
Per-tick numbers whose meaning depended on an assumed rate are gone.
"""
import numpy as np
from numpy import interp

try:
  from openpilot.selfdrive.modeld.constants import ModelConstants
  _T_IDXS = np.array(ModelConstants.T_IDXS)
except Exception:
  _T_IDXS = None

# --- thresholds: the only place a "bend" is defined -------------------------
_MODEL_T_S = 0.30          # model lookahead the bend estimate is read at
_GATE_TAU_S = 0.6          # confirmed-bend smoothing for the authority gate

INSET_GATE_BP = (0.0005, 0.0025)   # |k_model| -> near-field inset authority
# [FORD_BEND_ACTION_20261220] was (0.0025, 0.0080): with the action-head
# curvature used as k_model, 0.0025 never opened on 22 m/s gentle bends
# (|k| ~1.0-2.5e-3, 0.5-1.2 m/s^2) even though LCT/inset were needed.
BOOST_GATE_BP = (0.0010, 0.0035)   # |k_model| -> LCT authority boost
VLT_GATE_BP = (0.0050, 0.0200)     # |k_plan|  -> VLT hands back (1 = hand back)

_CURVE_BIAS_KREF = 0.0008          # |k| at which the open-loop inset is full
CLOSED_LOOP_YIELD = 0.85           # open-loop authority left while closed loop runs
_MIN_V_MS = 5.0                    # [FORD_INSET_MINV_20261219] was 9.0; unlock city-bend inset (v>18 km/h)


class BendState:
  """One bend estimate, shared by VLT / inset / LCT / angle gate.

  Two curvature sources are kept on purpose, because they answer different
  questions and must not be mixed:

    k_plan  -- what the planner is ASKING for.  Drives how much inset correction
               is warranted (the measured offset scales with the plan) and when
               VLT should hand control back to the planner.
    k_model -- what the road is actually DOING, straight from the world model.
               Drives how much authority the closed-loop LCT has earned.  Using
               the plan here would let a planner mistake unlock extra authority.

  `k_mag` is max(|k_plan|, |k_model|) and is reporting only.
  """

  __slots__ = ("k_plan", "k_model", "k_mag", "lat_accel",
               "g_boost", "g_inset", "g_vlt")

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.k_plan = 0.0
    self.k_model = 0.0
    self.k_mag = 0.0
    self.lat_accel = 0.0
    self.g_boost = 0.0
    self.g_inset = 0.0
    self.g_vlt = 1.0

  @staticmethod
  def model_curvature(model, v_ego: float, t_s: float = _MODEL_T_S, action_curvature=None) -> float:
    """|curvature| the world model predicts t_s ahead, 0.0 if unavailable.

    [FORD_BEND_ACTION_20261220] The plan-path orientationRate alone badly
    under-reports high-speed gentle bends: on seg16 (22 m/s tunnel) it is only
    ~0.33x the model action's desired curvature (median 0.46e-3 vs 1.72e-3),
    which kept g_inset/g_boost/curve_model shut.  Use the larger of the plan
    prediction and the model action demand, so bend gates follow what the
    model actually asks the car to do.

    [DP_CURVE_LEAD_20261220] `action_curvature` lets the caller pass the
    pre-blendful model curvature published in modelDataV2SP.modelCurvature.
    On this device modeld adds blendful's lane-centre delta into
    modelV2.action.desiredCurvature, and that lane-centring term must not be
    mistaken for road curvature by the bend gates; when None we fall back to
    model.action.desiredCurvature for stand-alone callers/replays.
    """
    k_act = 0.0
    if action_curvature is not None:
      try:
        k_act = abs(float(action_curvature))
      except (TypeError, ValueError):
        k_act = 0.0
      if not np.isfinite(k_act):
        k_act = 0.0
    if model is None:
      return k_act
    k_pred = 0.0
    if _T_IDXS is not None:
      try:
        rates = np.asarray(model.orientationRate.z, dtype=float)
        if rates.size == _T_IDXS.size and np.isfinite(rates).all():
          k_pred = abs(float(np.interp(t_s, _T_IDXS, rates))) / max(float(v_ego), 0.1)
      except (AttributeError, IndexError, TypeError, ValueError):
        k_pred = 0.0
    if action_curvature is None:
      try:
        k_act = abs(float(model.action.desiredCurvature))
      except (AttributeError, TypeError, ValueError):
        k_act = 0.0
      if not np.isfinite(k_act):
        k_act = 0.0
    return max(k_pred, k_act)

  def update(self, k_plan: float, k_model: float, v_ego: float, dt: float) -> None:
    self.k_plan = float(k_plan)
    self.k_model = float(k_model) if np.isfinite(k_model) else 0.0
    self.k_mag = max(abs(self.k_plan), abs(self.k_model))
    self.lat_accel = abs(self.k_plan) * max(float(v_ego), 1.0) ** 2

    # Instant gates: these mirror the original per-frame interpolations exactly.
    self.g_inset = _ramp(self.k_model, INSET_GATE_BP)
    self.g_vlt = 1.0 - _ramp(self.k_plan, VLT_GATE_BP)

    # Smoothed gate: a single noisy frame must not unlock extra LCT authority.
    want = _ramp(self.k_model, BOOST_GATE_BP)
    a = 1.0 - np.exp(-max(float(dt), 1e-4) / _GATE_TAU_S)
    self.g_boost += a * (want - self.g_boost)


def _ramp(value: float, bp) -> float:
  return float(np.clip(interp(abs(float(value)), bp, (0.0, 1.0)), 0.0, 1.0))


class InsetTrim:
  """In-bend inward-offset correction.  Closed loop first, open loop as fallback.

  The car sits ~45*|k| metres toward the inside of a bend.  Two independent ways
  to remove it existed; this class owns both and guarantees they never stack.
  """

  __slots__ = ("bias", "authority", "closed_loop_live")

  def __init__(self):
    self.bias = 0.0
    self.authority = 0.0
    self.closed_loop_live = False

  def reset(self) -> None:
    self.authority = 0.0
    self.closed_loop_live = False

  def delta(self, k_ref: float, v_ego: float, closed_loop_live: bool) -> float:
    """Curvature delta that removes the in-bend inward offset (sign follows -k_ref).

    Returned as a DELTA rather than a scaled curvature so it composes with the
    lane-centring increment instead of scaling it: the measured offset is
    proportional to the planner's bend, not to whatever the trim happened to add,
    and multiplying the total would quietly weaken lane centring by `bias`.

    k_ref is the raw planner curvature: the offset scales with the plan, not with
    the already-trimmed command, so the ramp must not chase its own output.
    """
    self.closed_loop_live = bool(closed_loop_live)
    if self.bias <= 0.0 or v_ego <= _MIN_V_MS:
      self.authority = 0.0
      return 0.0

    ramp = min(abs(float(k_ref)) / _CURVE_BIAS_KREF, 1.0)
    scale = 1.0 - (CLOSED_LOOP_YIELD if self.closed_loop_live else 0.0)
    self.authority = float(np.clip(self.bias * ramp * scale, 0.0, 0.30))
    return -float(k_ref) * self.authority
