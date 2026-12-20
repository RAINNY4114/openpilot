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
_SPEED_RAMP_BP = (0.0, 1.0, 3.0)  # m/s  [LCT_LOWSPEED_20261218] 0-11 km/h ramp: launch centering authority
_SPEED_RAMP_V = (0.0, 0.0, 1.0)

_LOOKAHEAD_MIN_M = 8.0
_LOOKAHEAD_MAX_M = 35.0
# [OPT_ANGLE_LCT_WEAVE_20261216] 0.008 was raised on 12-16 to give <30 km/h more trim
# authority (0.004 saturated 33% of those frames), but it also doubled the trim's response
# to the 0.2-0.6 Hz lane-centre noise: on d1/d2 clean 40-60 km/h the trim reached 1.30e-3
# RMS against a plan of 0.72e-3 and the +/-0.002 deviation budget clipped 46-66% of frames.
# Replaying those logs, 0.004 cuts trim 0.2-0.6 Hz and 0.6-1.5 Hz RMS by 19-25% (with
# pos_gain 1.0 by 34-37% / 23-35%) while clean-window |off| stays at 0.07 m.  Restore 0.004.
_MAX_RAW_CORRECTION = 0.004
# [FORD_CURVE_BUDGET_20261220] extra raw headroom at full bend (g_boost=1)
_CURVE_RAW_BOOST = 0.004
_DEFAULT_TAU_S = 0.08
_DEFAULT_ROC_PER_S = 0.02         # 1/m per second

# [FORD_LCT_DAMP_20261210] Error -> curvature here is a PROPORTIONAL law on a
# double integrator: the command is kappa = 2*e/L^2 and the plant turns that
# into a = kappa*v^2 = 2*e, i.e. lateral acceleration proportional to position
# error with no term on the error rate.  That is an undamped oscillator - any
# disturbance rings forever, and with the model/actuation delay it settles into
# the 1.0-1.5 Hz weave measured on route 000001a2 (steer +/-18 deg, curvature
# residual std 0.0042 = the output clip, so it was bang-banging between the
# limits).  The old build only looked calm because the tick-rate bug made the
# rate limit 5x slower, which acted as a low-pass and hid the ring - at the
# cost of the trim never building up.  A lead term on the error rate supplies
# the missing damping and leaves steady-state authority untouched, so centring
# stays exactly as strong as it is.
_DAMPING_T_S = 2.0                # lead time; 0 restores the old undamped law
# [FORD_LCT_EDOT_FILTER_20261215] 0.15 s was not enough: the lane-centre at x=0
# is noisy in the 0.5-2 Hz band and the lead term differentiates it, so the trim
# swung +-3e-3 1/m every 0.2 s on c9 (std 1.4e-3 against a plan whose own >0.5 Hz
# content is 0.16e-3).  Replaying c9 (v>40 km/h, 0.5 Hz split) with a longer
# low-pass on e_dot before the lead term: 0.30 s -9% trim high / -6% cmd high,
# 0.50 s -22% / -16%, 0.80 s -35% / -25%.  Stopped at 0.30 s: the filter also
# lags the derivative the lead term is supposed to use, and the ring it damps
# sits at 1.0-1.5 Hz, where 0.50 s already costs ~75 deg of phase.  0.30 s with
# the lead trimmed to 0.8 s keeps the damping at that frequency while still
# taking the >0.5 Hz noise down (filt0.5+lead0.8 on c9: trHigh -47%, |trim|
# -21%).  Averaging e over 2-8 frames was tried first and did nothing (the noise
# sits below the 3-frame boxcar).
_E_DOT_FILTER_S = 0.30            # low-pass on e_dot so model noise is not amplified

# The rate limit is a comfort knob, so it has to be expressed as a jerk budget:
# d(kappa)/dt * v^2 is lateral jerk.  A fixed 0.02 1/m/s is gentle at 33 km/h
# (1.7 m/s^3) and violent at 90 km/h (12 m/s^3), so cap it by speed as well.
_JERK_BUDGET = 2.0                # m/s^3

# --- blendful source [FORD_LCT_BLENDFUL_20261210] ---------------------------
# sunnypilot already publishes a lane-centre curvature (`modelDataV2SP
# .blendfulCurvature`) built by modeld_v2/blendful.py: lane-width learning,
# per-line probability/quality gating, going-around detection and its own
# jerk-limited build/release.  Re-deriving the same quantity here from the raw
# lane lines duplicated that work and did it worse -- on 157 minutes of rlog the
# local estimator scored 0.20-0.43 mean quality and dropped the trim entirely
# for a large share of frames, which is why centring did nothing on straights.
#
# Using the published curvature makes the loop dynamics unchanged if the gain is
# halved: the local law asks for kappa = pos_gain*e/L^2 while blendful gives
# ec = 2e/L^2, so Kc = pos_gain/2 reproduces the same e'' = -pos_gain*e.  The
# win is availability and estimator quality, not authority.
_BLENDFUL_MIN_TRUST = 0.25        # validity gate: below this fall back to the local estimator
# Authority floor while blendful is the source.  blendful already tapers its own
# curvature toward the model path when the lines degrade (per-line quality,
# going-around, its own jerk-limited release), so re-applying its trust as a
# second authority ramp would double-count the same uncertainty and bring back
# the "trim is intermittent" behaviour that the local estimator suffered from.
# Trust is therefore only a validity gate; this floor keeps the bottom of the
# range from going soft.
_BLENDFUL_TRUST_FLOOR = 0.85

# Position gain of the law, in 1/s^2.  kappa = (pos_gain*e + lead*e_dot)/L^2
# makes the closed loop e'' + pos_gain*lead*e_dot + pos_gain*e = 0, i.e.
#   omega_n = sqrt(pos_gain),  zeta = lead*sqrt(pos_gain)/2
# so the pair below is the whole tuning surface.  2.0 was the implicit value
# before (kappa = 2e/L^2) and it is what makes the loop marginal.
_POS_GAIN = 1.0

_LINE_STD_BP = (0.20, 0.60)       # per-line std -> quality multiplier
_LINE_STD_V = (1.0, 0.0)
_SINGLE_LINE_MIN_Q = 0.35         # min per-line quality to reconstruct center
_TRUST_RELEASE_TAU_S = 1.2        # hold trust through short dropouts
_WIDTH_LEARN_TAU_S = 8.0          # slowly learn lane width from two good lines
_WIDTH_CLIP = (2.7, 4.5)

# [FORD_LCT_ROBUST_20261220] Night tunnel / dashed-line protection.
# Measured on route 0000000b seg16 (22 m/s tunnel): laneLineProbs collapsed to
# 0.01-0.05 for 1.5-2.5 s, the car drifted 1.3-1.6 m to the lane edge, then the
# model re-associated the lane pair to the ADJACENT lane in 0.1-0.15 s (offset
# jump +-2.8-3.0 m, lane std 0.05 -> 1-3 m).  Trust used to jump straight to the
# new high q and the trim steered the car across the dashed line.  Guard the
# lane-pair jump and rate-limit trust acquisition; hold/fade the last trim on
# invalid frames instead of dropping it to zero.
_TRUST_RISE_TAU_S = 0.40          # trust acquisition time constant (s)
_LANE_JUMP_GUARD_M = 1.2          # reject lane-center jumps larger than this (m)
_LANE_JUMP_GUARD_TAU_M = 0.6      # tighter jump threshold while line std is high (m)
_LANE_STD_SUSPECT = 0.40          # line std above which a jump is suspect
_LANE_JUMP_HOLD_S = 2.0           # hold-off before accepting a persistent new lane pair (s)
_WIDTH_JUMP_M = 0.7               # reject both-lines width jumps larger than this (m)

# --- confirmed-curve authority boost [FORD_CURVE_GAIN_20261203] -------------
# 840-segment replay: at |kplan| 0.010-0.040 the car sits ~19 cm outside the
# lane because trust plus the smoothing/rate limit hold the correction below
# what the geometry asks for.  In a CONFIRMED bend (model curvature sustained
# ~0.6 s) lift the authority floor and respond faster; on straights the gate
# stays 0 so the previous smooth behaviour is untouched.
_CURVE_TRUST_FLOOR = 0.95         # authority floor while the gate is open
# These two were 0.50 and 2.0: "in a confirmed bend, respond faster".  They were
# tuned while the tick-rate bug made the base loop 5x too slow, so they were
# compensating for a defect that no longer exists; at the corrected rate they
# only spent stability margin.  Both are neutral now.
_CURVE_TAU_SCALE = 1.0            # smoothing tau multiplier
_CURVE_ROC_SCALE = 1.0            # rate-limit multiplier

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
    # [FORD_LCT_TRUSTFLOOR_20261219] minimum authority on valid lane-line frames.
    # 0.0 keeps the old trust-only law; >0 stops the noisy model lane-line std
    # (0.45-0.55 m on local roads) from scaling the trim ask down to ~40%.
    self.trust_floor = 0.0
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
    # lead-term state, see _DAMPING_T_S
    self.damping_t_s = _DAMPING_T_S
    self.pos_gain = _POS_GAIN
    # tunable validity gate for the blendful source; see _BLENDFUL_MIN_TRUST
    self.blendful_min_trust = _BLENDFUL_MIN_TRUST
    # scale on the blendful delta; 1.0 reproduces the local loop gain exactly
    # when blendful reports the full ask.  Do not raise it: see _blendful_correction
    self.blendful_gain = 1.0
    # 1 = blendful preferred (local as fallback), 2 = local preferred (blendful
    # only fills the frames the local estimator cannot use).  See update().
    self.blendful_mode = 2
    # [DP_LCT_BLENDFUL_ONCE_20261220] On this device modeld_v2 already adds the
    # blendful delta to modelV2.action.desiredCurvature, so the trim's own
    # blendful path would add the same correction twice.  When True it is
    # disabled here (the branch adds it only in the Ford layer because its
    # modeld only publishes the value).  Set False if modeld stops injecting.
    self.blendful_from_modeld = False
    self._e_prev = 0.0
    self._e_dot = 0.0
    self._e_valid = False
    # which estimator produced the last error, so a source switch can break the
    # lead-term history instead of differencing across two different scales
    self._src = None
    # per-tick authority source; None means "use the local estimator's _trust"
    self._src_trust = None
    # [FORD_LCT_ROBUST_20261220] lane-pair jump guard / trust-rise state
    self._time_s = 0.0
    self._prev_center0 = None
    self._jump_hold_until = 0.0

  def reset(self) -> None:
    self._correction = 0.0
    self._trust = 0.0
    self._near_active = False
    self._e_prev = 0.0
    self._e_dot = 0.0
    self._e_valid = False
    self._src = None
    self._src_trust = None
    self._time_s = 0.0
    self._prev_center0 = None
    self._jump_hold_until = 0.0

  @property
  def correction(self) -> float:
    return self._correction

  @property
  def near_active(self) -> bool:
    """True when the closed-loop near-field term contributed on the last tick."""
    return self._near_active

  def update(self, kappa_cmd: float, model, v_ego: float, enabled: bool, offset: float,
             gain: float, lat_active: bool, lane_change: bool,
             dt: float = 0.05, blendful=None) -> float:
    """Return kappa_cmd plus the lane-centering increment.

    offset (m): positive shifts target left, negative right (y axis is +left).
    gain (0.0-1.0): authority; 0 disables effect without disabling detection.
    dt (s): real call period.  Everything inside is expressed in seconds.
    blendful: (delta_curvature, trust) from modelDataV2SP, or None.  What it is
              used for depends on blendful_mode: 1 = prefer it, 2 = use it only
              when the local estimator has nothing.
    """
    dt = max(float(dt), 1e-3)
    self._time_s += dt
    self._near_active = False
    # authority source for THIS tick; _trust stays the local estimator's own
    # quality state so a blendful gap-fill cannot leave elevated authority behind
    # when the local estimator comes back on marginal lines
    self._src_trust = None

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

    if self.blendful_mode >= 2:
      # Local estimator first, so the delivered authority on a normal frame is
      # exactly what it was before blendful existed.  blendful only fills the
      # ~28% of frames where the lane lines are unusable -- measured on route
      # 000001a2 it is valid on 3.7% of frames the local estimator is not.
      valid, raw, src = self._raw_correction(model, v_ego, offset, dt)
      if not valid:
        valid, raw, src = self._blendful_correction(blendful, v_ego, offset, dt)
    else:
      valid, raw, src = self._blendful_correction(blendful, v_ego, offset, dt)
      if not valid:
        valid, raw, src = self._raw_correction(model, v_ego, offset, dt)
    if not valid:
      # [FORD_LCT_HOLD_20261220] Hold-and-fade the last trim instead of
      # returning bare kappa_cmd: a 1.5-2.5 s tunnel lane-line dropout used to
      # zero the lane-centering term instantly, leaving only the model path
      # curvature and letting the car drift 1.3-1.6 m to the lane edge.
      self._trust *= float(np.exp(-dt / _TRUST_RELEASE_TAU_S))
      # break the lead-term history: differencing across a dropout would inject
      # a huge fake rate on the first good frame back
      self._e_valid = False
      self._src = None
      low = float(np.clip((8.33 - v_ego) / 2.33, 0.0, 1.0))
      tau = self.tau_s * (1.0 - low) + min(self.tau_s, 0.30) * low
      alpha = 1.0 - np.exp(-dt / max(tau, 1e-3))
      roc_per_s = min(self.roc_per_s, _JERK_BUDGET / max(v_ego * v_ego, 1.0))
      roc_per_s = roc_per_s * (1.0 - low) + max(roc_per_s, 0.006) * low
      roc = roc_per_s * dt
      filtered = float((1.0 - alpha) * self._correction)
      self._correction = float(np.clip(filtered, self._correction - roc,
                                        self._correction + roc))
      if abs(self._correction) < 1e-6:
        self._correction = 0.0
      return kappa_cmd + self._correction

    if src != self._src:
      # blendful and the local estimator both report a position error in metres,
      # but they are independent estimates and can disagree by tens of cm.  A
      # switch must not be differenced as if it were motion.
      self._e_valid = False
      self._src = src

    g = self._bend.g_boost
    base_trust = self._trust if self._src_trust is None else self._src_trust
    trust_eff = max(base_trust, _CURVE_TRUST_FLOOR * g, self.trust_floor)
    authority = float(np.clip(gain, 0.0, 1.0)) * speed_factor * trust_eff
    raw_lim = _MAX_RAW_CORRECTION + _CURVE_RAW_BOOST * float(self._bend.g_boost)
    target = float(np.clip(raw, -raw_lim, raw_lim)) * authority

    # Never let the trim push total lateral acceleration past the budget the
    # speed planner is already using. Note this can be exactly zero when the plan
    # itself already sits at the cap, which mutes the trim in that bend by design.
    if v_ego > 1.0:
      room = max(self.latacc_cap / (v_ego * v_ego) - abs(kappa_cmd), 0.0)
      target = float(np.clip(target, -room, room))

    # [LCT_LOWSPEED_20261218] Below ~30 km/h the 2 s tau / 0.0008 roc highway
    # tuning left the trim crawling while the lane offset was 10-20 cm. Give the
    # low-speed range a faster response (tau <= 0.30 s, roc >= 0.006/s) and blend
    # back to the highway tuning between 21.6 and 30 km/h.
    low = float(np.clip((8.33 - v_ego) / 2.33, 0.0, 1.0))
    tau = self.tau_s * (1.0 - (1.0 - _CURVE_TAU_SCALE) * g)
    tau = tau * (1.0 - low) + min(tau, 0.30) * low
    alpha = 1.0 - np.exp(-dt / max(tau, 1e-3))
    roc_per_s = min(self.roc_per_s, _JERK_BUDGET / max(v_ego * v_ego, 1.0))
    roc_per_s = roc_per_s * (1.0 - low) + max(roc_per_s, 0.006) * low
    roc = roc_per_s * (1.0 + (_CURVE_ROC_SCALE - 1.0) * g) * dt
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

  def _lead_error(self, err: float, dt: float) -> float:
    """Add the damping term to a lateral position error, in metres.

    Used by the local estimator.  The law below is proportional in position
    error, which on a double integrator has no damping at all; the error rate is
    what stops the ring.  The blendful path needs the same damping but has no
    position error to difference, so it uses the curvature-domain twin
    `_lead_curvature` with the same lead time.
    """
    if self.damping_t_s <= 0.0:
      self._e_prev = err
      self._e_valid = True
      return err
    if self._e_valid:
      e_dot_raw = (err - self._e_prev) / dt
      a = 1.0 - float(np.exp(-dt / _E_DOT_FILTER_S))
      self._e_dot = a * e_dot_raw + (1.0 - a) * self._e_dot
    else:
      self._e_dot = 0.0
      self._e_valid = True
    self._e_prev = err
    return err + self.damping_t_s * self._e_dot

  def _lead_curvature(self, k: float, dt: float) -> float:
    """Add the damping term in the CURVATURE domain.

    The local law is pos_gain*(e + lead*e')/L^2.  Substituting e = ec*L^2/2
    gives pos_gain/2*(ec + lead*ec'), so the same lead time applies to the
    curvature error with no lookahead conversion at all.  That matters: blendful
    uses its own lookahead (max(1.5*v, 10) m) while the local estimator uses
    clip(v, 8, 35) m, so converting through metres and back would rescale the
    correction by the ratio of the two lookaheads squared.
    """
    if self.damping_t_s <= 0.0:
      self._e_prev = k
      self._e_valid = True
      return k
    if self._e_valid:
      k_dot_raw = (k - self._e_prev) / dt
      a = 1.0 - float(np.exp(-dt / _E_DOT_FILTER_S))
      self._e_dot = a * k_dot_raw + (1.0 - a) * self._e_dot
    else:
      self._e_dot = 0.0
      self._e_valid = True
    self._e_prev = k
    return k + self.damping_t_s * self._e_dot

  def _blendful_correction(self, blendful, v_ego: float, offset: float,
                           dt: float) -> tuple[bool, float, str]:
    """Use sunnypilot's published lane-centre correction instead of rebuilding it.

    `blendfulCurvature` is built in the modeld process from the raw model
    tensors (lane-width learning, per-line probability/quality gating,
    going-around detection, its own jerk-limited build and release), so it
    cannot be reconstructed here from `modelV2` alone -- card only sees the
    downsampled message.

    It is a DELTA, not an absolute curvature.  blendful._target() returns
    trust*dk with `error ~ dk*x^2/2`, i.e. dk = 2e/L^2, and modeld applies it as
    `desired_curvature += blendful(...)`.  Measured on route 000001a2 over 1106
    clean frames: corr(blendfulCurvature, 2e/L^2) = +0.89 with 93-96% sign
    agreement, while corr(2e/L^2, modelCurvature) is only +0.23 -- so
    differencing it against the model curvature, which an earlier version of
    this function did, was simply wrong.

    Scaling: with ec = 2e/L^2 the local law is pos_gain/2*(ec + lead*ec'), so
    blendful_gain = 1.0 reproduces the local loop exactly when blendful reports
    the full geometric ask.  On real logs it reports only ~0.24-0.27 of that
    (median ratio over 965 frames of route 000001a2: 0.267, p25 0.162, p75
    0.475, correlation with the local law +0.84, sign agreement 91%), because it
    is trust-scaled and rate-limited by design.  Dividing by its trust does not
    recover the gap (median trust on those frames is already 0.93), so the
    attenuation is inherent to blendful, not a conversion error.

    Consequence, and the reason blendful_gain must stay at 1.0: the delivered
    correction is ~4x softer than the local law, which also divides omega_n by
    ~2.  A sweep over attenuation 0.15-1.0 x speed 9.3-25 m/s found that
    gain > 1.0 or lead > 2.0 diverges once the attenuation exceeds ~0.7, because
    the loop gain then crosses the delay-limited boundary.  gain = 1.0 with
    lead = 2.0 is the only combination that stays stable across the whole range
    (worst case 11.5 s settle, 1.5 cm residual, 1.04 m/s^3 jerk, no divergence)
    and it is also 2-4x gentler than the local law (jerk 0.26-0.52 vs 1.04).
    """
    if blendful is None or self.blendful_from_modeld:
      return False, 0.0, "local"
    if not self.full_mode:
      # Lanefull off means "model path plus the user bias only".  blendful IS a
      # lane-line centring estimate, so it must not sneak past that switch.
      return False, 0.0, "local"
    try:
      k_delta, trust = float(blendful[0]), float(blendful[1])
    except (IndexError, TypeError, ValueError):
      return False, 0.0, "local"
    if not (np.isfinite(k_delta) and np.isfinite(trust)):
      return False, 0.0, "local"
    if trust < self.blendful_min_trust:
      return False, 0.0, "local"

    self._src_trust = max(float(np.clip(trust, 0.0, 1.0)), _BLENDFUL_TRUST_FLOOR)
    lookahead = float(np.clip(v_ego, _LOOKAHEAD_MIN_M, _LOOKAHEAD_MAX_M))
    raw = 0.5 * self.pos_gain * self.blendful_gain * self._lead_curvature(k_delta, dt)
    raw += self.pos_gain * offset / (lookahead ** 2)
    if not np.isfinite(raw):
      return False, 0.0, "local"
    return True, float(raw), "blendful"

  def _raw_correction(self, model, v_ego: float, offset: float,
                      dt: float) -> tuple[bool, float, str]:
    # World-model path: the no-correction baseline, sampled in the model's own
    # x domain (which is distance in metres for this model).
    pos = self._finite_series(model.position.x, model.position.y)
    if pos is None:
      return False, 0.0, "local"
    px, py = pos
    if px[-1] < _LOOKAHEAD_MIN_M:
      return False, 0.0, "local"
    lookahead = float(np.clip(v_ego, _LOOKAHEAD_MIN_M, _LOOKAHEAD_MAX_M))
    model_y_la = float(np.interp(lookahead, px, py))

    if not self.full_mode:
      # Lanefull off: keep the original in-lane offset-only behaviour.  The
      # target is the model's own path, so the only error is the user bias.
      self._trust = 1.0
      return True, 2.0 * offset / (lookahead ** 2), "local"

    trust, center_la, center_0 = self._laneline_estimate(model, lookahead, dt)
    if trust <= 0.02:
      return False, 0.0, "local"

    e_la = (center_la + offset) - model_y_la

    # Lead term, shared with the blendful path; see _lead_error.
    raw = self.pos_gain * self._lead_error(e_la, dt) / (lookahead ** 2)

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
      return False, 0.0, "local"
    return True, float(raw), "local"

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
      width_jump = 0.0

      if good_l and good_r:
        lv = np.array([float(np.interp(x, lx, ly)) for x in xs])
        rv = np.array([float(np.interp(x, rx, ry)) for x in xs])
        width = float(np.clip(rv[1] - lv[1], *_WIDTH_CLIP))
        width_jump = abs(width - self._lane_width)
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

      # [FORD_LCT_ROBUST_20261220] reject a lane-pair re-association jump.
      # A real lane change is smooth or flagged by lane_change; a +-1.2 m step
      # in one frame (0.05 s) while the car is near a dashed line is the model
      # flipping to the adjacent lane.  Hold off for _LANE_JUMP_HOLD_S so the
      # trim fades its old correction instead of steering across the line.
      suspect = False
      if self._prev_center0 is not None:
        jump = abs(float(centers[0]) - self._prev_center0)
        std_min = min(float(stds[1]), float(stds[2]))
        thresh = _LANE_JUMP_GUARD_M if std_min <= _LANE_STD_SUSPECT else _LANE_JUMP_GUARD_TAU_M
        if jump > thresh:
          suspect = True
        elif good_l and good_r and width_jump > _WIDTH_JUMP_M:
          suspect = True
      if suspect:
        if self._jump_hold_until <= 0.0:
          self._jump_hold_until = self._time_s + _LANE_JUMP_HOLD_S
          return 0.0, 0.0, 0.0
        if self._time_s < self._jump_hold_until:
          return 0.0, 0.0, 0.0
        # hold expired: accept the persistent new lane pair
        self._jump_hold_until = 0.0
      else:
        self._jump_hold_until = 0.0
      self._prev_center0 = float(centers[0])

      width_tol = float(np.clip(interp(self._lane_width, _WIDTH_TOLERANCE_BP,
                                       _WIDTH_TOLERANCE_V), 0.0, 1.0))
      q *= width_tol
      q = float(np.clip(q, 0.0, 1.0))
      # rate-limit trust acquisition so a re-locked lane pair cannot take full
      # authority on its first high-probability frame
      q = min(q, self._trust + dt / _TRUST_RISE_TAU_S)
      release = float(np.exp(-dt / _TRUST_RELEASE_TAU_S))
      self._trust = max(q, self._trust * release)
      return float(self._trust), float(centers[1]), float(centers[0])
    except (AttributeError, IndexError, TypeError, ValueError):
      return 0.0, 0.0, 0.0
