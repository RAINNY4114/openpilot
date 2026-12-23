import math
import numpy as np
from opendbc.can import CANPacker
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY, Bus, DT_CTRL, apply_hysteresis, structs
from opendbc.car.ford import fordcan
from opendbc.car.ford.values import CarControllerParams, FordFlags, CAR
from opendbc.car.interfaces import CarControllerBase, V_CRUISE_MAX
from opendbc.sunnypilot.car.ford.icbm import IntelligentCruiseButtonManagementInterface
from opendbc.sunnypilot.car.ford.lane_center_trim import LaneCenterTrim
from opendbc.sunnypilot.car.ford.lat_pipeline import BendState, InsetTrim

try:
  from openpilot.cereal import messaging as _cereal_messaging
  from openpilot.selfdrive.modeld.constants import ModelConstants
  _BP_MODEL_AVAILABLE = True
except Exception:
  _cereal_messaging = None
  ModelConstants = None
  _BP_MODEL_AVAILABLE = False

LongCtrlState = structs.CarControl.Actuators.LongControlState
VisualAlert = structs.CarControl.HUDControl.VisualAlert

def anti_overshoot(apply_curvature, apply_curvature_last, v_ego):
  diff = 0.1
  tau = 5  # 5s smooths over the overshoot
  dt = DT_CTRL * CarControllerParams.STEER_STEP
  alpha = 1 - np.exp(-dt / tau)

  lataccel = apply_curvature * (v_ego ** 2)
  last_lataccel = apply_curvature_last * (v_ego ** 2)
  last_lataccel = apply_hysteresis(lataccel, last_lataccel, diff)
  last_lataccel = alpha * lataccel + (1 - alpha) * last_lataccel

  output_curvature = last_lataccel / (max(v_ego, 1) ** 2)

  return float(np.interp(v_ego, [5, 10], [apply_curvature, output_curvature]))


def apply_creep_compensation(accel: float, v_ego: float) -> float:
  creep_accel = np.interp(v_ego, [1., 3.], [0.6, 0.])
  creep_accel = np.interp(accel, [0., 0.2], [creep_accel, 0.])
  accel -= creep_accel
  return float(accel)


_DT_MDL = 0.05
_VLT_T_EXTRA_MAX = 0.05
_VLT_V_LOW_MS = 25.0 * 0.44704
_VLT_V_HIGH_MS = 55.0 * 0.44704
_EXIT_BLEND_SCALE = 0.25
_EXIT_FALLING_DK = 0.010
# The VLT taper ramp (_VLT_KAPPA_FULL/_VLT_KAPPA_TAPER) and the inward-cut ramp
# (_CURVE_BIAS_KREF) now live in lat_pipeline.py together with every other bend
# threshold, so this file no longer defines any of them.

# Straight-line budget for the lane-centering trim. The zero-target branch below
# feeds c2 straight to CAN without the in-curve alpha scaling, so cap the trim
# increment there: 0.0015 1/m is ~1.18 m/s^2 at 28 m/s, well inside the 2.8 cap.
_LCT_STRAIGHT_CLIP = 0.0015
# [FORD_LCT_LOWSPEED_20261216] 0.0015 is the right cap at 28 m/s (1.18 m/s^2) but
# only 0.12 m/s^2 at 9.7 m/s, so at 30-40 km/h it clipped 69-77% of the frames
# while the offset stayed at ~0.2 m (the law asks e/L^2 = 2.1e-3 there).  Hold
# the same lateral-acceleration ceiling below 28 m/s and cap it at the trim's own
# 0.004 1/m, so above 28 m/s nothing changes.
_STRAIGHT_LATACC = _LCT_STRAIGHT_CLIP * 28.0 * 28.0
# [OPT_ANGLE_LCT_WEAVE_20261216] 0.008 doubled the straight-branch trim cap together
# with _MAX_RAW_CORRECTION.  On d1/d2 clean 40-60 km/h the trim then chased the 0.2-0.6 Hz
# lane-centre noise (trim 1.30e-3 RMS vs the plan's 0.72e-3) and saturated the +/-0.002
# deviation budget on 46-66% of frames.  Replaying the same logs: 0.004 cuts the trim's
# 0.2-0.6 Hz and 0.6-1.5 Hz RMS by 19-25% (together with pos_gain 1.0 by 34-37% / 23-35%)
# while clean-window |off| stays at 0.07 m.  Back to 0.004, aligned with _MAX_RAW_CORRECTION.
# [LANE_CENTER_TUNE_20261222] aligned with _MAX_RAW_CORRECTION=0.008 (the 12-21
# late build cut it to 0.004 together with the weaker LCT law, which clipped the
# straight-branch trim to ~half of what the bend geometry asks).
_STRAIGHT_CLIP_MAX = 0.008
# [FORD_LCT_LOWSPEED_20261216] The startup zeroing below used self.min_v (8 m/s
# = 29 km/h), so every frame under 29 km/h discarded the trim AND the path
# curvature: on routes ca/cb (median 17.5 km/h) 90-100% of the 20-30 km/h frames
# output c2 ~= 0 while the trim asked for 0.5-1.9e-3, and the lane offset sat at
# 0.21-0.24 m.  The rightward pull it was written for happens at launch, so stop
# zeroing at 3 m/s (11 km/h); above that the straight branch tracks k_plan +
# trim exactly as it already does above 29 km/h.  The path-angle gate keeps its
# own min_v, so c1 stays off below 29 km/h.
_LCT_ZERO_V = 0.0  # [LOWSPEED_LAUNCH_20261218] blend c2 by v/3 instead of hard zeroing below 3 m/s

# Lateral tick period. FordPathAngleGate.update() runs inside
# `frame % STEER_STEP == 0`; with STEER_STEP = 5 that is 20 Hz, NOT the 100 Hz
# that the per-tick constants used to assume.  Everything time-based is now
# derived from this one number.
_LAT_DT = DT_CTRL * CarControllerParams.STEER_STEP

# [FORD_ALPHA_20261220] alpha blend-weight slew time constants (seconds).
_ALPHA_TAU_UP_S = 0.35
_ALPHA_TAU_DOWN_S = 0.60

# [DP_CURVE_LEAD_20261220] hwh-kavin sp-master-bp-260825 VLT/entry shaping:
# - on curve ENTRY (model predicts more curvature at t_base than the planner
#   now) keep 80% of the extra VLT instead of 100%, so entry pre-steer does not
#   cut the inside line in tight multi-lane turns;
# - taper the VLT blend weight at low speed and on sharp curves while keeping
#   full weight on gentle high-speed bends:
#     b = clip(b * b_speed(v) * b_kappa(|kappa|), min(0.10, b), 0.60)
_VLT_ENTER_KFAC = 0.8
_BMOD_V_BP = (8.0, 22.0)
_BMOD_V_V = (0.45, 1.0)
_BMOD_KAPPA_BP = (0.001, 0.010)
_BMOD_KAPPA_V = (1.0, 0.55)
_BMOD_MIN = 0.10
_BMOD_MAX = 0.60

# [DP_CURVE_LEAD_20261220] PSCM post-override stall blip (mode 0 pulse), from
# the same branch.  After a driver-touch the PSCM can honour path_angle at only
# ~0.5x while the deviation clip pins kappa_cmd to measured + budget; a short
# mode-0 pulse -- the identical panda-clean wire pattern the human-turn override
# sends -- resets the PSCM authority, after which path_angle ramps back in from
# zero through the soft ROC.  The press-release blip fires proactively on the
# falling edge of a sustained press while the car is straight, and the reactive
# stall detector stays as a backstop.
_STALL_HOLD_S = 0.5          # accumulated clip-binding time before a pulse fires
_STALL_BLIP_FRAMES = 6       # mode-0 pulse length (6 frames @ 20 Hz = 300 ms)
_STALL_COOLDOWN_S = 2.0      # re-arm delay after a pulse
_STALL_MAX_BLIPS = 3         # give up on a stuck episode
_PRESS_BLIP_MIN_S = 0.5      # press must last this long before its release earns a pulse
_PRESS_BLIP_MIN_ANGLE_DEG = 10.0  # press must actually move the wheel (noise floor)
_BLIP_MAX_PATH_ANGLE = 0.10  # rad; never fire a pulse in a curve
_BLIP_MAX_KAPPA = 0.002      # 1/m; also block pulses when path angle is inactive (alpha=0)

# [DP_CURVE_LEAD_20261220] curve deviation-budget ramp. Base stays the stock 0.002;
# confirmed bends open it by _CURV_ERR_RAMP (up to 0.005 at |k| >= K0+KSPAN,
# matching the reference branch's FordAngleDeviationClip default).
# [LANE_CENTER_TUNE_20261221] K0 0.002->0.0015, KSPAN 0.004->0.003, RAMP 0.003->0.004:
# closed-loop sweep over all 59 cached segments (107k frames) picked K0=0.0015 /
# KSPAN=0.003 / RAMP=0.004: the ramp opens a little earlier so lane-centre trim
# corrections in the 0.0015-0.0045 1/m range are not clipped (dev 4.3%->1.6%),
# while the max budget 0.002+0.004-0.0004 = 0.0056 stays inside the panda shadow
# curvature band (+/-0.008) whenever the angle flag is set.
_CURV_ERR_RAMP = 0.006
# [LANE_CENTER_TUNE_20261222] K0 back to 0.001: the budget ramp opens from |k|=0.001
# (the lane-centre trim's main 0.001-0.004 band), matching the 12-21 G1 preset that
# scored dev 1% on ticks_new / 5% on ticks2.
_CURV_ERR_K0 = 0.001
_CURV_ERR_KSPAN = 0.003
# [FORD_PANDA_BUDGET_20261221] Safety margin (1/m) kept inside the panda curvature-error
# band.  openpilot's current_curvature (-yawRate/vEgoRaw) and the panda's CAN-derived meas
# (Yaw_Data_FD1 / speed) differ by a few 1e-4 due to timing/speed-sample rounding; clipping
# right at +/-0.002 let the panda drop ~10-25% of LMC frames on routes 0b-22/0b-23/0c-2.
_CURV_ERR_MARGIN = 0.0004
# [FORD_LCT_LIMIT_20261222] Below panda's curvature_error_min_speed (10 m/s) neither
# the measured-curvature error band nor the shadow-curvature check applies, so slow
# tight bends can use a larger deviation budget.  Full below 8 m/s, fades to zero by 10.
_CURV_ERR_LOWSPEED_BOOST = 0.004
_CURV_ERR_LOWSPEED_V_LOW = 8.0
_CURV_ERR_LOWSPEED_V_HIGH = 10.0
# panda enforces |desired - meas| <= max_curvature_error (0.002) above 10 m/s unless the
# angle-mode flag is set in Lane_Assist_Data1.  The ramped budget may only be used while
# angle mode is actually engaged (panda then skips the error band and checks shadow
# curvature +/-0.008); otherwise the extra budget just gets the frame rejected.
def _budget(ce: float) -> float:
  return max(ce - _CURV_ERR_MARGIN, 0.0005)
# Low-speed straight-branch trim cap boost while a bend is confirmed.
_STRAIGHT_BOOST_CLIP = 0.004
# Shared bend gate (g_boost) level that opens the in-curve Angle-mode gate even
# when lat_accel is below dp_ford_angle_enter (slow tight bends).
_CURVE_MODEL_GBOOST = 0.5


def _curvature_error(kappa: float, v: float, current_curvature=None, allow_ramp: bool = True) -> float:
  """Deviation budget around the measured curvature (1/m).

  Straight line keeps the stock 0.002 1/m; a confirmed bend opens up by
  _CURV_ERR_RAMP (0.003 default) so the lane-centre trim is not clipped by the
  plan's own lead/lag.  [FORD_PANDA_BUDGET_20261221] The ramp is only legal while
  the angle-mode flag is set: outside angle mode the panda rejects any LMC frame
  whose curvature leaves meas +/- 0.002 (above 10 m/s), so a ramped budget there
  simply drops the frame.
  """
  base = float(CarControllerParams.CURVATURE_ERROR)
  if not allow_ramp:
    return base
  k = abs(float(kappa))
  if current_curvature is not None:
    k = max(k, abs(float(current_curvature)))
  ramp = float(np.clip((k - _CURV_ERR_K0) / _CURV_ERR_KSPAN, 0.0, 1.0))
  ce = base + _CURV_ERR_RAMP * ramp
  # [FORD_LCT_LIMIT_20261222] low-speed bend budget boost (panda shadow check is
  # only active above 10 m/s); fade to zero by 10 m/s.
  if v < _CURV_ERR_LOWSPEED_V_HIGH:
    low_gate = float(np.clip((_CURV_ERR_LOWSPEED_V_HIGH - v) /
                             (_CURV_ERR_LOWSPEED_V_HIGH - _CURV_ERR_LOWSPEED_V_LOW), 0.0, 1.0))
    ce += _CURV_ERR_LOWSPEED_BOOST * ramp * ramp * low_gate
  return ce

_HUMAN_TURN_ANGLE_DEG = 45.0
_HUMAN_TURN_HOLD_S = 1.5
_HUMAN_TURN_HOLD_PRETURNED_S = 3.0

class HumanTurnDetector:

  def __init__(self):
    self.hold_timer_s = 0.0
    self.active = False
    self._active_last = False
    self._pressed_last = False
    self._press_started_preturned = False

  def update(self, enabled: bool, steering_pressed: bool, steering_angle_deg: float) -> bool:
    self._active_last = self.active
    if steering_pressed and not self._pressed_last:
      self._press_started_preturned = abs(steering_angle_deg) > _HUMAN_TURN_ANGLE_DEG
    self._pressed_last = steering_pressed
    if not enabled:
      self.hold_timer_s = 0.0
    elif steering_pressed and abs(steering_angle_deg) > _HUMAN_TURN_ANGLE_DEG:
      self.hold_timer_s += DT_CTRL * CarControllerParams.STEER_STEP
    else:
      self.hold_timer_s = 0.0
    hold_req = _HUMAN_TURN_HOLD_PRETURNED_S if self._press_started_preturned else _HUMAN_TURN_HOLD_S
    self.active = self.hold_timer_s >= hold_req
    return self.active

  @property
  def just_released(self) -> bool:
    return self._active_last and not self.active

  def reset(self) -> None:
    self.hold_timer_s = 0.0
    self.active = False
    self._active_last = False
    self._pressed_last = False
    self._press_started_preturned = False

# BluePilot params are registered in openpilot/common/params_keys.h and managed
# from bluepilot/params/params.json; values live in /data/params/d (Params()).
_bp_params = None


def _get_bp_params():
  global _bp_params
  if _bp_params is None:
    from openpilot.common.params import Params
    _bp_params = Params()
  return _bp_params


def _read_param(name, default, cast=float):
  try:
    value = _get_bp_params().get(name)
    if value is None:
      return default
    return cast(value)
  except Exception:
    return default

def _enum_ordinal(value) -> int | None:
  """Read pycapnp's ordinal; also accept integer-backed test/replay enums."""
  raw = getattr(value, "raw", value)
  return int(raw) if isinstance(raw, (int, np.integer)) and not isinstance(raw, (bool, np.bool_)) else None


class FordPathAngleGate:

  _PA_SPEEDS = (9., 10., 15., 25.)
  _PA_RATES = (0.055, 0.055, 0.0425, 0.009)
  _PA_MAX = 0.44
  _PSCM_SAT_UNWIND_RATE = 0.02  # bp-7.1: rad/call (0.40 rad/s @ 20 Hz)
  _JERK = 3.6
  _FREQ = 20.0
  _MARGIN = 0.85
  _PA_MARGIN = 0.95
  # [FORD_DUAL_GAIN_20261216] BluePilot bp-7.1 curvature-dependent path-angle gain:
  # low curvature (straight-line) -> high curvature (bend), interpolated in |kappa|
  # over 0.0007..0.0010. gain_low == gain_high == gain and damp_low == 1.0
  # reproduces the old single-gain behaviour exactly.
  _GAIN_CURV_BP = (0.0007, 0.0010)
  _GAIN_V_BP = (13.5, 26.82)

  def __init__(self):
    self.mode = 0
    self.gain = 1.05
    self.gain_low = 1.05
    self.gain_high = 1.05
    self.damp_low = 1.00
    self.enter = 0.55
    self.exit = 0.35
    self.in_curve = False
    self.alpha = 0.0
    self.c1 = 0.0
    self.c2 = 0.0
    self._k_last = 0.0
    self._n = 0

    self.blend = 0.20
    self.vlt_extra_max = 0.05
    self.lc_factor = 1.00
    self.damp = 1.00
    self.humanturn_enable = True
    self.unwind_rate = 0.55
    self.min_v = 8.0

    # LaneCenterTrim (angle-mode lane centering, BluePilot bp-7.0)
    self.bend = BendState()
    self.inset = InsetTrim()
    self.lane_center_trim = LaneCenterTrim(self.bend)
    self.enable_lane_positioning = False
    self.lane_center_offset = 0.0
    self.lane_center_strength = 0.0
    self.lct_straight = True
    # [DP_CURVE_LEAD_20261220] pre-blendful model curvature published in
    # modelDataV2SP.modelCurvature; keeps BendState from reading the lane-centre
    # nudge as road curvature.
    self.model_curvature_sp = None
    self.blend_mod = 1.0
    # [DP_LCT_BLENDFUL_ONCE_20261220] modeld_v2 already adds blendful to
    # modelV2.action.desiredCurvature on this device, so LaneCenterTrim must not
    # add the same delta again.  Set dp_lct_blendful_modeld=0 only if modeld is
    # changed to stop injecting it.
    self.blendful_from_modeld = True
    self.lane_center_trim.blendful_from_modeld = True
    # [DP_CURVE_LEAD_20261220] PSCM stall / press-release blip state
    self.stall_blip_enable = True
    self.press_blip_enable = True
    # [FORD_ANGLE_FLAG_20261221] keep the panda angle-mode flag set on straights
    # too (see reload()); 0 keeps the original straight-line flag behaviour.
    self.angle_flag_straight = False
    self.stall_blip_hold_s = 0.0
    self.stall_blip_frames_left = 0
    self.stall_blip_cooldown_s = 0.0
    self.stall_blip_count = 0
    self.stall_blip_active = False
    # [FORD_SAFETY_PATH_ANGLE_20261220] Lane_Assist_Data1 shadow bits:
    # angle_mode_engaged tells the panda to accept path_angle as a steering actuator
    # (bounded by ROC + shadow curvature vs measured curvature), and shadow_curvature
    # carries the total commanded curvature so the panda can bound it against the yaw
    # measurement.  Set at the end of every update() branch.
    self.angle_mode_engaged = False
    self.shadow_curvature = 0.0
    self.press_timer_s = 0.0
    self.press_max_angle = 0.0
    self.press_blip_pending = False

    self.model = None
    self.lateral_delay = 0.12
    self.lane_change = True
    self.lc_direction = 0
    # [FORD_LCT_BLENDFUL_20261210] sunnypilot's published lane-centre correction
    # (modelDataV2SP). None means "not available this tick"; see reload() for the
    # mode switch that decides which estimator wins.
    self.blendful = None
    self.lct_blendful_mode = 2

    self._k_plan_last = 0.0
    self.vlt = 0.0
    self.kappa_pred = 0.0
    self.kappa_blend = 0.0
    self.kappa = 0.0  # effective curvature target (post single-budget clip), for telemetry/replay
    self.blend_eff = 0.0
    self.dbc_sat = False
    self._unwind_latch = False
    self.dev_limited = False
    self.trim_limited = False
    self.angle_rate_limited = False
    self.curv_err_ramp = _CURV_ERR_RAMP
    self._last_gain = 1.0
    self.human_turn = HumanTurnDetector()
    self.human_turn_active = False

  def reload(self):
    self.mode = int(_read_param("FordAngleMode", 0, int))
    self.gain = float(np.clip(_read_param("FordAngleBaseGain", 0.95, float), 0.5, 2.0))
    # [FORD_DUAL_GAIN_20261216] Both default to the existing single gain, so absent
    # param files leave the behaviour unchanged.
    self.gain_low = float(np.clip(_read_param("FordLowSpeedFactor_ang", self.gain, float), 0.5, 2.5))
    self.gain_high = float(np.clip(_read_param("FordHighSpeedFactor_ang", self.gain, float), 0.5, 2.5))
    # [LANE_CENTER_TUNE_20261222] 12-08 high-threshold gate (enter 0.90 / exit 0.65 /
    # blend 0.65): keeps Angle mode from chattering in gentle bends and restores the
    # VLT pre-steer blend that the 12-21 late build cut to 0.10.
    self.enter = float(np.clip(_read_param("FordAngleGateEnter", 0.90, float), 0.30, 3.0))
    lo = float(np.clip(_read_param("FordAngleGateExit", 0.65, float), 0.10, 2.90))
    self.exit = min(lo, self.enter - 0.05)
    self.blend = float(np.clip(_read_param("FordPathAngleBlendRatio", 0.10, float), 0.0, 1.0))
    self.vlt_extra_max = float(np.clip(_read_param("FordVLTExtraMax", _VLT_T_EXTRA_MAX, float), 0.0, 0.20))
    self.lc_factor = float(np.clip(_read_param("lane_change_factor_high_ang", 1.00, float), 0.85, 1.50))
    self.damp = float(np.clip(_read_param("FordHighSpeedDampening_ang", 0.85, float), 0.50, 1.25))
    # [FORD_DUAL_GAIN_20261216] BluePilot FordHighSpeedDampening_ang equivalent: damps
    # only the low-curvature gain above 13.5 m/s (highway straight-line stability),
    # leaving bend authority untouched. 1.0 disables it.
    self.damp_low = float(np.clip(_read_param("FordAngleDampLow", 1.00, float), 0.50, 1.25))
    self.humanturn_enable = bool(int(_read_param("FordAngleHumanTurn", 1, int)))
    self.unwind_rate = float(np.clip(_read_param("FordAngleUnwindRate", 0.55, float), 0.10, 1.00))
    self.min_v = float(np.clip(_read_param("FordAngleMinSpeed", 8.0, float), 0.0, 20.0))
    self.enable_lane_positioning = bool(int(_read_param("FordLCTEnable", 0, int)))
    self.lane_center_offset = float(np.clip(_read_param("FordLCTOffset", 0.0, float), -0.5, 0.5))
    # cur12 conservative: StarPilot-style authority ceiling 0.30
    self.lane_center_strength = float(np.clip(_read_param("FordLCTStrength", 0.30, float), 0.0, 0.30))
    self.lane_center_trim.full_mode = bool(int(_read_param("FordLatTuningEnableLanefullMode", 1, int)))
    self.lct_straight = bool(int(_read_param("FordLCTStraight", 1, int)))
    # [FORD_ANGLE_FLAG_20261221] In straight-line curvature mode the panda applies
    # the +/-0.002 deviation band unless the angle-mode flag is set; with the flag
    # set it checks the total curvature through shadow_curvature (+/-0.008) and
    # still enforces the ISO lateral-accel/jerk/max-curvature limits.  That lets
    # the lane-centre trim deliver 2-4e-3 1/m corrections instead of being clipped
    # to 0.0018 (or, before the budget fix, having whole LMC frames dropped).
    self.angle_flag_straight = bool(int(_read_param("FordAngleFlagStraight", 0, int)))
    # Inward-cut trim, open-loop share. Closed-loop (near-field) takes priority and
    # fades this out by CLOSED_LOOP_YIELD, so the two can be enabled together.
    self.inset.bias = float(np.clip(_read_param("FordLCTCurveBias", 0.0, float), 0.0, 0.30))
    # [FORD_LCT_NEAR_20261208] authority of the x=0 (near-field) position term inside
    # LaneCenterTrim. 0 keeps the old far-lookahead-only behaviour, 0.5 lets the closed
    # loop see a steady in-bend offset that the far term is blind to.
    self.lane_center_trim.near_gain = float(np.clip(_read_param("FordLCTNear", 0.0, float), 0.0, 1.5))
    # [FORD_LCT_NEAR_BASE_20261221] near-field (x=0) authority kept on straights where
    # g_inset is 0.  At 60-90 km/h the far-lookahead term alone asks only ~0.5*need
    # (pos_gain/L^2 with L=25 m), so a steady 0.18 m offset could not be closed.
    # Closed-loop sweep: 0.15 closes the straight-line bias without the 0.3 weave.
    self.lane_center_trim.near_base = float(np.clip(_read_param("FordLCTNearBase", 0.3, float), 0.0, 1.0))
    # [FORD_LCT_TRUSTFLOOR_20261219] authority floor on valid lane-line frames; 0 keeps
    # the old trust-only behaviour. See lane_center_trim.py update().
    self.lane_center_trim.trust_floor = float(np.clip(_read_param("FordLCTTrustFloor", 0.0, float), 0.0, 1.0))
    # [FORD_LAT_INTEGRATION_20261210] seconds-based trim response. These were per-tick
    # constants (0.4 s tau / 0.004 1/m/s roc) evaluated with a 0.01 s tick while the
    # real tick is 0.05 s, so both were 5x slower than intended and the trim could not
    # build up inside a bend. Declaring them in seconds makes the tuning honest.
    self.lane_center_trim.tau_s = float(np.clip(_read_param("FordLCTTau", 1.2, float), 0.04, 2.0))
    # [LANE_CENTER_TUNE_20261222] 0.003 1/m/s: the 12-21 late build's 0.0004 (0.00076/s
    # in a bend after curve_roc_scale) needed ~5 s to build a 0.004 correction, which is
    # exactly the lag seen in 00000010_4 (car 0.3-0.4 m right through the bend).
    self.lane_center_trim.roc_per_s = float(np.clip(_read_param("FordLCTRoc", 0.003, float), 0.0002, 0.050))
    # [FORD_LCT_DAMP_20261210] The position law alone (kappa = 2e/L^2) is undamped on
    # a double integrator and rang at 1.0-1.5 Hz on route 000001a2.  lead is the
    # damping time: with the loop e'' + Kp*lead*e' + Kp*e = 0, lead = 2/sqrt(Kp) is
    # critical.  pos_gain scales how hard the trim pulls; 1.0 with lead 2.0 is
    # critically damped and settles a 30 cm offset in ~4.5 s with no overshoot.
    self.lane_center_trim.damping_t_s = float(np.clip(_read_param("FordLCTLead", 0.6, float), 0.0, 4.0))
    self.lane_center_trim.pos_gain = float(np.clip(_read_param("FordLCTPosGain", 1.0, float), 0.2, 2.0))
    # Total lateral-acceleration budget for plan + trim. Below this the trim has room
    # to work; when the planner already sits at the cap the trim is muted (by design,
    # to stay under the ISO comfort limit) -- raise it only if bend centring goes dead
    # at high speed on tight bends.
    self.lane_center_trim.latacc_cap = float(np.clip(_read_param("FordLCTLatAccCap", 2.8, float), 2.0, 4.0))
    # [FORD_LCT_BLENDFUL_20261210] sunnypilot's published lane-centre correction
    # (modelDataV2SP).  blendful is built in the modeld process from the raw model
    # tensors (lane-width learning, per-line quality, going-around, its own
    # jerk-limited release), so card cannot rebuild it; it can only subscribe.
    #
    #   dp_lct_blendful = 0  off
    #                    = 1  prefer blendful, local estimator as fallback
    #                    = 2  prefer the local estimator, blendful only fills the
    #                         frames it cannot use                    (default)
    #
    # 2 is the default because blendful asks for only ~0.27 of what the local law
    # asks for (965 clean frames of route 000001a2), so preferring it would make
    # centring ~4x softer.  As a gap-filler it changes nothing on a normal frame
    # and adds authority on the ~3.7% of frames where the lane lines are unusable.
    self.lct_blendful_mode = int(np.clip(_read_param("FordLCTBlendful", 2, int), 0, 2))
    self.lane_center_trim.blendful_mode = self.lct_blendful_mode
    self.lane_center_trim.blendful_min_trust = float(np.clip(
      _read_param("FordLCTBlendfulMinTrust", 0.25, float), 0.0, 1.0))
    # 1.0 is the only robust value: the sweep over attenuation 0.15-1.0 x speed
    # 9.3-25 m/s diverges above it, so the clip stops at 1.0 on purpose.
    self.lane_center_trim.blendful_gain = float(np.clip(
      _read_param("FordLCTBlendfulGain", 1.0, float), 0.5, 1.0))
    self.blendful_from_modeld = bool(int(_read_param("FordLCTBlendfulModeld", 1, int)))
    self.lane_center_trim.blendful_from_modeld = self.blendful_from_modeld
    # [DP_CURVE_LEAD_20261220] branch VLT blend modulation and PSCM blips
    self.blend_mod = float(np.clip(_read_param("FordAngleBlendMod", 1.0, float), 0.0, 1.0))
    self.stall_blip_enable = bool(int(_read_param("FordAngleStallBlip", 1, int)))
    # [FORD_20261220] press-release blips off by default: replay over 4 routes showed
    # they only add straight-line perturbations (0 blips beats 138-1788 blips on every
    # lane-error metric); the reactive stall blip stays as the backstop.
    self.press_blip_enable = bool(int(_read_param("FordAnglePressBlip", 0, int)))
    # [FORD_20261220] sweep-selected curve/lane-centre tunables (all param-overridable)
    global _CURV_ERR_RAMP, _STRAIGHT_BOOST_CLIP, _BLIP_MAX_KAPPA
    _CURV_ERR_RAMP = float(np.clip(_read_param("FordAngleCurvErrRamp", 0.006, float), 0.0, 0.006))
    self.curv_err_ramp = _CURV_ERR_RAMP
    _STRAIGHT_BOOST_CLIP = float(np.clip(_read_param("FordLCTStraightBoost", 0.004, float), 0.0, 0.008))
    # [CUR11_BP71] Reuse FordLCTStraightBoost (default 0.004 == bp-7.1
    # _MAX_RAW_CORRECTION) as the lane-trim raw ceiling so it stays param-tunable.
    self.lane_center_trim.max_raw = float(np.clip(
      _read_param("FordLCTStraightBoost", 0.004, float), 0.001, 0.02))
    _BLIP_MAX_KAPPA = float(np.clip(_read_param("FordAngleBlipMaxKappa", 0.002, float), 0.0, 0.02))
    # [LANE_CENTER_TUNE_20261222] in-bend tau 0.5x / ROC 3x (12-21 G1 used 0.6x / 2x):
    # faster bend build-up, straight-line response unchanged.
    self.lane_center_trim.curve_tau_scale = float(np.clip(
      _read_param("FordLCTCurveTauScale", 0.5, float), 0.2, 1.0))
    self.lane_center_trim.curve_roc_scale = float(np.clip(
      _read_param("FordLCTCurveRocScale", 3.0, float), 1.0, 6.0))

  def set_context(self, model, lateral_delay, blendful=None, model_curvature=None):
    self.model = model
    self.model_curvature_sp = model_curvature
    # (delta_curvature, trust) from modelDataV2SP, or None.  When modeld already
    # injected blendful into desiredCurvature, do not let LaneCenterTrim add it
    # a second time (see blendful_from_modeld).
    self.blendful = blendful if (self.lct_blendful_mode > 0 and not self.blendful_from_modeld) else None
    if lateral_delay is not None:
      try:
        delay = float(lateral_delay)
        if math.isfinite(delay):
          self.lateral_delay = delay
      except (TypeError, ValueError, OverflowError):
        pass
    # Only an explicit off state allows closed-loop lane centering. Unknown
    # states suppress LCT but never imply a direction for lane-change shaping.
    self.lane_change = True
    self.lc_direction = 0
    if model is not None:
      try:
        lcs = _enum_ordinal(model.meta.laneChangeState)
        self.lane_change = lcs != 0
        if lcs in (1, 2, 3):
          direction = _enum_ordinal(model.meta.laneChangeDirection)
          self.lc_direction = direction if direction in (1, 2) else 0
      except (AttributeError, TypeError, ValueError, OverflowError):
        pass

  def _pa_step(self, v):
    return float(np.interp(max(v, 1.0), self._PA_SPEEDS, self._PA_RATES)) * self._PA_MARGIN

  def _curv_step(self, v):
    return max(self._JERK / (max(v, 1.0) ** 2) / self._FREQ * self._MARGIN, 1e-6)

  def _angle_gain(self, kappa, v):
    """BluePilot bp-7.1 angle-mode gain table.

    low curvature:  interp(v, [13.5, 26.82], [1.0, base_gain * damp])
    high curvature: interp(v, [13.5, 26.82], [1.30 * low_speed_factor,
                                              base_gain * high_speed_factor])
    curvature_factor: interp(|kappa|, [0.0007, 0.0010], [low, high])
    """
    low = float(np.interp(v, self._GAIN_V_BP, (1.0, self.gain * self.damp)))
    high = float(np.interp(v, self._GAIN_V_BP, (1.30 * self.gain_low, self.gain * self.gain_high)))
    if abs(low - high) <= 1e-9:
      return float(low)
    return float(np.interp(abs(kappa), self._GAIN_CURV_BP, (low, high)))

  def _step_alpha(self, target, kappa, v):
    # [FORD_ALPHA_20261220] alpha is a blend weight, not an actuator output.
    # Tying its slew to the path-angle/curvature rate budgets made alpha crawl
    # in fast bends (several seconds to reach 1), so Angle mode never took over.
    # c1/c2 are still rate-limited by _move() below, so the output stays smooth.
    tau = _ALPHA_TAU_UP_S if target > self.alpha else _ALPHA_TAU_DOWN_S
    step = 1.0 - math.exp(-_LAT_DT / tau)
    self.alpha = float(np.clip(target, self.alpha - step, self.alpha + step))
    return self.alpha

  @staticmethod
  def _move(cur, target, step):
    return float(np.clip(target, cur - step, cur + step))

  def _maybe_log(self, v, kappa_passthrough, lat_accel):
    # mode=1 diagnostic hook. update() calls this whenever dp_ford_angle_mode=1,
    # but the method was never defined, so mode=1 raised AttributeError on every
    # 20 Hz tick and lateral control produced no output. Keep it as a cheap
    # in-memory record (no disk I/O) so the call site stays valid and the values
    # remain inspectable for tuning.
    self._dbg = (float(v), float(kappa_passthrough), float(lat_accel))

  def _shape_kappa(self, kappa_plan: float, v: float, current_curvature):
    self.kappa_blend = kappa_plan
    self.blend_eff = 0.0
    self.dev_limited = False
    # dbc_sat 保留原语义(仅当前帧饱和)供 blend 退出判定使用，避免长锁存
    # 把 blend 全程压到 0.25 倍。回转限速另用滞回锁存 _unwind_latch。
    self.dbc_sat = abs(self.c1) >= self._PA_MAX * 0.90
    # 滞回锁存：进入用高阈值(饱和)，退出用低阈值(回正接近完成)。
    # 原实现每帧重算，一旦把 c1 压到阈值以下限速立即失效，unwind_rate
    # 实际只覆盖窄带，余下全程按 pa_step 全速回正(两段式甩盘)。
    if self.dbc_sat:
      self._unwind_latch = True
    elif abs(self.c1) <= self._PA_MAX * 0.05:
      self._unwind_latch = False

    if self.mode <= 0:
      self.vlt = 0.0
      self.kappa_pred = 0.0
      self._k_plan_last = kappa_plan
      return kappa_plan

    k = kappa_plan
    b = float(np.clip(self.blend, 0.0, 1.0))
    rates = None
    if _BP_MODEL_AVAILABLE and self.model is not None and v > 9:
      try:
        values = np.asarray(self.model.orientationRate.z, dtype=float)
        if values.shape == (len(ModelConstants.T_IDXS),) and np.isfinite(values).all():
          rates = values
      except (AttributeError, TypeError, ValueError):
        pass

    if rates is not None:
      curvs = rates / max(0.01, v)
      t_base = float(np.clip(self.lateral_delay, 0.1, 0.15)) + _DT_MDL
      k_at_base = abs(float(np.interp(t_base, ModelConstants.T_IDXS, curvs)))
      entering = k_at_base > abs(kappa_plan)
      # [BP71_ANGLE] VLT direction-aware taper: full extra lookahead on curve
      # entry, taper by desired-curvature magnitude on exit/apex.
      if entering:
        kappa_factor = 1.0
      else:
        kappa_factor = float(np.interp(abs(kappa_plan), (0.005, 0.020), (1.0, 0.0)))
      sfac = float(np.interp(v, (_VLT_V_LOW_MS, _VLT_V_HIGH_MS), (1.0, 0.0)))
      self.vlt = t_base + self.vlt_extra_max * sfac * kappa_factor
      pred = float(np.interp(self.vlt, ModelConstants.T_IDXS, curvs))
      self.kappa_pred = pred
      # [BP71_ANGLE] Exit-biased blend: drop model prediction weight to 25%
      # when the planner is actively unwinding or path_angle is near DBC limit.
      falling = abs(kappa_plan) < abs(self._k_plan_last) - _EXIT_FALLING_DK
      on_exit = (not entering) and (self.dbc_sat or falling)
      b_blend = b * _EXIT_BLEND_SCALE if on_exit else b
      # [BP71_ANGLE] Symmetric blend (bp-7.1): pred*b + desired*(1-b).
      k = pred * b_blend + kappa_plan * (1.0 - b_blend)
      self.blend_eff = b_blend
    else:
      self.vlt = 0.0
      self.kappa_pred = 0.0

    if self.lane_change and ((self.lc_direction == 1 and k < 0) or (self.lc_direction == 2 and k > 0)):
      k *= self.lc_factor

    # [BP71_ANGLE] Damping is part of the bp-7.1 gain table (_angle_gain),
    # not a separate curvature scaling applied to both low/high curvature.
    self._k_plan_last = kappa_plan
    self.kappa_blend = k
    return k

  def _reset_blip_state(self) -> None:
    self.stall_blip_hold_s = 0.0
    self.stall_blip_frames_left = 0
    self.stall_blip_cooldown_s = 0.0
    self.stall_blip_count = 0
    self.stall_blip_active = False
    self.press_timer_s = 0.0
    self.press_max_angle = 0.0
    self.press_blip_pending = False

  def _update_stall_detector(self, steering_pressed: bool, current_curvature, k_path: float, v: float) -> None:
    """Reactive PSCM stall detector (backstop for the press-release blip).

    Fires when the planner demand (k_path) leads measured curvature by more
    than twice the deviation budget while the deviation clip was actually
    binding for _STALL_HOLD_S accumulated seconds, hands-free and straight-ish.
    Mirrors lateral_angle_ext.py's stall detector; the pulse itself is applied
    at the top of update() on the next tick.
    """
    self.stall_blip_cooldown_s = max(0.0, self.stall_blip_cooldown_s - _LAT_DT)
    if not self.stall_blip_enable or self.mode < 2 or current_curvature is None:
      self.stall_blip_hold_s = 0.0
      return
    gap = float(k_path) - float(current_curvature)
    gap_min = 2.0 * _curvature_error(k_path, v, current_curvature)
    stalled = (not steering_pressed and not self.lane_change and v > 9.0
               and abs(gap) > gap_min and abs(k_path) > abs(current_curvature))
    if stalled:
      if self.dev_limited and self.stall_blip_cooldown_s <= 0.0:
        self.stall_blip_hold_s += _LAT_DT
      if (self.stall_blip_hold_s >= _STALL_HOLD_S and self.stall_blip_count < _STALL_MAX_BLIPS
          and abs(self.c1) < _BLIP_MAX_PATH_ANGLE and abs(k_path) < _BLIP_MAX_KAPPA):
        self.stall_blip_frames_left = _STALL_BLIP_FRAMES
        self.stall_blip_hold_s = 0.0
        self.stall_blip_count += 1
    else:
      self.stall_blip_hold_s = 0.0
      if steering_pressed or abs(gap) < 0.5 * gap_min:
        self.stall_blip_count = 0

  def _dev_budget(self, kappa, v, current_curvature):
    """bp-7.1 uses a strict +/-CURVATURE_ERROR band; device keeps the ramped
    budget when FordAngleCurvErrRamp > 0 (0 switches to strict bp-7.1)."""
    if self.curv_err_ramp <= 1e-6:
      return float(CarControllerParams.CURVATURE_ERROR)
    return _budget(_curvature_error(kappa, v, current_curvature, allow_ramp=True))

  def update(self, lat_active: bool, kappa: float, v_ego: float,
             steering_pressed: bool = False, steering_angle_deg: float = 0.0,
             current_curvature=None):
    self._n += 1
    if (self._n % 40) == 0:
      self.reload()

    k_plan = float(kappa)
    v = max(float(v_ego), 1.0)

    # One bend estimate per tick, shared by the VLT taper, the inward-cut trim and
    # LaneCenterTrim. Each stage used to recompute its own from a different lookahead
    # with a different threshold, so tuning one silently moved the others.
    # [DP_CURVE_LEAD_20261220] Prefer the pre-blendful model curvature published
    # in modelDataV2SP.modelCurvature so lane-centre nudges inside the action
    # curvature do not open the bend gates on straights.
    k_model = BendState.model_curvature(self.model, v, action_curvature=self.model_curvature_sp)
    self.bend.update(k_plan, k_model, v, _LAT_DT)

    if self.humanturn_enable and self.mode >= 2:
      self.human_turn_active = self.human_turn.update(
        bool(lat_active), bool(steering_pressed), float(steering_angle_deg))
    else:
      self.human_turn.reset()
      self.human_turn_active = False

    if not lat_active:
      self.lane_center_trim.reset()
      self.inset.reset()
      self.bend.reset()
      self.in_curve = False
      self.alpha = 0.0
      self.c1 = 0.0
      self.c2 = 0.0 if self.mode >= 3 else k_plan
      self.kappa = 0.0
      self._k_last = k_plan
      self._k_plan_last = k_plan
      self.human_turn.reset()
      self.human_turn_active = False
      self.angle_rate_limited = False
      self.dev_limited = False
      self.trim_limited = False
      self._unwind_latch = False
      if self.mode >= 3:
        self.angle_mode_engaged = True
        self.shadow_curvature = float(current_curvature) if current_curvature is not None else 0.0
      else:
        self.angle_mode_engaged = False
        self.shadow_curvature = 0.0
      self._reset_blip_state()
      return 0.0, (0.0 if self.mode >= 3 else k_plan)

    if self.human_turn_active:
      self.lane_center_trim.reset()
      self.inset.reset()
      self.in_curve = False
      self.alpha = 0.0
      self.c1 = 0.0
      self.c2 = 0.0
      self.kappa = 0.0
      self._k_last = k_plan
      self._k_plan_last = k_plan
      self.angle_rate_limited = False
      self.dev_limited = False
      self.trim_limited = False
      self._unwind_latch = False
      if self.mode >= 3:
        self.angle_mode_engaged = True
        self.shadow_curvature = float(current_curvature) if current_curvature is not None else 0.0
      else:
        self.angle_mode_engaged = False
        self.shadow_curvature = 0.0
      self._reset_blip_state()
      return 0.0, 0.0

    # [DP_CURVE_LEAD_20261220] Proactive press-release blip: the falling edge
    # of a sustained driver press that actually moved the wheel arms a mode-0
    # pulse; the pulse fires only once the car is straight.  steeringPressed
    # toggles on light hands without moving the wheel (median |steer| ~3 deg on
    # route 0000000b), so an immediate pulse on every release fired hundreds of
    # times per drive and cut lateral output for 300 ms mid-bend.
    if self.press_blip_enable and self.mode >= 2:
      if steering_pressed:
        self.press_timer_s += _LAT_DT
        self.press_max_angle = max(self.press_max_angle, abs(float(steering_angle_deg)))
        self.press_blip_pending = False
      else:
        if (self.press_timer_s >= _PRESS_BLIP_MIN_S
            and self.press_max_angle >= _PRESS_BLIP_MIN_ANGLE_DEG):
          self.press_blip_pending = True
        self.press_timer_s = 0.0
        self.press_max_angle = 0.0
      if (self.press_blip_pending and self.stall_blip_cooldown_s <= 0.0
          and self.stall_blip_frames_left <= 0 and abs(self.c1) < _BLIP_MAX_PATH_ANGLE
          and abs(k_plan) < _BLIP_MAX_KAPPA):
        self.stall_blip_frames_left = _STALL_BLIP_FRAMES
        self.press_blip_pending = False
    else:
      self.press_timer_s = 0.0
      self.press_max_angle = 0.0
      self.press_blip_pending = False

    # Mode-0 pulse in progress: hold lateral inactive and reset the lateral
    # state so path_angle ramps back in from zero through the soft ROC.
    if self.stall_blip_frames_left > 0:
      self.stall_blip_frames_left -= 1
      self.stall_blip_active = True
      self.lane_center_trim.reset()
      self.inset.reset()
      self.in_curve = False
      self.alpha = 0.0
      self.c1 = 0.0
      self.c2 = 0.0
      self.kappa = 0.0
      self._k_last = k_plan
      self._k_plan_last = k_plan
      self.angle_rate_limited = False
      self.dev_limited = False
      self.trim_limited = False
      self._unwind_latch = False
      if self.mode >= 3:
        self.angle_mode_engaged = True
        self.shadow_curvature = float(current_curvature) if current_curvature is not None else 0.0
      else:
        self.angle_mode_engaged = False
        self.shadow_curvature = 0.0
      if self.stall_blip_frames_left <= 0:
        self.stall_blip_cooldown_s = _STALL_COOLDOWN_S
      return 0.0, 0.0
    self.stall_blip_active = False

    if self.mode >= 3:
      # [CUR11_BP71] Pure BluePilot bp-7.1 angle mode: c2=c3=0, path_angle is
      # the sole steering command.  Gate returns +kappa*v*gain (bp-7.1 sign);
      # CarController sends -path_angle_cmd, matching bp-7.1 step_lateral.
      self.alpha = 1.0
      self.in_curve = False
      k_path = self._shape_kappa(k_plan, v, current_curvature)
      k_trim = self.lane_center_trim.update(
        k_path, self.model, v, self.enable_lane_positioning,
        self.lane_center_offset, self.lane_center_strength,
        bool(lat_active), bool(self.lane_change), _LAT_DT, blendful=None)
      trim_delta = k_trim - k_path
      kappa_raw = k_trim
      self.dev_limited = False
      self.trim_limited = False
      if v > 9.0 and current_curvature is not None:
        ce = self._dev_budget(kappa_raw, v, current_curvature)
        kappa = float(np.clip(kappa_raw, current_curvature - ce, current_curvature + ce))
        self.dev_limited = bool(abs(kappa - kappa_raw) > 1e-9)
        self.trim_limited = bool(self.dev_limited and abs(trim_delta) > 1e-9)
      else:
        kappa = kappa_raw
      self.kappa = kappa
      self.in_curve = bool(abs(kappa) >= 0.0007)
      g = self._angle_gain(kappa, v)
      self._last_gain = g
      path_angle = kappa * v * g
      # PSCM hard-saturation clamp (bp-7.1): block growth and cap unwind.
      if self.dbc_sat:
        last = self.c1
        lm = abs(last); cm = abs(path_angle)
        if cm > lm:
          path_angle = last
        elif lm - cm > _PSCM_SAT_UNWIND_RATE:
          mm = lm - _PSCM_SAT_UNWIND_RATE
          path_angle = mm if last >= 0 else -mm
      path_angle = float(np.clip(path_angle, -self._PA_MAX, self._PA_MAX))
      soft = self._pa_step(v)
      pre_roc = path_angle
      path_angle = float(np.clip(path_angle, self.c1 - soft, self.c1 + soft))
      self.angle_rate_limited = bool(abs(path_angle - pre_roc) > 1e-9)
      self.c1 = path_angle
      self.c2 = 0.0
      self._k_last = kappa
      self._k_plan_last = k_plan
      self._update_stall_detector(bool(steering_pressed), current_curvature, k_path, v)
      self.angle_mode_engaged = True
      self.shadow_curvature = float(self.kappa)
      return self.c1, 0.0

    # ---- Stage A: path shaping (VLT blend / lane-change gain / damping), no clip yet ----
    # panda's angle-mode flag reflects the previous tick's angle_mode_engaged; use the
    # same condition so the extra deviation budget is only spent when panda accepts it.
    angle_live = bool(self.mode >= 2 and self.angle_mode_engaged)
    k_path = self._shape_kappa(k_plan, v, current_curvature)
    if v > 9.0 and current_curvature is not None:
      ce = _budget(_curvature_error(k_path, v, current_curvature, allow_ramp=angle_live))
      k_path_clipped = float(np.clip(k_path, current_curvature - ce, current_curvature + ce))
    else:
      k_path_clipped = k_path
    # telemetry keeps its old meaning: shaped path after the path-only deviation clip
    self.kappa_blend = k_path_clipped

    # ---- Stage B: lane centring (closed-loop lane-line trim) ----
    # Keep feeding the trim the clipped path (as before) so its lat-accel room check and
    # internal state are bit-identical to the old code; only the final command below is
    # re-bounded to the single deviation budget.
    k_trim = self.lane_center_trim.update(
      k_path_clipped, self.model, v, self.enable_lane_positioning,
      self.lane_center_offset, self.lane_center_strength,
      bool(lat_active), bool(self.lane_change), _LAT_DT, blendful=self.blendful)
    lct_delta = k_trim - k_path_clipped

    # ---- Stage C: in-bend inset (closed loop preferred, open loop fallback) ----
    # [FORD_CURVE_BIAS_20261208] 453-route / 78k-frame world-model scan: the car sits
    # ~45*|k| m toward the INSIDE of a bend -- 5 mm on a straight, 0.09 m at |k|=0.003,
    # 0.21 m at |k|=0.005 -- while straight-line centring is already at 5 mm. InsetTrim
    # ramps it with |k| so straights stay bit-identical, and fades the open-loop share
    # out while the closed-loop near-field term is running so the two cannot stack.
    inset_delta = self.inset.delta(k_plan, v, self.lane_center_trim.near_active)

    # ---- Stage D: ONE deviation budget for path + trim (BluePilot bp-7.1 ordering) ----
    # BluePilot adds the lane-centre trim to kappa_cmd BEFORE the deviation clip, so the
    # whole command is bounded by current_curvature +/- CURVATURE_ERROR. The old code
    # clipped the path and then clipped the trim increment separately, allowing the total
    # to leave the band by up to another CURVATURE_ERROR.
    trim_delta = lct_delta + inset_delta
    kappa_raw = k_path + trim_delta
    self.dev_limited = False
    self.trim_limited = False
    if v > 9.0 and current_curvature is not None:
      ce = _budget(_curvature_error(kappa_raw, v, current_curvature, allow_ramp=angle_live))
      kappa = float(np.clip(kappa_raw, current_curvature - ce, current_curvature + ce))
      self.dev_limited = bool(abs(kappa - kappa_raw) > 1e-9)
      path_reduction = abs(k_path_clipped - k_path)
      self.trim_limited = bool(abs(kappa - kappa_raw) > path_reduction + 1e-9)
    else:
      kappa = kappa_raw
    self.kappa = kappa

    # [FORD_BUDGET_ALIGN_20261216] The in-curve gate keeps seeing the old pre-alignment
    # demand (clipped path + clipped trim increment), so switching to path-angle is not
    # altered by the single-budget clip on the actuator command.
    trim_legacy = float(np.clip(trim_delta, -CarControllerParams.CURVATURE_ERROR,
                                CarControllerParams.CURVATURE_ERROR))
    lat_accel = abs(k_path_clipped + trim_legacy) * v * v

    if self.mode <= 0:
      self.in_curve = False
      a_target = 0.0
    else:
      # [FORD_CURVE_GATE_20261220] lat_accel alone is speed-squared: it opens
      # on fast gentle bends but stays silent in slow tight bends, the opposite
      # of where path-angle control is needed. OR in the shared bend estimate
      # (g_boost > 0.5 ~ |k_model| >= 0.005) so sustained bends open the gate.
      curve_model = self.bend.g_boost > _CURVE_MODEL_GBOOST
      if v < self.min_v:
        self.in_curve = False
      elif self.in_curve:
        if lat_accel < self.exit and not curve_model:
          self.in_curve = False
      else:
        if lat_accel > self.enter or curve_model:
          self.in_curve = True
      a_target = 1.0 if self.in_curve else 0.0

    if self.mode == 1:
      # Diagnostic mode: c1 stays 0 (pure curvature output) but it must still carry VLT
      # and the trim. It used to return kappa_passthrough, which silently dropped both,
      # so switching to mode 1 changed lateral behaviour instead of only changing which
      # output channel is exposed.
      self._step_alpha(a_target, kappa, v)
      self._maybe_log(v, k_plan, lat_accel)
      self.c1 = 0.0
      self.c2 = kappa
      self._k_last = kappa
      self.angle_mode_engaged = False
      self.shadow_curvature = 0.0
      return 0.0, kappa

    if a_target == 0.0 and self.alpha <= 1e-9:
      # 原实现直接 c1=0.0，高速残余 path angle 会瞬间跳变引起弹回。
      self.c1 = self._move(self.c1, 0.0, min(self._pa_step(v), self.unwind_rate / self._FREQ))
      if self.mode >= 2:
        # P3: at launch relax c2 toward zero instead of tracking planner
        # curvature: residual curvature_cmd combined with low-speed vehicle-model
        # angle distortion produced a rightward pull on startup.  Only the launch
        # needs that (see _LCT_ZERO_V), not everything below the path-angle min_v.
        if v < _LCT_ZERO_V:
          self.c2 = self._move(self.c2, 0.0, self._curv_step(v))
        else:
          # Straight-line path: c2 must track the SHAPED path (VLT blend / lane-change
          # gain / damping) plus the trim increment, exactly like the in-curve branch.
          # [FORD_LCT_BASE_20261220] It used to rebuild c2 from raw k_plan, dropping
          # the VLT prediction delta (18.7% of frames differ by >0.0005 1/m, max
          # 0.005), so at the alpha hand-over Angle mode jumped while LCT kept
          # correcting against the shaped path -- the two stages pulled against each
          # other. Using k_path makes both branches agree on what "kappa" means.
          delta = inset_delta
          if self.lct_straight and self.enable_lane_positioning:
            delta = trim_delta
          clip_lim = float(np.clip(max(_LCT_STRAIGHT_CLIP, _STRAIGHT_LATACC / max(v * v, 1.0)),
                                   _LCT_STRAIGHT_CLIP, _STRAIGHT_CLIP_MAX + _STRAIGHT_BOOST_CLIP * self.bend.g_boost))
          delta_clipped = float(np.clip(delta, -clip_lim, clip_lim))
          # [LOWSPEED_LAUNCH_20261218] _LCT_ZERO_V is now 0 so the launch no longer
          # dumps c2 to zero abruptly. Scale the straight-branch target by v/3 so
          # standstill still relaxes to zero (no launch right-pull from VM angle
          # distortion) while 0-3 m/s blends the trim in smoothly.
          low_blend = float(np.clip(max(float(v_ego), 0.0) / 3.0, 0.0, 1.0))
          c2_raw = low_blend * (k_path + delta_clipped)
          # [FORD_BUDGET_ALIGN_20261216] Same single deviation budget as the in-curve
          # branch: this path feeds c2 straight to CAN without the alpha scaling, so it
          # must still stay inside current_curvature +/- CURVATURE_ERROR.
          if v > 9.0 and current_curvature is not None:
            ce = _budget(_curvature_error(c2_raw, v, current_curvature, allow_ramp=angle_live))
            c2_tgt = float(np.clip(c2_raw, current_curvature - ce, current_curvature + ce))
            self.dev_limited = bool(abs(c2_tgt - c2_raw) > 1e-9)
            self.trim_limited = bool(abs(delta_clipped - delta) > 1e-9 or
                                     (self.dev_limited and abs(delta_clipped) > 1e-9))
          else:
            c2_tgt = c2_raw
            self.dev_limited = False
            self.trim_limited = bool(abs(delta_clipped - delta) > 1e-9)
          self.kappa = c2_tgt
          self.c2 = self._move(self.c2, c2_tgt, self._curv_step(v))
      else:
        self.c2 = kappa
      self._k_last = kappa
      self._update_stall_detector(bool(steering_pressed), current_curvature, k_path, v)
      # [FORD_SAFETY_PATH_ANGLE_20261220] Stay in angle mode while a residual path
      # angle is still unwinding; otherwise the panda applies the tight curvature-mode
      # path-angle cap/rate and can drop the frame.
      self.angle_mode_engaged = bool(self.mode >= 2 and
                                     (abs(self.c1) > 1e-4 or (self.angle_flag_straight and lat_active)))
      self.shadow_curvature = float(self.kappa)
      # 返回平滑后的 c1：原实现返回 0.0，内部即使保留 c1 状态也无意义，
      # CAN 上方向盘直接跳到 0，出弯产生弹回。
      return self.c1, self.c2

    a = self._step_alpha(a_target, kappa, v)

    g = self._angle_gain(kappa, v)
    # [CUR11_BP71] bp-7.1 path_angle sign: +kappa*v*g in gate convention,
    # negated once by CarController when packing the Ford CAN signal.
    c1_t = float(np.clip(a * (kappa * v * g), -self._PA_MAX, self._PA_MAX))
    c2_t = (1.0 - a) * kappa

    # 回转限速：锁存期间限制 |c1| 每步回落幅度，覆盖整个回正过程。
    cur = float(self.c1)
    # 符号翻转(过零)无论 latch 状态都限速，避免最后一帧全速反打。
    unwinding = (c1_t * cur < 0.0) or (self._unwind_latch and abs(c1_t) < abs(cur))
    if unwinding:
      max_drop = self.unwind_rate / self._FREQ
      mag = max(abs(cur) - max_drop, 0.0)
      # 符号翻转时保留目标方向但限制过零速率，不再用 cur 的符号钳住目标。
      if c1_t * cur < 0.0:
        c1_t = math.copysign(mag, c1_t)
      elif abs(c1_t) < mag:
        c1_t = math.copysign(mag, c1_t)

    # 回正步长取 pa_step 与 unwind 预算的较小者；同向加大保持原 pa_step，
    # 不拖慢入弯响应。
    step = self._pa_step(v)
    if unwinding:
      step = min(step, self.unwind_rate / self._FREQ)
    self.c1 = self._move(cur, c1_t, step)
    self.c2 = self._move(self.c2, c2_t, self._curv_step(v))
    self.angle_rate_limited = bool(abs(self.c1 - c1_t) > 1e-9)
    self._k_last = kappa
    self._update_stall_detector(bool(steering_pressed), current_curvature, k_path, v)
    # [FORD_SAFETY_PATH_ANGLE_20261220] Angle mode engaged: panda widens the path-angle
    # range, rate-limits it and checks shadow_curvature (total kappa) against measured.
    self.angle_mode_engaged = bool(self.mode >= 2 and (self.in_curve or abs(self.c1) > 1e-4 or self.alpha > 1e-4))
    self.shadow_curvature = float(self.kappa)

    return self.c1, self.c2


class CarController(CarControllerBase, IntelligentCruiseButtonManagementInterface):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    IntelligentCruiseButtonManagementInterface.__init__(self, CP, CP_SP)
    self.last_button_frame = 0
    self.packer = CANPacker(dbc_names[Bus.pt])
    self.CAN = fordcan.CanBus(CP)

    self.apply_curvature_last = 0
    self.anti_overshoot_curvature_last = 0
    self.accel = 0.0
    self.gas = 0.0
    self.brake_request = False
    self.main_on_last = False
    self.lkas_enabled_last = False
    self.steer_alert_last = False
    self.lead_distance_bars_last = None
    self.distance_bar_frame = 0

    self.path_angle_gate = FordPathAngleGate()
    self.path_angle_gate.reload()

    # [APA port] Active Park Assist state (ported from branch `apa`).
    # Only used when CP.flags & FordFlags.APA (dp_ford_apa_enable == 1 at startup).
    self.apa_last_angle = 0.0
    self.apa_counter = 0
    self.apa_eightysix = 0
    self.apa_sapp_config = 0
    self.apa_sapp_config_last = 0
    self.apa_angle_req = 0
    self.apa_angle_req_last = 0
    self.apa_sapp_action = 0

    self.sm = None
    if _BP_MODEL_AVAILABLE:
      try:
        self.sm = _cereal_messaging.SubMaster(['modelV2', 'lateralDelay', 'modelDataV2SP'])
      except Exception:
        self.sm = None

  def apa_update(self, CC, CS, can_sends):
    """
    Active Park Assist control, ported from RAINNY4114/opendbc-sunnypilot branch `apa`
    (opendbc/car/ford/carcontroller.py::CarController.apa_update).

    Sends ParkAid_Data (0x3A8) at 50Hz on the main bus with a PSCM handshake:
      CS.apa_handshake: 0=Closed, 1=Open, 2=Active, 3=Fault
      SAPPStatusCoding cycle: 0 -> 70 -> 86 -> 224 -> 16 (steady state)

    Rate-limits the desired steering angle per the windup/unwind speed tables.
    """
    enabled = CC.latActive
    apply_angle = CC.actuators.steeringAngleDeg

    # Only run at APA_STEER_STEP cadence (50Hz with 100Hz controls)
    if (self.frame % CarControllerParams.APA_STEER_STEP) != 0:
      return

    if not enabled:
      self.apa_counter = 0
      self.apa_eightysix = 0
      self.apa_angle_req = 0
      self.apa_sapp_action = 0
    else:
      self.apa_counter += 1

      # init handshake: send config 70 until PSCM responds
      if CS.apa_handshake == 0 and self.apa_sapp_config_last not in (16, 86, 224):
        self.apa_sapp_config = 70

      # PSCM acks (handshake=1); after 8 frames at ack, advance to config 86
      if CS.apa_handshake == 1 and self.apa_counter > 8:
        self.apa_sapp_config = 86
        self.apa_eightysix += 1

      # 5 more frames at 86, start requesting angle
      if CS.apa_handshake == 1 and self.apa_counter > 13 and self.apa_sapp_config_last == 86:
        self.apa_angle_req = 1

      # 20 frames at 86: reset counters, keep angle request
      if self.apa_sapp_config_last == 86 and self.apa_eightysix == 20:
        self.apa_counter = 0
        self.apa_eightysix = 0
        self.apa_angle_req = 1

      # PSCM enters Active (handshake=2): advance to config 224
      if CS.apa_handshake == 2 and self.apa_sapp_config_last != 16:
        self.apa_sapp_config = 224
        self.apa_angle_req = 1
        self.apa_sapp_action += 1

      # after 3 frames at 224, move to steady config 16
      if CS.apa_handshake == 2 and self.apa_sapp_action >= 3 and self.apa_sapp_config_last == 224:
        self.apa_sapp_config = 16
        self.apa_angle_req = 1

      # PSCM fault: reset and retry
      if CS.apa_handshake == 3:
        self.apa_sapp_config = 0
        self.apa_counter = 0
        self.apa_angle_req = 0

    self.apa_sapp_config_last = self.apa_sapp_config
    self.apa_angle_req_last = self.apa_angle_req

    # angle clip by speed
    angle_lim = float(np.interp(CS.out.vEgo, CarControllerParams.APA_ANGLE_MAX_BP,
                                CarControllerParams.APA_ANGLE_MAX_V))
    apply_angle = float(np.clip(apply_angle, -angle_lim, angle_lim))

    # rate limit by speed (windup vs unwind)
    if enabled:
      if self.apa_last_angle * apply_angle > 0. and abs(apply_angle) > abs(self.apa_last_angle):
        rate_lim = float(np.interp(CS.out.vEgo, CarControllerParams.APA_ANGLE_DELTA_BP,
                                   CarControllerParams.APA_ANGLE_DELTA_V))  # windup
      else:
        rate_lim = float(np.interp(CS.out.vEgo, CarControllerParams.APA_ANGLE_DELTA_BP,
                                   CarControllerParams.APA_ANGLE_DELTA_VU))  # unwind
      apply_angle = float(np.clip(apply_angle, self.apa_last_angle - rate_lim,
                                  self.apa_last_angle + rate_lim))
    else:
      apply_angle = CS.out.steeringAngleDeg  # follow measured when disengaged

    self.apa_last_angle = apply_angle

    # ApaSys_D_Stat: phoenix sent 0 ("Null") — keep same for parity
    sapp_action = 0
    can_sends.append(fordcan.create_apa_command(
      self.packer, self.CAN, apply_angle, self.apa_angle_req_last,
      self.apa_sapp_config_last, sapp_action,
    ))

  def _inject_model_context(self):
    gate = self.path_angle_gate
    sm = self.sm
    if sm is None:
      gate.set_context(None, None, None)
      return
    try:
      sm.update(0)
      model = sm['modelV2'] if sm.alive['modelV2'] and sm.valid['modelV2'] else None
    except Exception:
      gate.set_context(None, None, None)
      return

    # Optional topics must not invalidate the primary model/its lane-change state.
    delay = None
    try:
      if sm.alive['lateralDelay'] and sm.valid['lateralDelay']:
        delay = sm['lateralDelay'].lateralDelay
    except (AttributeError, KeyError, TypeError, ValueError):
      pass

    blendful = None
    model_curvature = None
    try:
      if model is not None and sm.alive['modelDataV2SP'] and sm.valid['modelDataV2SP']:
        mdv2sp = sm['modelDataV2SP']
        # [DP_CURVE_LEAD_20261220] Pre-blendful model curvature (modeld passes
        # the action curvature to blendful before adding its lane-centre delta).
        try:
          mc = float(mdv2sp.modelCurvature)
          if math.isfinite(mc):
            model_curvature = mc
        except (AttributeError, TypeError, ValueError, OverflowError):
          pass
        if gate.lct_blendful_mode > 0:
          # This is already a curvature delta, not the source model curvature.
          k_delta = float(mdv2sp.blendfulCurvature)
          trust = float(mdv2sp.blendfulTrust)
          if math.isfinite(k_delta) and math.isfinite(trust):
            blendful = (k_delta, trust)
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      pass

    gate.set_context(model, delay, blendful, model_curvature)

  def update(self, CC, CC_SP, CS, now_nanos):
    can_sends = []

    actuators = CC.actuators
    hud_control = CC.hudControl

    main_on = CS.out.cruiseState.available
    steer_alert = hud_control.visualAlert in (VisualAlert.steerRequired, VisualAlert.ldw)
    fcw_alert = hud_control.visualAlert == VisualAlert.fcw

    ### acc buttons ###
    if CC.cruiseControl.cancel:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, cancel=True))
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.main, CS.buttons_stock_values, cancel=True))
    elif CC.cruiseControl.resume and (self.frame % CarControllerParams.BUTTONS_STEP) == 0:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, resume=True))
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.main, CS.buttons_stock_values, resume=True))
    # if stock lane centering isn't off, send a button press to toggle it off
    # the stock system checks for steering pressed, and eventually disengages cruise control
    elif CS.acc_tja_status_stock_values["Tja_D_Stat"] != 0 and (self.frame % CarControllerParams.ACC_UI_STEP) == 0:
      can_sends.append(fordcan.create_button_msg(self.packer, self.CAN.camera, CS.buttons_stock_values, tja_toggle=True))

    if (self.CP_SP.intelligentCruiseButtonManagementAvailable and
        not self.CP.openpilotLongitudinalControl and
        not CC.cruiseControl.cancel and not CC.cruiseControl.resume):
      can_sends.extend(IntelligentCruiseButtonManagementInterface.update(
        self, CS, CC_SP, self.packer, self.frame, self.last_button_frame, self.CAN))

    ### lateral control ###
    # [APA port] branch `apa`: on APA platforms lateral control goes through
    # ParkAid_Data (0x3A8) instead of LMC/LKA. Off unless dp_ford_apa_enable == 1.
    apa_enabled = bool(self.CP.flags & FordFlags.APA)
    if apa_enabled:
      self.apa_update(CC, CS, can_sends)
    # send steer msg at 20Hz
    elif (self.frame % CarControllerParams.STEER_STEP) == 0:
      self._inject_model_context()

      if self.CP.carFingerprint in (CAR.FORD_BRONCO_SPORT_MK1, CAR.FORD_F_150_MK14):
        self.anti_overshoot_curvature_last = anti_overshoot(actuators.curvature, self.anti_overshoot_curvature_last, CS.out.vEgoRaw)
        apply_curvature = self.anti_overshoot_curvature_last
      else:
        apply_curvature = actuators.curvature

      # apply rate limits, curvature error limit, and clip to signal range
      current_curvature = -CS.out.yawRate / max(CS.out.vEgoRaw, 0.1)
      # No blending at low speed due to lack of torque wind-up and inaccurate current curvature
      if CS.out.vEgoRaw > 9:
        ce = _budget(_curvature_error(apply_curvature, CS.out.vEgoRaw, current_curvature,
                                      allow_ramp=bool(self.path_angle_gate.angle_mode_engaged)))
        apply_curvature = float(np.clip(apply_curvature, current_curvature - ce,
                                        current_curvature + ce))
      apply_curvature = CarControllerParams.CURVATURE_LIMITS.apply_limits(apply_curvature, self.apply_curvature_last, CS.out.vEgoRaw,
                                                                          0., CC.latActive, CarControllerParams.STEER_STEP)
      self.apply_curvature_last = apply_curvature

      path_angle_cmd, curvature_cmd = self.path_angle_gate.update(
        bool(CC.latActive), self.apply_curvature_last, CS.out.vEgoRaw,
        steering_pressed=bool(CS.out.steeringPressed),
        steering_angle_deg=float(CS.out.steeringAngleDeg),
        current_curvature=float(current_curvature))

      lat_active_cmd = (bool(CC.latActive) and not self.path_angle_gate.human_turn_active
                        and not self.path_angle_gate.stall_blip_active)
      if self.path_angle_gate.stall_blip_active:
        # Mode-0 pulse: ramp path_angle/curvature back in from zero afterwards
        self.apply_curvature_last = 0.0
        self.anti_overshoot_curvature_last = 0.0

      if self.CP.flags & FordFlags.CANFD:
        # TODO: extended mode
        # Ford uses four individual signals to dictate how to drive to the car. Curvature alone (limited to 0.02 m^-1)
        # can actuate the steering for a large portion of any lateral movements. However, in order to get further control on
        # steer actuation, the other three signals are necessary. Ford controls vehicles differently than most other makes.
        # A detailed explanation on ford control can be found here:
        # https://www.f150gen14.com/forum/threads/introducing-bluepilot-a-ford-specific-fork-for-comma3x-openpilot.24241/#post-457706
        mode = 1 if lat_active_cmd else 0
        counter = (self.frame // CarControllerParams.STEER_STEP) % 0x10
        can_sends.append(fordcan.create_lat_ctl2_msg(self.packer, self.CAN, mode, 0., -path_angle_cmd, -curvature_cmd, 0., counter))
      else:
        can_sends.append(fordcan.create_lat_ctl_msg(self.packer, self.CAN, lat_active_cmd, 0., -path_angle_cmd, -curvature_cmd, 0.))

    # send lka msg at 33Hz (not on APA platforms)
    if (not apa_enabled) and (self.frame % CarControllerParams.LKA_STEP) == 0:
      # [FORD_SAFETY_PATH_ANGLE_20261220] carry angle-mode flag + shadow curvature
      # (panda sign convention: -kappa) in Lane_Assist_Data1's unused bits.
      gate = self.path_angle_gate
      engaged = bool(gate.angle_mode_engaged)
      shadow = float(-gate.shadow_curvature) if engaged else 0.0
      can_sends.append(fordcan.create_lka_msg(self.packer, self.CAN, engaged, shadow))

    ### longitudinal control ###
    # send acc msg at 50Hz
    if self.CP.openpilotLongitudinalControl and (self.frame % CarControllerParams.ACC_CONTROL_STEP) == 0:
      accel = actuators.accel
      gas = accel

      if CC.longActive:
        # Compensate for engine creep at low speed.
        # Either the ABS does not account for engine creep, or the correction is very slow
        # TODO: verify this applies to EV/hybrid
        accel = apply_creep_compensation(accel, CS.out.vEgo)

        # The stock system has been seen rate limiting the brake accel to 5 m/s^3,
        # however even 3.5 m/s^3 causes some overshoot with a step response.
        accel = max(accel, self.accel - (3.5 * CarControllerParams.ACC_CONTROL_STEP * DT_CTRL))

      accel = float(np.clip(accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      gas = float(np.clip(gas, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))

      # Both gas and accel are in m/s^2, accel is used solely for braking
      if not CC.longActive or gas < CarControllerParams.MIN_GAS:
        gas = CarControllerParams.INACTIVE_GAS

      # PCM applies pitch compensation to gas/accel, but we need to compensate for the brake/pre-charge bits
      accel_due_to_pitch = 0.0
      if len(CC.orientationNED) == 3:
        accel_due_to_pitch = math.sin(CC.orientationNED[1]) * ACCELERATION_DUE_TO_GRAVITY

      accel_pitch_compensated = accel + accel_due_to_pitch
      if accel_pitch_compensated > 0.3 or not CC.longActive:
        self.brake_request = False
      elif accel_pitch_compensated < 0.0:
        self.brake_request = True

      stopping = CC.actuators.longControlState == LongCtrlState.stopping
      # TODO: look into using the actuators packet to send the desired speed
      can_sends.append(fordcan.create_acc_msg(self.packer, self.CAN, CC.longActive, gas, accel, stopping, self.brake_request, v_ego_kph=V_CRUISE_MAX))

      self.accel = accel
      self.gas = gas

    ### ui ###
    send_ui = (self.main_on_last != main_on) or (self.lkas_enabled_last != CC.latActive) or (self.steer_alert_last != steer_alert)
    # send lkas ui msg at 1Hz or if ui state changes
    if (self.frame % CarControllerParams.LKAS_UI_STEP) == 0 or send_ui:
      can_sends.append(fordcan.create_lkas_ui_msg(self.packer, self.CAN, main_on, CC.latActive, steer_alert, hud_control, CS.lkas_status_stock_values))

    # send acc ui msg at 5Hz or if ui state changes
    if hud_control.leadDistanceBars != self.lead_distance_bars_last:
      send_ui = True
      self.distance_bar_frame = self.frame

    if (self.frame % CarControllerParams.ACC_UI_FAST_STEP) == 0 or send_ui:
      show_distance_bars = self.frame - self.distance_bar_frame < 400
      can_sends.append(fordcan.create_acc_ui_msg(self.packer, self.CAN, self.CP, main_on, CC.latActive,
                                                 fcw_alert, CS.out.cruiseState.standstill, show_distance_bars,
                                                 hud_control, CS.acc_tja_status_stock_values))

    self.main_on_last = main_on
    self.lkas_enabled_last = CC.latActive
    self.steer_alert_last = steer_alert
    self.lead_distance_bars_last = hud_control.leadDistanceBars

    new_actuators = actuators.as_builder()
    if apa_enabled:
      new_actuators.steeringAngleDeg = self.apa_last_angle
    else:
      new_actuators.curvature = self.apply_curvature_last
    new_actuators.accel = self.accel
    new_actuators.gas = self.gas

    self.frame += 1
    return new_actuators, can_sends
