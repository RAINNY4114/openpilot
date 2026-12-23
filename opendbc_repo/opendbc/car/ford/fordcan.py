import os
from opendbc.car import CanBusBase


class CanBus(CanBusBase):
  def __init__(self, CP=None, fingerprint=None) -> None:
    super().__init__(CP, fingerprint)

  @property
  def main(self) -> int:
    return self.offset

  @property
  def radar(self) -> int:
    return self.offset + 1

  @property
  def camera(self) -> int:
    return self.offset + 2

_DP_PARAM_DIRS = ("/data/ford_params", "/dev/shm/params", "/data/params/d")
_DP_CACHE = {"ramp": None, "prec": None, "tick": 0}
_DP_CACHE_TICKS = 400

def _dp_read_int(fname, default, lo, hi):
  for d in _DP_PARAM_DIRS:
    p = os.path.join(d, fname)
    try:
      with open(p, "r") as f:
        raw = f.read().strip()
    except (OSError, IOError):
      continue
    if not raw:
      continue
    try:
      val = int(float(raw))
    except ValueError:
      continue
    return max(lo, min(hi, val))
  return default

def _dp_tuning():
  _DP_CACHE["tick"] += 1
  if _DP_CACHE["ramp"] is None or _DP_CACHE["tick"] >= _DP_CACHE_TICKS:
    _DP_CACHE["tick"] = 0
    _DP_CACHE["ramp"] = _dp_read_int("dp_ford_ramp_type", 0, 0, 3)
    _DP_CACHE["prec"] = _dp_read_int("dp_ford_precision_type", 1, 0, 3)
  return _DP_CACHE["ramp"], _DP_CACHE["prec"]


_LKA_SHADOW_CURVATURE_SCALE = 1e-6  # 1/m per raw unit; must match ford.h FORD_BP_SHADOW_CURVATURE_TO_CAN


def create_lka_msg(packer, CAN: CanBus, angle_mode_engaged: bool = False, shadow_curvature: float = 0.0):
  """
  Creates a CAN message for the Ford LKA Command.

  This command can apply "Lane Keeping Aid" maneuvers, which are subject to the PSCM lockout.

  BluePilot-style extension (ported from hwh-kavin sp-master-bp-260825): the angle-mode
  flag and the shadow curvature are packed into bits of Lane_Assist_Data1 that no DBC
  signal maps to (byte 4 bit 0, bytes 5-6), so the panda safety layer can read them
  synchronously out of the same message it already checks.  shadow_curvature is the total
  commanded curvature (panda wire sign convention, i.e. -kappa from openpilot) and is only
  consumed while angle_mode_engaged is set.

  Frequency is 33Hz.
  """
  addr, dat, bus = packer.make_can_msg("Lane_Assist_Data1", CAN.main, {})
  dat = bytearray(dat)

  shadow_raw = int(round(float(shadow_curvature) / _LKA_SHADOW_CURVATURE_SCALE))
  shadow_raw = max(-32768, min(32767, shadow_raw)) & 0xFFFF

  dat[4] |= 1 if angle_mode_engaged else 0
  dat[5] = (shadow_raw >> 8) & 0xFF
  dat[6] = shadow_raw & 0xFF

  return addr, bytes(dat), bus


def create_lat_ctl_msg(packer, CAN: CanBus, lat_active: bool, path_offset: float, path_angle: float, curvature: float,
                       curvature_rate: float):
  """
  Creates a CAN message for the Ford TJA/LCA Command.

  This command can apply "Lane Centering" maneuvers: continuous lane centering for traffic jam assist and highway
  driving. It is not subject to the PSCM lockout.

  Ford lane centering command uses a third order polynomial to describe the road centerline. The polynomial is defined
  by the following coefficients:
    c0: lateral offset between the vehicle and the centerline (positive is right)
    c1: heading angle between the vehicle and the centerline (positive is right)
    c2: curvature of the centerline (positive is left)
    c3: rate of change of curvature of the centerline
  As the PSCM combines this information with other sensor data, such as the vehicle's yaw rate and speed, the steering
  angle cannot be easily controlled.

  The PSCM should be configured to accept TJA/LCA commands before these commands will be processed. This can be done
  using tools such as Forscan.

  Frequency is 20Hz.
  """

  values = {
    "LatCtlRng_L_Max": 0,                       # Unknown [0|126] meter
    "HandsOffCnfm_B_Rq": 0,                     # Unknown: 0=Inactive, 1=Active [0|1]
    "LatCtl_D_Rq": 1 if lat_active else 0,      # Mode: 0=None, 1=ContinuousPathFollowing, 2=InterventionLeft,
                                                #       3=InterventionRight, 4-7=NotUsed [0|7]
    "LatCtlRampType_D_Rq": _dp_tuning()[0],
    "LatCtlPrecision_D_Rq": _dp_tuning()[1],
    "LatCtlPathOffst_L_Actl": path_offset,
    "LatCtlPath_An_Actl": path_angle,
    "LatCtlCurv_NoRate_Actl": curvature_rate,   # Curvature rate [-0.001024|0.00102375] 1/meter^2
    "LatCtlCurv_No_Actl": curvature,            # Curvature [-0.02|0.02094] 1/meter
  }
  return packer.make_can_msg("LateralMotionControl", CAN.main, values)


def create_lat_ctl2_msg(packer, CAN: CanBus, mode: int, path_offset: float, path_angle: float, curvature: float,
                        curvature_rate: float, counter: int):
  """
  Create a CAN message for the new Ford Lane Centering command.

  This message is used on the CAN FD platform and replaces the old LateralMotionControl message. It is similar but has
  additional signals for a counter and checksum.

  Frequency is 20Hz.
  """

  values = {
    "LatCtl_D2_Rq": mode,                       # Mode: 0=None, 1=PathFollowingLimitedMode, 2=PathFollowingExtendedMode,
                                                #       3=SafeRampOut, 4-7=NotUsed [0|7]
    "LatCtlRampType_D_Rq": _dp_tuning()[0],
    "LatCtlPrecision_D_Rq": _dp_tuning()[1],
    "LatCtlPathOffst_L_Actl": path_offset,
    "LatCtlPath_An_Actl": path_angle,
    "LatCtlCurv_No_Actl": curvature,
    "LatCtlCrv_NoRate2_Actl": curvature_rate,   # [-0.001024|0.001023] 1/meter^2
    "HandsOffCnfm_B_Rq": 0,                     # 0=Inactive, 1=Active [0|1]
    "LatCtlPath_No_Cnt": counter,               # [0|15]
  }

  return packer.make_can_msg("LateralMotionControl2", CAN.main, values)


def create_acc_msg(packer, CAN: CanBus, long_active: bool, gas: float, accel: float, stopping: bool, brake_request, v_ego_kph: float):
  """
  Creates a CAN message for the Ford ACC Command.

  This command can be used to enable ACC, to set the ACC gas/brake/decel values
  and to disable ACC.

  Frequency is 50Hz.
  """
  values = {
    "AccBrkTot_A_Rq": accel,                          # Brake total accel request: [-20|11.9449] m/s^2
    "Cmbb_B_Enbl": 1 if long_active else 0,           # Enabled: 0=No, 1=Yes
    "AccPrpl_A_Rq": gas,                              # Acceleration request: [-5|5.23] m/s^2
    # No observed acceleration seen from this signal alone. During stock system operation, it appears to
    # be the raw acceleration request (AccPrpl_A_Rq when positive, AccBrkTot_A_Rq when negative)
    "AccPrpl_A_Pred": gas,
    "AccResumEnbl_B_Rq": 1 if long_active else 0,
    # No observed acceleration seen from this signal alone
    "AccVeh_V_Trg": v_ego_kph,                        # Target speed: [0|255] km/h
    # TODO: we may be able to improve braking response by utilizing pre-charging better
    # When setting these two bits without AccBrkTot_A_Rq, an initial jerk is observed and car may be able to brake temporarily with AccPrpl_A_Rq
    "AccBrkPrchg_B_Rq": 1 if brake_request else 0,            # Pre-charge brake request: 0=No, 1=Yes
    "AccBrkDecel_B_Rq": 1 if brake_request else 0,            # Deceleration request: 0=Inactive, 1=Active
    "AccStopStat_B_Rq": 1 if stopping else 0,
  }
  return packer.make_can_msg("ACCDATA", CAN.main, values)


def create_acc_ui_msg(packer, CAN: CanBus, CP, main_on: bool, enabled: bool, fcw_alert: bool, standstill: bool,
                      show_distance_bars: bool, hud_control, stock_values: dict):
  """
  Creates a CAN message for the Ford IPC adaptive cruise, forward collision warning and traffic jam
  assist status.

  Stock functionality is maintained by passing through unmodified signals.

  Frequency is 5Hz.
  """

  # Tja_D_Stat
  if enabled:
    if hud_control.leftLaneDepart:
      status = 3  # ActiveInterventionLeft
    elif hud_control.rightLaneDepart:
      status = 4  # ActiveInterventionRight
    else:
      status = 2  # Active
  elif main_on:
    if hud_control.leftLaneDepart:
      status = 5  # ActiveWarningLeft
    elif hud_control.rightLaneDepart:
      status = 6  # ActiveWarningRight
    else:
      status = 1  # Standby
  else:
    status = 0    # Off

  # Mirror every stock signal so the IPC sees an identical frame from us apart from the fields we
  # deliberately override below. This message ID is shared with the IPMA, and on panda firmware that
  # predates the static relay blocking both copies reach the cluster; any field mismatch between the
  # two makes the whole ACC/FCW display flicker. Counter and checksum are left out on purpose (they
  # are not transmitted on gas variants) so the packer owns them.
  values = {k: v for k, v in stock_values.items() if k not in ("HaDsply_No_Cs", "HaDsply_No_Cnt")}

  values.update({
    "Tja_D_Stat": status,        # TJA status
  })

  if CP.openpilotLongitudinalControl:
    values.update({
      "AccStopStat_D_Dsply": 2 if standstill else 0,              # Stopping status text
      "AccMsgTxt_D2_Rq": 0,                                       # ACC text
      "AccTGap_B_Dsply": 1 if show_distance_bars else 0,          # Show time gap control UI
      "AccFllwMde_B_Dsply": 1 if hud_control.leadVisible else 0,  # Lead indicator
      "AccStopMde_B_Dsply": 1 if standstill else 0,
      "AccWarn_D_Dsply": 0,                                       # ACC warning
      "AccTGap_D_Dsply": hud_control.leadDistanceBars,            # Time gap
    })

  # Suppress the stock IPC "碰撞预警不可用" / "Forward Collision Warning Not Available"
  # message that the IPMA camera emits because it is isolated from the body CAN by panda.
  # openpilot has its own FCW (EventName.fcw / model_fcw / planner_fcw), so the stock
  # IPC status text is not authoritative. Set FcwMsgTxt to No_Text and clear FcwDeny so
  # the cluster no longer shows the misleading "unavailable" banner.
  # Only suppress the persistent text banner; keep the actual FCW visible/audio alert
  # passthrough below intact so a real FCW event still flashes on the cluster.
  values["FcwMsgTxt_D_Rq"] = 0  # No_Text -- do not show "Collision Warning Unavailable"
  values["FcwDeny_B_Dsply"] = 0  # do not show "FCW disabled" banner

  # Forwards FCW alert from IPMA
  if fcw_alert:
    values["FcwVisblWarn_B_Rq"] = 1  # FCW visible alert

  return packer.make_can_msg("ACCDATA_3", CAN.main, values)


def create_lkas_ui_msg(packer, CAN: CanBus, main_on: bool, enabled: bool, steer_alert: bool, hud_control,
                       stock_values: dict):
  """
  Creates a CAN message for the Ford IPC IPMA/LKAS status.

  Show the LKAS status with the "driver assist" lines in the IPC.

  Stock functionality is maintained by passing through unmodified signals.

  Frequency is 1Hz.
  """

  # LaActvStats_D_Dsply
  #    R  Intvn Warn Supprs Avail No
  # L
  # Intvn  24    19    14     9   4
  # Warn   23    18    13     8   3
  # Supprs 22    17    12     7   2
  # Avail  21    16    11     6   1
  # No     20    15    10     5   0
  #
  # TODO: test suppress state
  if enabled:
    lines = 0  # NoLeft_NoRight
    if hud_control.leftLaneDepart:
      lines += 4
    elif hud_control.leftLaneVisible:
      lines += 1
    if hud_control.rightLaneDepart:
      lines += 20
    elif hud_control.rightLaneVisible:
      lines += 5
  elif main_on:
    lines = 0
  else:
    if hud_control.leftLaneDepart:
      lines = 3  # WarnLeft_NoRight
    elif hud_control.rightLaneDepart:
      lines = 15  # NoLeft_WarnRight
    else:
      lines = 30  # LA_Off

  hands_on_wheel_dsply = 1 if steer_alert else 0

  values = {s: stock_values[s] for s in [
    "FeatConfigIpmaActl",
    "FeatNoIpmaActl",
    "PersIndexIpma_D_Actl",
    "AhbcRampingV_D_Rq",     # AHB ramping
    "LaDenyStats_B_Dsply",   # LKAS error
    "CamraDefog_B_Req",      # Windshield heater?
    "CamraStats_D_Dsply",    # Camera status
    "DasAlrtLvl_D_Dsply",    # DAS alert level
    "DasStats_D_Dsply",      # DAS status
    "DasWarn_D_Dsply",       # DAS warning
    "AhbHiBeam_D_Rq",        # AHB status
    "Passthru_63",
    "Passthru_48",
  ]}

  values.update({
    "LaActvStats_D_Dsply": lines,                 # LKAS status (lines) [0|31]
    "LaHandsOff_D_Dsply": hands_on_wheel_dsply,   # 0=HandsOn, 1=Level1 (w/o chime), 2=Level2 (w/ chime), 3=Suppressed
  })
  return packer.make_can_msg("IPMA_Data", CAN.main, values)


def create_button_msg(packer, bus: int, stock_values: dict, cancel=False, resume=False, tja_toggle=False, icbm_button=None):
  """
  Creates a CAN message for the Ford SCCM buttons/switches.

  Includes cruise control buttons, turn lights and more.

  Frequency is 10Hz.
  """

  values = {s: stock_values[s] for s in [
    "HeadLghtHiFlash_D_Stat",  # SCCM Passthrough the remaining buttons
    "TurnLghtSwtch_D_Stat",    # SCCM Turn signal switch
    "WiprFront_D_Stat",
    "LghtAmb_D_Sns",
    "AccButtnGapDecPress",
    "AccButtnGapIncPress",
    "AslButtnOnOffCnclPress",
    "AslButtnOnOffPress",
    "LaSwtchPos_D_Stat",
    "CcAslButtnCnclResPress",
    "CcAslButtnDeny_B_Actl",
    "CcAslButtnIndxDecPress",
    "CcAslButtnIndxIncPress",
    "CcAslButtnOffCnclPress",
    "CcAslButtnOnOffCncl",
    "CcAslButtnOnPress",
    "CcAslButtnResDecPress",
    "CcAslButtnResIncPress",
    "CcAslButtnSetDecPress",
    "CcAslButtnSetIncPress",
    "CcAslButtnSetPress",
    "CcButtnOffPress",
    "CcButtnOnOffCnclPress",
    "CcButtnOnOffPress",
    "CcButtnOnPress",
    "HeadLghtHiFlash_D_Actl",
    "HeadLghtHiOn_B_StatAhb",
    "AhbStat_B_Dsply",
    "AccButtnGapTogglePress",
    "WiprFrontSwtch_D_Stat",
    "HeadLghtHiCtrl_D_RqAhb",
  ]}

  values.update({
    "CcAslButtnCnclPress": 1 if cancel else 0,      # CC cancel button
    "CcAsllButtnResPress": 1 if resume else 0,      # CC resume button
    "TjaButtnOnOffPress": 1 if tja_toggle else 0,   # LCA/TJA toggle button
    # BluePilot ICBM P0: never echo driver-held Set+/Set- bits; only ICBM may set them below.
    # panda rejects cancel/resume frames that still carry a Set bit while controls aren't allowed.
    "CcAslButtnSetIncPress": 0,
    "CcAslButtnSetDecPress": 0,
  })

  if icbm_button is not None:
    values[icbm_button] = 1

  return packer.make_can_msg("Steering_Data_FD1", bus, values)


FORD_CHECKSUM_FIELDS = {
  0x7d: ("BrkTot_Tq_RqArb", "BrkTotTqRqArb_No_Cnt"),
  0x91: ("VehRol_W_Actl", "VehYaw_W_Actl", "VehRollYaw_No_Cnt", "VehRolWActl_D_Qf", "VehYawWActl_D_Qf"),
  0x92: ("VehLat2_A_Actl", "VehLong2_A_Actl", "VehVert2_A_Actl",
         "VehLatAActl_D_Qf", "VehLongAActl_D_Qf", "VehVertAActl_D_Qf", "VehLatLongVert_No_Cnt"),
  0x202: ("Veh_V_ActlEng", "VehVActlEng_No_Cnt", "VehVActlEng_D_Qf"),
  0x214: ("PrplWhlTot_Tq_RqMn", "PrplWhlTqRqMn_No_Cnt"),
  0x3d6: ("LatCtl_D2_Rq", "LatCtlPath_No_Cnt", "LatCtlCurv_No_Actl", "LatCtlCrv_NoRate2_Actl", "LatCtlPath_An_Actl", "LatCtlPathOffst_L_Actl"),
  0x414: ("StePinOffst_An_Est", "StePinOffst_No_Cnt", "StePinOffst_D_Stat"),
  0x415: ("Veh_V_ActlBrk", "VehVActlBrk_No_Cnt", "VehVActlBrk_D_Qf"),
  0x450: ("DrvEngageLevel_D_Stat", "DrvEngLvlConfid_D_Stat", "DrvEngageLevel_No_Cnt"),
  0x4b0: ("BrkHold_D_Stat", "BrkTot_Tq_RqDrv", "BrkTotTqRqDrv_No_Cnt"),
}


def ford_checksum(address: int, sig, d: bytearray) -> int:
  checksum = 0
  for field in sig.checksum_fields:
    value = field.get_raw_value(d)
    checksum += value + (value >> 8)
  return ~checksum & 0xFF


def create_apa_command(packer, CAN: CanBus, apply_angle: float, angle_req: bool,
                       sapp_config: int, sapp_action: int, sapp_chime: int = 0):
  """
  Creates CAN message for Ford Active Park Assist angle command.

  Ported from RAINNY4114/opendbc-sunnypilot branch `apa`
  (opendbc/car/ford/fordcan.py::create_apa_command).

  ParkAid_Data (0x3A8): the `apa` branch sends it on the camera bus because its
  Transit MK5 reference implementation did. On this device 0x3A8 is on the MAIN
  bus (carstate already reads ParkAid_Data from Bus.pt), so we keep CAN.main.

  Args:
    apply_angle: desired wheel angle in degrees (rate-limited upstream)
    angle_req: EPASExtAngleStatReq (1=Request, 0=NoRequest)
    sapp_config: SAPPStatusCoding — handshake coding (see carcontroller state machine)
    sapp_action: ApaSys_D_Stat — 0..7
    sapp_chime: ApaChime_D_Rq — 0..7

  Frequency: 50Hz (APA_STEER_STEP=2). Bus: main (0).
  """
  values = {
    "ApaSys_D_Stat": sapp_action,
    "EPASExtAngleStatReq": 1 if angle_req else 0,
    "ExtSteeringAngleReq2": apply_angle,
    "SAPPStatusCoding": sapp_config,
    "ApaChime_D_Rq": sapp_chime,
  }
  return packer.make_can_msg("ParkAid_Data", CAN.main, values)
