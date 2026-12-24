import os
import time

import numpy as np
from opendbc.car import Bus, get_safety_config, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.carcontroller import CarController
from opendbc.car.ford.carstate import CarState
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.radar_interface import RadarInterface
from opendbc.car.ford.values import CarControllerParams, DBC, Ecu, FordFlags, RADAR, FordSafetyFlags
from opendbc.car.interfaces import CarInterfaceBase

TransmissionType = structs.CarParams.TransmissionType

# [APA port] fork param dirs (same lookup order as fordcan._dp_read_int)
_APA_PARAM_DIRS = ("/data/ford_params", "/dev/shm/params", "/data/params/d")


def _apa_enabled() -> bool:
  """Opt-in switch for the `apa` branch port (RAINNY4114/opendbc-sunnypilot).

  /data/ford_params/dp_ford_apa_enable == 1 enables the ParkAid_Data (0x3A8)
  angle path: FordFlags.APA + FordSafetyFlags.APA, carstate APA signals and
  CarController.apa_update(). Absent or 0 (default) leaves the stock lateral
  path completely unchanged.
  """
  for d in _APA_PARAM_DIRS:
    try:
      with open(os.path.join(d, "dp_ford_apa_enable"), "r") as f:
        return int(float(f.read().strip())) == 1
    except (OSError, ValueError):
      continue
  return False


_LONG_CAP_CACHE = (0.0, None)


def _read_ford_file_param(name: str, default: str) -> str:
  for d in _APA_PARAM_DIRS:
    try:
      with open(os.path.join(d, name), "r") as f:
        return f.read().strip()
    except OSError:
      continue
  return default


def _long_accel_cap_params():
  """[FORD_LONG_ACCEL_CAP_20261224] Read the positive accel cap overrides (1 s cache).

  FordLongAccelCapEnable=1 enables the speed-scheduled cap, FordLongAccelCapMid is the
  60-78 km/h cap and FordLongAccelCapHigh the 80+ km/h cap (m/s^2).
  """
  global _LONG_CAP_CACHE
  now = time.monotonic()
  if _LONG_CAP_CACHE[1] is not None and now - _LONG_CAP_CACHE[0] < 1.0:
    return _LONG_CAP_CACHE[1]
  try:
    enabled = int(float(_read_ford_file_param("FordLongAccelCapEnable", "0"))) == 1
    mid = float(_read_ford_file_param("FordLongAccelCapMid", "1.2"))
    high = float(_read_ford_file_param("FordLongAccelCapHigh", "1.0"))
    vals = (enabled, float(np.clip(mid, 0.2, 2.0)), float(np.clip(high, 0.2, 2.0)))
  except Exception:
    vals = (False, 1.2, 1.0)
  _LONG_CAP_CACHE = (now, vals)
  return vals


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController
  RadarInterface = RadarInterface

  DRIVABLE_GEARS = (
    structs.CarState.GearShifter.low,
    structs.CarState.GearShifter.manumatic,
    structs.CarState.GearShifter.sport,
  )

  @staticmethod
  def get_pid_accel_limits(CP, CP_SP, current_speed, cruise_speed):
    # PCM doesn't allow acceleration near cruise_speed,
    # so limit limits of pid to prevent windup
    ACCEL_MAX_VALS = [CarControllerParams.ACCEL_MAX, 0.2]
    ACCEL_MAX_BP = [cruise_speed - 2., cruise_speed - .4]
    accel_max = float(np.interp(current_speed, ACCEL_MAX_BP, ACCEL_MAX_VALS))
    cap_enabled, cap_mid, cap_high = _long_accel_cap_params()
    if cap_enabled:
      # [FORD_LONG_ACCEL_CAP_20261224] speed-scheduled positive accel cap; braking untouched.
      # Apply as min() with the near-cruise taper so the existing taper keeps its 2.0->0.2
      # shape and the cap only clips requests above the speed-scheduled limit.
      vals = list(CarControllerParams.ACCEL_CAP_VALS)
      vals[2] = cap_mid
      vals[3] = vals[4] = vals[5] = cap_high
      cap = float(np.interp(current_speed * 3.6, CarControllerParams.ACCEL_CAP_BP_KPH, vals))
      accel_max = min(accel_max, cap)
    return CarControllerParams.ACCEL_MIN, accel_max

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = "ford"

    ret.radarUnavailable = Bus.radar not in DBC[candidate]
    ret.steerControlType = structs.CarParams.SteerControlType.angle
    ret.steerActuatorDelay = 0.2
    ret.steerLimitTimer = 1.0
    ret.steerAtStandstill = True

    ret.longitudinalTuning.kiBP = [0.]
    ret.longitudinalTuning.kiV = [0.5]

    if not ret.radarUnavailable and DBC[candidate][Bus.radar] == RADAR.DELPHI_MRR:
      # average of 33.3 Hz radar timestep / 4 scan modes = 60 ms
      # MRR_Header_Timestamps->CAN_DET_TIME_SINCE_MEAS reports 61.3 ms
      ret.radarDelay = 0.06

    CAN = CanBus(fingerprint=fingerprint)
    cfgs = [get_safety_config(structs.CarParams.SafetyModel.ford)]
    if CAN.main >= 4:
      cfgs.insert(0, get_safety_config(structs.CarParams.SafetyModel.noOutput))
    ret.safetyConfigs = cfgs

    ret.alphaLongitudinalAvailable = ret.radarUnavailable
    if alpha_long or not ret.radarUnavailable:
      ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.LONG_CONTROL.value
      ret.openpilotLongitudinalControl = True

    # [APA port] opt-in Active Park Assist angle path (branch `apa`)
    if _apa_enabled():
      ret.flags |= FordFlags.APA.value
      ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.APA.value

    if ret.flags & FordFlags.CANFD:
      ret.safetyConfigs[-1].safetyParam |= FordSafetyFlags.CANFD.value

      # TRON (SecOC) platforms are not supported
      # LateralMotionControl2, ACCDATA are 16 bytes on these platforms
      if len(fingerprint[CAN.camera]):
        if fingerprint[CAN.camera].get(0x3d6) != 8 or fingerprint[CAN.camera].get(0x186) != 8:
          carlog.error('dashcamOnly: SecOC is unsupported')
          ret.dashcamOnly = True
    else:
      # Lock out if the car does not have needed lateral and longitudinal control APIs.
      # Note that we also check CAN for adaptive cruise, but no known signal for LCA exists
      pscm_config = next((fw for fw in car_fw if fw.ecu == Ecu.eps and b'\x22\xDE\x01' in fw.request), None)
      if pscm_config:
        if len(pscm_config.fwVersion) != 24:
          carlog.error('dashcamOnly: Invalid EPS FW version')
          ret.dashcamOnly = True
        else:
          config_tja = pscm_config.fwVersion[7]  # Traffic Jam Assist
          config_lca = pscm_config.fwVersion[8]  # Lane Centering Assist
          if config_tja != 0xFF or config_lca != 0xFF:
            carlog.error('dashcamOnly: Car lacks required lateral control APIs')
            ret.dashcamOnly = True

    # Auto Transmission: 0x732 ECU or Gear_Shift_by_Wire_FD1
    found_ecus = [fw.ecu for fw in car_fw]
    if Ecu.shiftByWire in found_ecus or 0x5A in fingerprint[CAN.main] or docs:
      ret.transmissionType = TransmissionType.automatic
    else:
      ret.transmissionType = TransmissionType.manual
      ret.minEnableSpeed = 20.0 * CV.MPH_TO_MS

    # BSM: Side_Detect_L_Stat, Side_Detect_R_Stat
    # TODO: detect bsm in car_fw?
    if 0x3A6 in fingerprint[CAN.main] and 0x3A7 in fingerprint[CAN.main]:
      ret.flags |= FordFlags.HAS_BSM.value

    # LCA can steer down to zero
    ret.minSteerSpeed = 0.

    ret.autoResumeSng = ret.minEnableSpeed == -1.
    ret.centerToFront = ret.wheelbase * 0.44
    return ret

  @staticmethod
  def _get_params_sp(stock_cp: structs.CarParams, ret: structs.CarParamsSP, candidate, fingerprint: dict[int, dict[int, int]],
                     car_fw: list[structs.CarParams.CarFw], alpha_long: bool, is_release_sp: bool, docs: bool) -> structs.CarParamsSP:
    ret.intelligentCruiseButtonManagementAvailable = True
    return ret
