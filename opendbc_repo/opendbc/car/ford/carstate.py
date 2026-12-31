import time

from opendbc.can import CANDefine, CANParser
from opendbc.car import Bus, create_button_events, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.ford.fordcan import CanBus
from opendbc.car.ford.values import DBC, CarControllerParams, FordFlags
from opendbc.car.interfaces import CarStateBase

from opendbc.sunnypilot.car.ford.mads import MadsCarState

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
TransmissionType = structs.CarParams.TransmissionType

# [FORD_ACC_FAULT_COLDSTART_20261220] Grace window (seconds from the first
# carState frame) for the PCM's post-ignition ACC self-test, which reports
# CcStat_D_Actl=1 (Denied) until ~13.5 s after boot on Explorer MK6.
ACC_FAULT_COLDSTART_GRACE_SEC = 20.0


class CarState(CarStateBase, MadsCarState):
  # [FORD_ACC_FAULT_COLDSTART_20261220] cold-start accFaulted debounce state
  _acc_fault_grace_until: float | None = None
  _acc_available_seen: bool = False

  def __init__(self, CP, CP_SP):
    CarStateBase.__init__(self, CP, CP_SP)
    MadsCarState.__init__(self, CP, CP_SP)

    can_define = CANDefine(DBC[CP.carFingerprint][Bus.pt])

    if CP.transmissionType == TransmissionType.automatic:
      self.shifter_values = can_define.dv["TransGearData"]["GearLvrPos_D_Actl"]

    self.distance_button = 0
    self.lc_button = 0

    # [APA port] Active Park Assist state — only populated when FordFlags.APA is set
    self.apa_handshake = 0   # SAPPAngleControlStat1: 0=Closed, 1=Open, 2=Active, 3=Fault
    self.apa_sys_stat = 0    # ApaSys_D_Stat: 0=Null, 1=Off, 2=On, 3=Overspeed, 4=ApaCancelled, 5=NotAccessible, 6=Finished, 7=Faulty
    self.apa_angle_stat = 0  # EPASExtAngleStatReq: 0=NoRequest, 1=Request

  def update(self, can_parsers) -> tuple[structs.CarState, structs.CarStateSP]:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    ret = structs.CarState()
    ret_sp = structs.CarStateSP()

    self.vehicle_sensors_valid = cp.vl["ParkAid_Data"]["ExtSteeringAngleReq2"] < 32766

    # car speed
    ret.vEgoRaw = cp.vl["BrakeSysFeatures"]["Veh_V_ActlBrk"] * CV.KPH_TO_MS
    ret.vEgo, ret.aEgo = self.update_speed_kf(ret.vEgoRaw)
    ret.yawRate = cp.vl["Yaw_Data_FD1"]["VehYaw_W_Actl"]
    ret.standstill = cp.vl["DesiredTorqBrk"]["VehStop_D_Stat"] == 1

    # gas pedal
    ret.gasPressed = cp.vl["EngVehicleSpThrottle"]["ApedPos_Pc_ActlArb"] / 100. > 1e-6

    # brake pedal
    ret.brakePressed = cp.vl["EngBrakeData"]["BpedDrvAppl_D_Actl"] == 2
    ret.parkingBrake = cp.vl["DesiredTorqBrk"]["PrkBrkStatus"] in (1, 2)

    # steering wheel
    ret.steeringAngleDeg = cp.vl["ParkAid_Data"]["ExtSteeringAngleReq2"]
    ret.steeringTorque = cp.vl["EPAS_INFO"]["SteeringColumnTorque"]
    ret.steeringPressed = self.update_steering_pressed(
      abs(ret.steeringTorque) > CarControllerParams.STEER_DRIVER_ALLOWANCE,
      5,
    )
    ret.steerFaultTemporary = cp.vl["EPAS_INFO"]["EPAS_Failure"] == 1
    ret.steerFaultPermanent = cp.vl["EPAS_INFO"]["EPAS_Failure"] in (2, 3)
    ret.espDisabled = cp.vl["Cluster_Info1_FD1"]["DrvSlipCtlMde_D_Rq"] != 0

    if self.CP.flags & FordFlags.CANFD:
      ret.steerFaultTemporary |= (
        cp.vl["Lane_Assist_Data3_FD1"]["LatCtlSte_D_Stat"] not in (1, 2, 3)
      )

    # cruise state
    is_metric = (
      cp.vl["INSTRUMENT_PANEL"]["METRIC_UNITS"] == 1
      if not self.CP.flags & FordFlags.CANFD
      else False
    )

    ret.cruiseState.speed = cp.vl["EngBrakeData"]["Veh_V_DsplyCcSet"] * (
      CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS
    )
    ret.cruiseState.speedCluster = ret.cruiseState.speed
    ret.cruiseState.enabled = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (4, 5)
    ret.cruiseState.available = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (3, 4, 5)
    ret.cruiseState.nonAdaptive = cp.vl["Cluster_Info1_FD1"]["AccEnbl_B_RqDrv"] == 0
    ret.cruiseState.standstill = cp.vl["EngBrakeData"]["AccStopMde_D_Rq"] == 3
    # [FORD_ACC_FAULT_COLDSTART_20261220] The PCM reports CcStat_D_Actl=1 (Denied)
    # while its ACC self-test runs right after ignition (measured ~2.2-13.5 s from
    # boot). That is not a fault: mask it until ACC has been seen available once,
    # or until the cold-start grace window expires so a real fault still surfaces.
    if ret.cruiseState.available:
      self._acc_available_seen = True
    now = time.monotonic()
    if self._acc_fault_grace_until is None:
      self._acc_fault_grace_until = now + ACC_FAULT_COLDSTART_GRACE_SEC
    ret.accFaulted = cp.vl["EngBrakeData"]["CcStat_D_Actl"] in (1, 2) and (
      self._acc_available_seen or now >= self._acc_fault_grace_until
    )

    if not self.CP.openpilotLongitudinalControl:
      ret.accFaulted = (
        ret.accFaulted
        or cp_cam.vl["ACCDATA"]["CmbbDeny_B_Actl"] == 1
      )
    
    if self.CP.transmissionType == TransmissionType.automatic:
      if (cp.vl["TransGearData"]["GearLvrPos_D_Actl"] in (3, 4, 5)):
        ret.gearShifter = GearShifter.drive
      elif (cp.vl["TransGearData"]["GearLvrPos_D_Actl"] == 1):
        ret.gearShifter = GearShifter.reverse
    elif self.CP.transmissionType == TransmissionType.manual:
      ret.deprecated.clutchPressed = cp.vl["Engine_Clutch_Data"]["CluPdlPos_Pc_Meas"] > 0
      if bool(cp.vl["BCM_Lamp_Stat_FD1"]["RvrseLghtOn_B_Stat"]):
        ret.gearShifter = GearShifter.reverse
      else:
        ret.gearShifter = GearShifter.drive

    # safety
    ret.stockFcw = bool(cp_cam.vl["ACCDATA_3"]["FcwVisblWarn_B_Rq"])
    ret.stockAeb = bool(cp_cam.vl["ACCDATA_2"]["CmbbBrkDecel_B_Rq"])

    # button presses
    ret.leftBlinker = cp.vl["Steering_Data_FD1"]["TurnLghtSwtch_D_Stat"] == 1
    ret.rightBlinker = cp.vl["Steering_Data_FD1"]["TurnLghtSwtch_D_Stat"] == 2
    ret.genericToggle = bool(
      cp.vl["Steering_Data_FD1"]["TjaButtnOnOffPress"]
    )

    prev_distance_button = self.distance_button
    prev_lc_button = self.lc_button

    self.distance_button = cp.vl["Steering_Data_FD1"]["AccButtnGapTogglePress"]
    self.lc_button = bool(
      cp.vl["Steering_Data_FD1"]["TjaButtnOnOffPress"]
    )

    # lock info
    ret.doorOpen = any([
      cp.vl["BodyInfo_3_FD1"]["DrStatDrv_B_Actl"],
      cp.vl["BodyInfo_3_FD1"]["DrStatPsngr_B_Actl"],
      cp.vl["BodyInfo_3_FD1"]["DrStatRl_B_Actl"],
      cp.vl["BodyInfo_3_FD1"]["DrStatRr_B_Actl"],
    ])

    ret.seatbeltUnlatched = (
      cp.vl["RCMStatusMessage2_FD1"]["FirstRowBuckleDriver"] == 2
    )

    # blindspot sensors
    if self.CP.flags & FordFlags.HAS_BSM:
      cp_bsm = cp_cam if self.CP.flags & FordFlags.CANFD else cp

      ret.leftBlindspot = (
        cp_bsm.vl["Side_Detect_L_Stat"]["SodDetctLeft_D_Stat"] != 0
      )
      ret.rightBlindspot = (
        cp_bsm.vl["Side_Detect_R_Stat"]["SodDetctRight_D_Stat"] != 0
      )

      try:
        import os as _ao_os

        _l_zone = int(cp_bsm.vl["Side_Detect_L_Stat"]["CtaAlrtLeft2_D_Stat"])
        _r_zone = int(cp_bsm.vl["Side_Detect_R_Stat"]["CtaAlrtRight2_D_Stat"])

        _l_sns = int(cp_bsm.vl["Side_Detect_L_Stat"]["CtaSnsLeft_D_Stat"])
        _r_sns = int(cp_bsm.vl["Side_Detect_R_Stat"]["CtaSnsRight_D_Stat"])

        _l_fault = 1 if (_l_sns != 0 or _l_zone > 4) else 0
        _r_fault = 1 if (_r_sns != 0 or _r_zone > 4) else 0

        if _l_zone > 4:
          _l_zone = 4
        if _r_zone > 4:
          _r_zone = 4

        _zone_val = _l_zone * 100 + _r_zone
        _fault_val = _l_fault * 10 + _r_fault

        _cache = getattr(self, "_ao_bsm_cache", None)
        if _cache != (_zone_val, _fault_val):
          self._ao_bsm_cache = (_zone_val, _fault_val)

          for _k, _v in (
            ("AOBsmZone", "%d" % _zone_val),
            ("AOBsmFault", "%d" % _fault_val),
          ):
            for _d in ("/dev/shm/params", "/data/params/d"):
              try:
                with open(_ao_os.path.join(_d, _k), "w") as _f:
                  _f.write(_v)
                break
              except Exception:
                continue
      except Exception:
        pass

    # [APA port] Active Park Assist state (ported from branch `apa`).
    # Our ParkAid_Data is a real RX frame on the main bus (already read above for
    # ExtSteeringAngleReq2), so no extra parser entry / ignore_alive is needed.
    if self.CP.flags & FordFlags.APA:
      self.apa_handshake = cp.vl["EPAS_INFO"]["SAPPAngleControlStat1"]
      self.apa_sys_stat = cp.vl["ParkAid_Data"]["ApaSys_D_Stat"]
      self.apa_angle_stat = cp.vl["ParkAid_Data"]["EPASExtAngleStatReq"]

    self.buttons_stock_values = cp.vl["Steering_Data_FD1"]
    self.acc_tja_status_stock_values = cp_cam.vl["ACCDATA_3"]
    self.lkas_status_stock_values = cp_cam.vl["IPMA_Data"]

    MadsCarState.update_mads(self, ret, can_parsers)

    ret.buttonEvents = [
      *create_button_events(
        self.distance_button,
        prev_distance_button,
        {1: ButtonType.gapAdjustCruise},
      ),
      *create_button_events(
        self.lc_button,
        prev_lc_button,
        {1: ButtonType.lkas},
      ),
    ]

    return ret, ret_sp

  @staticmethod
  def get_can_parsers(CP, CP_SP):
    return {
      Bus.pt: CANParser(
        DBC[CP.carFingerprint][Bus.pt],
        [],
        CanBus(CP).main,
      ),
      Bus.cam: CANParser(
        DBC[CP.carFingerprint][Bus.pt],
        [],
        CanBus(CP).camera,
      ),
    }
