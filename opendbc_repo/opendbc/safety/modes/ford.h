#ifndef SAFETY_MODES_FORD_H
#define SAFETY_MODES_FORD_H

#include "opendbc/safety/declarations.h"

// Safety-relevant CAN messages for Ford vehicles.
#define FORD_EngBrakeData          0x165U   // RX from PCM, for driver brake pedal and cruise state
#define FORD_EngVehicleSpThrottle  0x204U   // RX from PCM, for driver throttle input
#define FORD_DesiredTorqBrk        0x213U   // RX from ABS, for standstill state
#define FORD_BrakeSysFeatures      0x415U   // RX from ABS, for vehicle speed
#define FORD_EngVehicleSpThrottle2 0x202U   // RX from PCM, for second vehicle speed
#define FORD_Yaw_Data_FD1          0x91U    // RX from RCM, for yaw rate
#define FORD_Steering_Data_FD1     0x083U   // TX by OP, various driver switches and LKAS/CC buttons
#define FORD_ACCDATA               0x186U   // TX by OP, ACC controls
#define FORD_ACCDATA_3             0x18AU   // TX by OP, ACC/TJA user interface
#define FORD_Lane_Assist_Data1     0x3CAU   // TX by OP, Lane Keep Assist
#define FORD_LateralMotionControl  0x3D3U   // TX by OP, Lateral Control message
#define FORD_LateralMotionControl2 0x3D6U   // TX by OP, alternate Lateral Control message
#define FORD_IPMA_Data             0x3D8U   // TX by OP, IPMA and LKAS user interface
#define FORD_ParkAid_Data          0x3A8U   // [APA port] TX by OP, APA steering angle request (main bus on this device)

// CAN bus numbers.
#define FORD_MAIN_BUS 0U

static uint8_t ford_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cnt
    cnt = (msg->data[2] >> 2) & 0xFU;
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYaw_No_Cnt
    cnt = msg->data[5];
  }
  return cnt;
}

static uint32_t ford_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cs
    chksum = msg->data[3];
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYawW_No_Cs
    chksum = msg->data[4];
  }
  return chksum;
}

static uint32_t ford_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    chksum += msg->data[0] + msg->data[1];  // Veh_V_ActlBrk
    chksum += msg->data[2] >> 6;                    // VehVActlBrk_D_Qf
    chksum += (msg->data[2] >> 2) & 0xFU;           // VehVActlBrk_No_Cnt
    chksum = 0xFFU - chksum;
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    chksum += msg->data[0] + msg->data[1];  // VehRol_W_Actl
    chksum += msg->data[2] + msg->data[3];  // VehYaw_W_Actl
    chksum += msg->data[5];                         // VehRollYaw_No_Cnt
    chksum += msg->data[6] >> 6;                    // VehRolWActl_D_Qf
    chksum += (msg->data[6] >> 4) & 0x3U;           // VehYawWActl_D_Qf
    chksum = 0xFFU - chksum;
  }
  return chksum;
}

static bool ford_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == FORD_BrakeSysFeatures) {
    valid = (msg->data[2] >> 6) == 0x3U;           // VehVActlBrk_D_Qf
  }
  if (msg->addr == FORD_EngVehicleSpThrottle2) {
    valid = ((msg->data[4] >> 5) & 0x3U) == 0x3U;  // VehVActlEng_D_Qf
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    valid = ((msg->data[6] >> 4) & 0x3U) == 0x3U;  // VehYawWActl_D_Qf
  }
  return valid;
}

#define FORD_INACTIVE_CURVATURE 1000
#define FORD_INACTIVE_CURVATURE_RATE 4096U
#define FORD_INACTIVE_PATH_OFFSET 512U
#define FORD_INACTIVE_PATH_ANGLE 1000U

#define FORD_CANFD_INACTIVE_CURVATURE_RATE 1024U

// BluePilot-style path-angle (angle mode) support.  openpilot sends path_angle in the same
// LMC frame as curvature: curvature mode only needs a small trim (+/-0.25 rad), while angle
// mode uses path_angle as the steering actuator and may swing over the full DBC range
// (+0.5235 / -0.5 rad).  Angle mode is only allowed when openpilot flags it in
// Lane_Assist_Data1 and reports a shadow curvature that is checked against the measured
// curvature (see ford_shadow_curvature_error_check).
#define FORD_PATH_ANGLE_MIN -0.25f
#define FORD_PATH_ANGLE_MAX 0.25f
#define FORD_DBC_PATH_ANGLE_MIN -0.5f
#define FORD_DBC_PATH_ANGLE_MAX 0.5235f
#define FORD_BP_SHADOW_MAX_ANGLE_ERROR 400   // 0.008 1/m in curvature CAN units (50000 per 1/m)

// Rate table mirrors the openpilot path-angle slew (0.055 / 0.0425 / 0.009 rad per 20 Hz call,
// scaled 0.95 in openpilot) with the usual safety margin (+1 CAN unit, speed fudged down 1 m/s).
static const AngleSteeringLimits FORD_PATH_ANGLE_LIMITS = {
  .max_angle = 1047,               // 0.5235 rad * 2000
  .angle_deg_to_can = 2000.0f,     // 1 / 0.0005 rad per CAN unit
  .angle_rate_up_lookup = {
    .x = {10.0f, 15.0f, 25.0f},
    .y = {0.0561f, 0.04335f, 0.00918f}
  },
  .angle_rate_down_lookup = {
    .x = {10.0f, 15.0f, 25.0f},
    .y = {0.0561f, 0.04335f, 0.00918f}
  },
  .frequency = 20U,
};

static const CurvatureSteeringLimits FORD_STEERING_LIMITS = {
  .max_curvature = 1000,              // 0.02 rad/m * curvature_to_can
  .curvature_to_can = 50000.0f,       // CAN units per rad/m
  .frequency = 20,                    // Hz
  .max_curvature_error = 100,         // 0.002 rad/m * curvature_to_can
  .curvature_error_min_speed = 10.0f,  // m/s
  .max_steer_power = 0,               // disabled, Ford has no steed power signal
};

static void ford_rx_hook(const CANPacket_t *msg) {
  // Update in motion state from standstill signal
  if (msg_matches(msg, FORD_DesiredTorqBrk, FORD_MAIN_BUS)) {
    // Signal: VehStop_D_Stat
    safety.vehicle_moving = ((msg->data[3] >> 3) & 0x3U) != 1U;
  }

  // Update vehicle speed
  if (msg_matches(msg, FORD_BrakeSysFeatures, FORD_MAIN_BUS)) {
    // Signal: Veh_V_ActlBrk
    UPDATE_VEHICLE_SPEED((float)GET_BYTES_BE(msg, 0, 2) * 0.01f * KPH_TO_MS);
  }

  // Check vehicle speed against a second source
  if (msg_matches(msg, FORD_EngVehicleSpThrottle2, FORD_MAIN_BUS)) {
    // Disable controls if speeds from ABS and PCM ECUs are too far apart.
    // Signal: Veh_V_ActlEng
    float filtered_pcm_speed = (float)GET_BYTES_BE(msg, 6, 2) * 0.01f * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED_2(filtered_pcm_speed);
  }

  // Update vehicle yaw rate
  if (msg_matches(msg, FORD_Yaw_Data_FD1, FORD_MAIN_BUS)) {
    // FIXME: safety can receive yaw before new vehicle speed, it should recompute meas on either received
    // Signal: VehYaw_W_Actl
    // TODO: we should use the speed which results in the closest angle measurement to the desired angle
    float ford_yaw_rate = ((float)GET_BYTES_BE(msg, 2, 2) * 0.0002f) - 6.5f;
    float current_curvature = ford_yaw_rate / safety_max_float(vehicle_speed_ms(safety.vehicle_speed.values[0]), 0.1f);
    // convert current curvature into units on CAN for comparison with desired curvature
    update_sample(&safety.curvature_state.meas, ROUND(current_curvature * FORD_STEERING_LIMITS.curvature_to_can));
  }

  // Update gas pedal
  if (msg_matches(msg, FORD_EngVehicleSpThrottle, FORD_MAIN_BUS)) {
    // Pedal position: (0.1 * val) in percent
    // Signal: ApedPos_Pc_ActlArb
    safety.gas_pressed = (GET_BYTES_BE(msg, 0, 2) & 0x3FFU) > 0U;
  }

  // Update brake pedal and cruise state
  if (msg_matches(msg, FORD_EngBrakeData, FORD_MAIN_BUS)) {
    // Signal: BpedDrvAppl_D_Actl
    safety.brake_pressed = ((msg->data[0] >> 4) & 0x3U) == 2U;

    // Signal: CcStat_D_Actl
    uint8_t cruise_state = msg->data[1] & 0x07U;
    bool cruise_engaged = (cruise_state == 4U) || (cruise_state == 5U);
    pcm_cruise_check(cruise_engaged);
    safety.acc_main_on = (cruise_state == 3U) || cruise_engaged;
  }

  if (msg_matches(msg, FORD_Steering_Data_FD1, FORD_MAIN_BUS)) {
    safety.mads_button_press = GET_BIT(msg, 40U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
  }
}

// Path-angle rate limit and enable checks.  The reference advances toward the request at
// the allowed rate every frame, so a transient overshoot is rate-limited (blocked) instead
// of locking lateral control out until the command returns to zero, while a persistent
// jump is still only accepted at the rate limit.
static bool path_angle_cmd_checks(int desired_path_angle, bool steer_control_enabled, const AngleSteeringLimits limits) {
  bool violation = false;
  const bool controls_allowed = safety.controls_allowed || safety.controls_allowed_lateral;
  const int target = safety_clamp_int(desired_path_angle, -limits.max_angle, limits.max_angle);

  if (controls_allowed && steer_control_enabled) {
    const float fudged_speed = vehicle_speed_ms(safety.vehicle_speed.min) - 1.0f;
    const int delta_up = limit_to_can(safety_interpolate(limits.angle_rate_up_lookup, fudged_speed), limits.angle_deg_to_can, 1.0f);
    const int delta_down = limit_to_can(safety_interpolate(limits.angle_rate_down_lookup, fudged_speed), limits.angle_deg_to_can, 1.0f);

    const int highest = safety.desired_path_angle_last + ((safety.desired_path_angle_last > 0) ? delta_up : delta_down);
    const int lowest = safety.desired_path_angle_last - ((safety.desired_path_angle_last >= 0) ? delta_down : delta_up);
    violation = safety_max_limit_check(desired_path_angle, highest, lowest);

    if (!violation) {
      safety.desired_path_angle_last = target;
    } else if (target > safety.desired_path_angle_last) {
      safety.desired_path_angle_last = safety_min_int(safety.desired_path_angle_last + delta_up, target);
    } else {
      safety.desired_path_angle_last = safety_max_int(safety.desired_path_angle_last - delta_down, target);
    }
  } else {
    safety.desired_path_angle_last = 0;
  }

  // path angle must be zero while not steering or when controls are not allowed
  if (!steer_control_enabled && (desired_path_angle != 0)) {
    violation = true;
  }
  if (!controls_allowed && steer_control_enabled) {
    violation = true;
  }
  if (!controls_allowed || !steer_control_enabled) {
    safety.desired_path_angle_last = 0;
  }

  return violation;
}

// Angle mode has no direct path-angle measurement to compare against, so openpilot reports the
// total commanded curvature it derived the path angle from (shadow curvature) and safety bounds
// it against the measured curvature, like BluePilot bp-7.0.
static bool ford_shadow_curvature_error_check(int shadow_curvature_can, bool steer_control_enabled) {
  bool violation = false;
  if (steer_control_enabled &&
      (vehicle_speed_ms(safety.vehicle_speed.values[0]) > FORD_STEERING_LIMITS.curvature_error_min_speed)) {
    const int lowest_allowed = safety.curvature_state.meas.min - FORD_BP_SHADOW_MAX_ANGLE_ERROR - 1;
    const int highest_allowed = safety.curvature_state.meas.max + FORD_BP_SHADOW_MAX_ANGLE_ERROR + 1;
    violation = safety_max_limit_check(shadow_curvature_can, highest_allowed, lowest_allowed);
  }
  return violation;
}

static bool ford_tx_hook(const CANPacket_t *msg) {
  const LongitudinalLimits FORD_LONG_LIMITS = {
    // acceleration cmd limits (used for brakes)
    // Signal: AccBrkTot_A_Rq
    .max_accel = 5641,       //  1.9999 m/s^s
    .min_accel = 4231,       // -3.4991 m/s^2
    .inactive_accel = 5128,  // -0.0008 m/s^2

    // gas cmd limits
    // Signal: AccPrpl_A_Rq & AccPrpl_A_Pred
    .max_gas = 700,          //  2.0 m/s^2
    .min_gas = 450,          // -0.5 m/s^2
    .inactive_gas = 0,       // -5.0 m/s^2
  };

  bool tx = true;

  // Safety check for ACCDATA accel and brake requests
  if (msg->addr == FORD_ACCDATA) {
    // Signal: AccPrpl_A_Rq
    uint32_t gas = GET_BYTES_BE(msg, 6, 2) & 0x3FFU;
    // Signal: AccPrpl_A_Pred
    uint32_t gas_pred = GET_BYTES_BE(msg, 2, 2) & 0x3FFU;
    // Signal: AccBrkTot_A_Rq
    uint32_t accel = GET_BYTES_BE(msg, 0, 2) & 0x1FFFU;
    // Signal: CmbbDeny_B_Actl
    bool cmbb_deny = GET_BIT(msg, 37U);

    // Signal: AccBrkPrchg_B_Rq & AccBrkDecel_B_Rq
    bool brake_actuation = GET_BIT(msg, 54U) || GET_BIT(msg, 55U);

    const bool accel_violation = longitudinal_accel_checks((int)accel, FORD_LONG_LIMITS);
    const bool gas_violation = longitudinal_gas_checks((int)gas, FORD_LONG_LIMITS);
    const bool gas_pred_violation = longitudinal_gas_checks((int)gas_pred, FORD_LONG_LIMITS);
    const bool brake_violation = !get_longitudinal_allowed() && brake_actuation;

    // Safety check for stock AEB: do not prevent stock AEB actuation
    bool violation = accel_violation || gas_violation || gas_pred_violation || cmbb_deny || brake_violation;

    if (violation) {
      tx = false;
    }
  }

  // Safety check for Steering_Data_FD1 button signals
  // Note: Many other signals in this message are not relevant to safety (e.g. blinkers, wiper switches, high beam)
  // which we passthru in OP.
  if (msg->addr == FORD_Steering_Data_FD1) {
    // Violation if resume button is pressed while controls not allowed, or
    // if cancel button is pressed when cruise isn't engaged.
    const bool cancel_violation = GET_BIT(msg, 8U) && !safety.cruise_engaged_prev;   // Signal: CcAslButtnCnclPress (cancel)
    const bool resume_violation = GET_BIT(msg, 25U) && !safety.controls_allowed;     // Signal: CcAsllButtnResPress (resume)
    // BluePilot ICBM P0F: ICBM's set-speed presses only while controls are allowed
    const bool set_inc_violation = GET_BIT(msg, 27U) && !safety.controls_allowed;    // Signal: CcAslButtnSetIncPress (set +)
    const bool set_dec_violation = GET_BIT(msg, 28U) && !safety.controls_allowed;    // Signal: CcAslButtnSetDecPress (set -)
    bool violation = cancel_violation || resume_violation || set_inc_violation || set_dec_violation;

    if (violation) {
      tx = false;
    }
  }

  // Safety check for Lane_Assist_Data1 action
  if (msg->addr == FORD_Lane_Assist_Data1) {
    // Do not allow steering using Lane_Assist_Data1 (Lane-Departure Aid).
    // This message must be sent for Lane Centering to work, and can include
    // values such as the steering angle or lane curvature for debugging,
    // but the action (LkaActvStats_D2_Req) must be set to zero.
    uint8_t action = msg->data[0] >> 5;
    if (action != 0U) {
      tx = false;
    }

    // Angle-mode flag + shadow curvature packed into Lane_Assist_Data1 bits with no DBC
    // signal mapped to them (byte 4 bit 0, bytes 5-6; see fordcan.create_lka_msg).
    safety.angle_mode_engaged = (msg->data[4] & 0x1U) != 0U;
    safety.shadow_curvature_raw = (int16_t)(((uint16_t)msg->data[5] << 8) | (uint16_t)msg->data[6]);
  }

  // Safety check for LateralMotionControl action
  if (msg->addr == FORD_LateralMotionControl) {
    // Signal: LatCtl_D_Rq
    bool steer_control_enabled = ((msg->data[4] >> 2) & 0x7U) != 0U;
    uint32_t raw_curvature = GET_BYTES_BE(msg, 0, 2) >> 5;
    unsigned int raw_curvature_rate = GET_BYTES_BE(msg, 1, 2) & 0x1FFFU;
    uint32_t raw_path_angle = GET_BYTES_BE(msg, 3, 2) >> 5;
    uint32_t raw_path_offset = GET_BYTES_BE(msg, 5, 2) >> 6;

    // curvature rate and path offset are not used by openpilot and stay at their sentinels
    bool violation = (raw_curvature_rate != FORD_INACTIVE_CURVATURE_RATE) || (raw_path_offset != FORD_INACTIVE_PATH_OFFSET);

    const bool angle_mode = safety.angle_mode_engaged;

    // Check angle error and steer_control_enabled.  In angle mode the curvature signal is
    // only the residual (1 - alpha) share of the command, so the measured-curvature error
    // band does not apply; the shadow curvature check below covers the total command.
    int desired_curvature = from_offset(raw_curvature, FORD_INACTIVE_CURVATURE);  // /FORD_STEERING_LIMITS.curvature_to_can to get real curvature
    const bool curvature_violation = steer_curvature_cmd_checks_ex(desired_curvature, 0, steer_control_enabled,
                                                                   FORD_STEERING_LIMITS, !angle_mode);
    violation = violation || curvature_violation;

    // Path angle: bounded value and rate limit, tight +/-0.25 rad unless angle mode is flagged
    int desired_path_angle = from_offset(raw_path_angle, FORD_INACTIVE_PATH_ANGLE);
    const float path_angle_min_phys = angle_mode ? FORD_DBC_PATH_ANGLE_MIN : FORD_PATH_ANGLE_MIN;
    const float path_angle_max_phys = angle_mode ? FORD_DBC_PATH_ANGLE_MAX : FORD_PATH_ANGLE_MAX;
    const int path_angle_min_can = (int)(path_angle_min_phys * FORD_PATH_ANGLE_LIMITS.angle_deg_to_can);
    const int path_angle_max_can = (int)(path_angle_max_phys * FORD_PATH_ANGLE_LIMITS.angle_deg_to_can);
    violation = violation || safety_max_limit_check(desired_path_angle, path_angle_max_can, path_angle_min_can);
    violation = violation || path_angle_cmd_checks(desired_path_angle, steer_control_enabled, FORD_PATH_ANGLE_LIMITS);

    if (angle_mode && steer_control_enabled) {
      const int shadow_curvature_can = (int)((float)safety.shadow_curvature_raw * 0.05f);
      violation = violation || ford_shadow_curvature_error_check(shadow_curvature_can, steer_control_enabled);
    }

    if (violation) {
      tx = false;
    }
  }

  // Safety check for LateralMotionControl2 action
  if (msg->addr == FORD_LateralMotionControl2) {
    // Signal: LatCtl_D2_Rq
    bool steer_control_enabled = ((msg->data[0] >> 4) & 0x7U) != 0U;
    uint32_t raw_curvature = GET_BYTES_BE(msg, 2, 2) >> 5;
    uint32_t raw_curvature_rate = GET_BYTES_BE(msg, 6, 2) >> 5;
    uint32_t raw_path_angle = (GET_BYTES_BE(msg, 3, 2) >> 2) & 0x7FFU;
    unsigned int raw_path_offset = GET_BYTES_BE(msg, 4, 2) & 0x3FFU;

    // curvature rate and path offset are not used by openpilot and stay at their sentinels
    bool violation = (raw_curvature_rate != FORD_CANFD_INACTIVE_CURVATURE_RATE) || (raw_path_offset != FORD_INACTIVE_PATH_OFFSET);

    const bool angle_mode = safety.angle_mode_engaged;

    // Check angle error and steer_control_enabled (see LMC handler for the angle-mode rule)
    int desired_curvature = from_offset(raw_curvature, FORD_INACTIVE_CURVATURE);  // /FORD_STEERING_LIMITS.curvature_to_can to get real curvature
    const bool curvature_violation = steer_curvature_cmd_checks_ex(desired_curvature, 0, steer_control_enabled,
                                                                   FORD_STEERING_LIMITS, !angle_mode);
    violation = violation || curvature_violation;

    // Path angle: bounded value and rate limit, tight +/-0.25 rad unless angle mode is flagged
    int desired_path_angle = from_offset(raw_path_angle, FORD_INACTIVE_PATH_ANGLE);
    const float path_angle_min_phys = angle_mode ? FORD_DBC_PATH_ANGLE_MIN : FORD_PATH_ANGLE_MIN;
    const float path_angle_max_phys = angle_mode ? FORD_DBC_PATH_ANGLE_MAX : FORD_PATH_ANGLE_MAX;
    const int path_angle_min_can = (int)(path_angle_min_phys * FORD_PATH_ANGLE_LIMITS.angle_deg_to_can);
    const int path_angle_max_can = (int)(path_angle_max_phys * FORD_PATH_ANGLE_LIMITS.angle_deg_to_can);
    violation = violation || safety_max_limit_check(desired_path_angle, path_angle_max_can, path_angle_min_can);
    violation = violation || path_angle_cmd_checks(desired_path_angle, steer_control_enabled, FORD_PATH_ANGLE_LIMITS);

    if (angle_mode && steer_control_enabled) {
      const int shadow_curvature_can = (int)((float)safety.shadow_curvature_raw * 0.05f);
      violation = violation || ford_shadow_curvature_error_check(shadow_curvature_can, steer_control_enabled);
    }

    if (violation) {
      tx = false;
    }
  }

  return tx;
}

static safety_config ford_init(uint16_t param) {
  // warning: quality flags are not yet checked in openpilot's CAN parser,
  // this may be the cause of blocked messages
  static const RxCheck ford_rx_checks[] = {
    {.msg = {{FORD_BrakeSysFeatures, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}},
    // FORD_EngVehicleSpThrottle2 has a counter that either randomly skips or by 2, likely ECU bug
    // Some hybrid models also experience a bug where this checksum mismatches for one or two frames under heavy acceleration with ACC
    // It has been confirmed that the Bronco Sport's camera only disallows ACC for bad quality flags, not counters or checksums, so we match that
    {.msg = {{FORD_EngVehicleSpThrottle2, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_Yaw_Data_FD1, 0, 8, 100U, .max_counter = 255U}, { 0 }, { 0 }}},
    // These messages have no counter or checksum
    {.msg = {{FORD_EngBrakeData, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_EngVehicleSpThrottle, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_DesiredTorqBrk, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{FORD_Steering_Data_FD1, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  #define FORD_COMMON_TX_MSGS \
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false}, \
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false}, \
    {FORD_ACCDATA_3, 0, 8, .check_relay = true},          \
    {FORD_Lane_Assist_Data1, 0, 8, .check_relay = true},  \
    {FORD_IPMA_Data, 0, 8, .check_relay = true},          \

#ifdef ALLOW_DEBUG
  static const CanMsg FORD_CANFD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };
#endif

  static const CanMsg FORD_CANFD_STOCK_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };

  static const CanMsg FORD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl, 0, 8, .check_relay = true},
  };

  // [APA port] Active Park Assist TX whitelist, ported from
  // RAINNY4114/opendbc-sunnypilot branch `apa`. Upstream sends ParkAid_Data on
  // the camera bus (2); on this device 0x3A8 lives on the MAIN bus (0) —
  // carstate reads ParkAid_Data from Bus.pt / CanBus.main — so TX on bus 0.
  static const CanMsg FORD_APA_TX_MSGS[] = {
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false},
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false},
    {FORD_ACCDATA_3, 0, 8, .check_relay = true},
    {FORD_IPMA_Data, 0, 8, .check_relay = true},
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_ParkAid_Data, 0, 8, .check_relay = true},
  };

  const uint16_t FORD_PARAM_CANFD = 2;
  const uint16_t FORD_PARAM_APA = 4;
  const bool ford_canfd = GET_FLAG(param, FORD_PARAM_CANFD);
  const bool ford_apa = GET_FLAG(param, FORD_PARAM_APA);

  safety_config ret;
  if (ford_apa) {
    ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_APA_TX_MSGS);
  } else if (ford_canfd) {
    ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_STOCK_TX_MSGS);
#ifdef ALLOW_DEBUG
    const uint16_t FORD_PARAM_LONGITUDINAL = 1;
    if (GET_FLAG(param, FORD_PARAM_LONGITUDINAL)) {
      ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_LONG_TX_MSGS);
    }
#endif
  } else {
    ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_LONG_TX_MSGS);
  }
  return ret;
}

static const safety_hooks ford_hooks = {
  .init = ford_init,
  .rx = ford_rx_hook,
  .tx = ford_tx_hook,
  .get_counter = ford_get_counter,
  .get_checksum = ford_get_checksum,
  .compute_checksum = ford_compute_checksum,
  .get_quality_flag_valid = ford_get_quality_flag_valid,
};

#endif  // SAFETY_MODES_FORD_H
