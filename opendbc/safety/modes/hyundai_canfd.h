#ifndef SAFETY_MODES_HYUNDAI_CANFD_H
#define SAFETY_MODES_HYUNDAI_CANFD_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/hyundai_common.h"

#define HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(bus) \
  {0x1CF, (bus), 8, .check_relay = false},  /* CRUISE_BUTTON */   \

#define HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x50,  (a_can), 16, .check_relay = (a_can) == 0},  /* LKAS */      \
  {0x2A4, (a_can), 24, .check_relay = (a_can) == 0},  /* CAM_0x2A4 */ \

#define HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(a_can, e_can) \
  HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(e_can)                        \
  {0x110, (a_can), 32, .check_relay = (a_can) == 0},  /* LKAS_ALT */  \
  {0x362, (a_can), 32, .check_relay = (a_can) == 0},  /* CAM_0x362 */ \

#define HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(e_can)  \
  {0x12A, (e_can), 16, .check_relay = (e_can) == 0},  /* LFA */            \
  {0x1E0, (e_can), 16, .check_relay = (e_can) == 0},  /* LFAHDA_CLUSTER */ \

#define HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(e_can, longitudinal) \
  {0x1A0, (e_can), 32, .check_relay = (longitudinal)},  /* SCC_CONTROL */ \

// *** Addresses checked in rx hook ***
// EV, ICE, HYBRID: ACCELERATOR (0x35), ACCELERATOR_BRAKE_ALT (0x100), ACCELERATOR_ALT (0x105)
#define HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                          \
  {.msg = {{0x35, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true},                  \
           {0x100, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true},                 \
           {0x105, (pt_bus), 32, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}}},               \
  {.msg = {{0x175, (pt_bus), 24, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xa0, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \
  {.msg = {{0xea, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(pt_bus)                                                                                            \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                       \
  {.msg = {{0x1cf, (pt_bus), 8, 50U, .ignore_checksum = true, .max_counter = 0xfU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

#define HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(pt_bus)                                                                                              \
  HYUNDAI_CANFD_COMMON_RX_CHECKS(pt_bus)                                                                                                         \
  {.msg = {{0x1aa, (pt_bus), 16, 50U, .ignore_checksum = true, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

// junpilot: Kia PV5 ACCELERATOR(0x35) counter steps by 2, so the counter check is skipped for it
#define HYUNDAI_CANFD_PV5_RX_CHECKS(pt_bus)                                                                                                     \
  {.msg = {{0x35, (pt_bus), 32, 100U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},                                     \
  {.msg = {{0x175, (pt_bus), 24, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},                                       \
  {.msg = {{0xa0, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},                                       \
  {.msg = {{0xea, (pt_bus), 24, 100U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},                                       \
  {.msg = {{0x1aa, (pt_bus), 16, 50U, .ignore_checksum = true, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},             \
  {.msg = {{0x10b, (pt_bus), 16, 25U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},           \
  {.msg = {{0x125, (pt_bus), 16, 100U, .ignore_checksum = true, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},              \

// SCC_CONTROL (from ADAS unit or camera)
#define HYUNDAI_CANFD_SCC_ADDR_CHECK(scc_bus)                                                                            \
  {.msg = {{0x1a0, (scc_bus), 32, 50U, .max_counter = 0xffU, .ignore_quality_flag = true}, { 0 }, { 0 }}},  \

static unsigned int hyundai_canfd_get_lka_addr(void) {
  return safety_setup.hyundai_canfd_lka_steer_msg_alt ? 0x110U : 0x50U;
}

static uint8_t hyundai_canfd_get_counter(const CANPacket_t *msg) {
  uint8_t ret = 0;
  if (GET_LEN(msg) == 8U) {
    ret = msg->data[1] >> 4;
  } else {
    ret = msg->data[2];
  }
  return ret;
}

static uint32_t hyundai_canfd_get_checksum(const CANPacket_t *msg) {
  uint32_t chksum = GET_BYTES_LE(msg, 0, 2);
  return chksum;
}

static void hyundai_canfd_rx_hook(const CANPacket_t *msg) {
  const unsigned pt_bus = safety_setup.hyundai_canfd_lka_steer_msg ? 1U : 0U;
  const unsigned int scc_bus = safety_setup.hyundai_camera_scc ? 2U : pt_bus;

  // driver torque
  if (msg_matches(msg, 0xeaU, pt_bus)) {
    int torque_driver_new = from_offset(GET_BYTES_LE(msg, 10, 2) & 0x1FFFU, 4095);
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // cruise buttons
  const unsigned int button_addr = safety_setup.hyundai_canfd_alt_buttons ? 0x1aaU : 0x1cfU;
  if (!safety_setup.hyundai_canfd_junpilot_pv5 && msg_matches(msg, button_addr, pt_bus)) {
    bool main_button = false;
    uint8_t cruise_button = 0U;
    if (msg_matches(msg, 0x1cfU, pt_bus)) {
      cruise_button = msg->data[2] & 0x7U;
      main_button = GET_BIT(msg, 19U);
    } else {
      cruise_button = (msg->data[4] >> 4) & 0x7U;
      main_button = GET_BIT(msg, 34U);
    }
    hyundai_common_cruise_buttons_check(cruise_button, main_button);
  }

  // junpilot (PV5, angle steering): measured steering angle, STEERING_SENSORS 0x125, 0.1 deg per bit
  if (safety_setup.hyundai_canfd_junpilot_pv5 && msg_matches(msg, 0x125U, pt_bus)) {
    update_sample(&safety.angle_meas, to_signed(GET_BYTES_LE(msg, 3, 2), 16));
  }

  // junpilot (PV5): cruise buttons live in CRUISE_BUTTONS_ALT2 (0x10B) byte 10 low nibble, not in 0x1AA
  // 1=RES_ACCEL, 2=SET_DECEL, 3=GAP_DIST, 8=cruise main toggle (confirmed on a real car)
  if (safety_setup.hyundai_canfd_junpilot_pv5 && msg_matches(msg, 0x10bU, pt_bus)) {
    const uint8_t pv5_btn = msg->data[10] & 0xFU;
    const uint8_t pv5_cruise_button = (pv5_btn <= 4U) ? pv5_btn : 0U;
    const uint8_t pv5_button_prev = safety.cruise_button_prev;
    hyundai_common_cruise_buttons_check(pv5_cruise_button, pv5_btn == 8U);
    if (safety_setup.hyundai_longitudinal) {
      const bool released = (pv5_cruise_button != pv5_button_prev) &&
                            ((pv5_button_prev == HYUNDAI_BTN_SET) || (pv5_button_prev == HYUNDAI_BTN_RESUME));
      // 크루즈 버튼(메인)을 떼도 순정처럼 바로 켬
      const bool main_released = (pv5_btn != 8U) && safety.junpilot_main_prev;
      if (main_released) {
        enter_controls();
      }
      if (released || main_released) {
        safety.junpilot_long_allowed = true;
        // 롱컨으로 켠 뒤에도 브레이크·급조향 해제 때 조향은 유지 (openpilot은 조향만 모드로 넘어감)
        safety.junpilot_lat_allowed = true;
      }
      if (pv5_cruise_button == HYUNDAI_BTN_CANCEL) {
        safety.junpilot_long_allowed = false;
        // 크루즈 일시정지/재개 버튼: 순정이 일시정지(4)일 때 누르면 순정이 다시 켜짐 → 뗄 때 오파도 다시 켬 (순정과 같게)
        if (pv5_button_prev != HYUNDAI_BTN_CANCEL) {
          safety.junpilot_ok_resume = (safety.junpilot_cam_mode == 4U);
        }
      } else if (pv5_button_prev == HYUNDAI_BTN_CANCEL) {
        if (safety.junpilot_ok_resume && !safety.brake_pressed) {
          enter_controls();
          safety.junpilot_long_allowed = true;
          safety.junpilot_lat_allowed = true;
        }
        safety.junpilot_ok_resume = false;
      } else {
        // no pause/resume button edge
      }
    }
    safety.junpilot_main_prev = (pv5_btn == 8U);
  }

  // junpilot (PV5): LFA button (CRUISE_BUTTONS_ALT2 0x10B, byte 10 bit 7) starts lateral-only control.
  // It is cleared by the heartbeat check when openpilot is not engaged, and by invalid rx checks.
  if (safety_setup.hyundai_canfd_junpilot_pv5 && msg_matches(msg, 0x10bU, pt_bus)) {
    const bool lfa_pressed = GET_BIT(msg, 87U);
    if (lfa_pressed && !safety.junpilot_lfa_pressed_prev) {
      safety.junpilot_lat_allowed = true;
    }
    safety.junpilot_lfa_pressed_prev = lfa_pressed;
  }

  // gas press, different for EV, hybrid, and ICE models
  if (msg_matches(msg, 0x35U, pt_bus) && safety_setup.hyundai_ev_gas_signal) {
    safety.gas_pressed = msg->data[5] != 0U;
  }
  if (msg_matches(msg, 0x105U, pt_bus) && safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = ((msg->data[12] >> 7) | msg->data[13] | (msg->data[14] & 1U)) != 0U;
  }
  if (msg_matches(msg, 0x100U, pt_bus) && !safety_setup.hyundai_ev_gas_signal && !safety_setup.hyundai_hybrid_gas_signal) {
    safety.gas_pressed = GET_BIT(msg, 176U);
  }

  // brake press
  if (msg_matches(msg, 0x175U, pt_bus)) {
    safety.brake_pressed = GET_BIT(msg, 81U);
    if (safety.brake_pressed) {
      safety.junpilot_long_allowed = false;
    }
  }

  // vehicle moving
  if (msg_matches(msg, 0xa0U, pt_bus)) {
    uint32_t fl = (GET_BYTES_LE(msg, 8, 2)) & 0x3FFFU;
    uint32_t fr = (GET_BYTES_LE(msg, 10, 2)) & 0x3FFFU;
    uint32_t rl = (GET_BYTES_LE(msg, 12, 2)) & 0x3FFFU;
    uint32_t rr = (GET_BYTES_LE(msg, 14, 2)) & 0x3FFFU;
    safety.vehicle_moving = (fl > HYUNDAI_STANDSTILL_THRSLD) || (fr > HYUNDAI_STANDSTILL_THRSLD) ||
                     (rl > HYUNDAI_STANDSTILL_THRSLD) || (rr > HYUNDAI_STANDSTILL_THRSLD);
    // junpilot (PV5, angle steering): vehicle speed for the vehicle-model angle limits (0.03125 km/h per bit)
    if (safety_setup.hyundai_canfd_junpilot_pv5) {
      const uint32_t wheel_sum = fl + fr + rl + rr;
      const float wheel_sum_f = (float)wheel_sum;
      UPDATE_VEHICLE_SPEED(wheel_sum_f / 4.0f * 0.03125f / 3.6f);
    }
  }

  // junpilot (PV5 longitudinal): remember the camera's requested accel (see tx hook passthrough)
  if (safety_setup.hyundai_canfd_junpilot_pv5 && safety_setup.hyundai_longitudinal && msg_matches(msg, 0x1a0U, 2U)) {
    safety.junpilot_cam_accel_a = from_offset(GET_BYTES_LE(msg, 16, 2) & 0x7FFU, 1023);
    safety.junpilot_cam_accel_b = from_offset(GET_BYTES_LE(msg, 17, 2) >> 4, 1023);
    safety.junpilot_cam_accel_valid = true;
    safety.junpilot_cam_mode = (msg->data[8] >> 4) & 0x7U;
    safety.junpilot_cam_standstill = GET_BIT(msg, 76U);
  }

  // cruise state
  if (!safety_setup.hyundai_longitudinal && msg_matches(msg, 0x1a0U, scc_bus)) {
    // 1=enabled, 2=driver override
    uint8_t cruise_status = (msg->data[8] >> 4) & 0x7U;
    bool cruise_engaged = (cruise_status == 1U) || (cruise_status == 2U);
    hyundai_common_cruise_state_check(cruise_engaged);
    // junpilot (PV5): once stock cruise legitimately allows controls, keep steering after brake/cancel (lateral-only)
    if (safety_setup.hyundai_canfd_junpilot_pv5 && cruise_engaged && safety.controls_allowed) {
      safety.junpilot_lat_allowed = true;
    }
  }
}

static bool hyundai_canfd_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits HYUNDAI_CANFD_STEERING_LIMITS = {
    .max_torque = 270,
    .max_rt_delta = 112,
    .max_rate_up = 2,
    .max_rate_down = 3,
    .driver_torque_allowance = 250,
    .driver_torque_multiplier = 2,
    .type = TorqueDriverLimited,

    // the EPS faults when the steering angle is above a certain threshold for too long. to prevent this,
    // we allow setting torque actuation bit to 0 while maintaining the requested torque value for two consecutive frames
    .min_valid_request_frames = 89,
    .max_invalid_request_frames = 2,
    .min_valid_request_rt_interval = 810000,  // 810ms; a ~10% buffer on cutting every 90 frames
    .has_steer_req_tolerance = true,
  };

  bool tx = true;

  // steering
  const unsigned int steer_addr = (safety_setup.hyundai_canfd_lka_steer_msg && !safety_setup.hyundai_longitudinal) ? hyundai_canfd_get_lka_addr() : 0x12aU;
  if (msg->addr == steer_addr) {
    int desired_torque = from_offset((GET_BYTES_LE(msg, 5, 2) >> 1U) & 0x7FFU, 1024);
    bool steer_req = GET_BIT(msg, 52U);

    if (steer_torque_cmd_checks(desired_torque, steer_req, HYUNDAI_CANFD_STEERING_LIMITS)) {
      tx = false;
    }
  }

  // cruise buttons check
  if (msg->addr == 0x1cfU) {
    uint8_t button = msg->data[2] & 0x7U;
    bool is_cancel = (button == HYUNDAI_BTN_CANCEL);
    bool is_resume = (button == HYUNDAI_BTN_RESUME);
    // junpilot: SET- (lower stock SCC set speed) only while stock cruise is engaged and controls are allowed
    bool is_set = (button == HYUNDAI_BTN_SET);

    bool allowed = (is_cancel && safety.cruise_engaged_prev) || (is_resume && safety.controls_allowed) ||
                   (is_set && safety.controls_allowed && safety.cruise_engaged_prev);
    if (!allowed) {
      tx = false;
    }
  }

  // junpilot (PV5): angle steering command LFA_ALT (0xCB) replaces the camera's (blocked by check_relay).
  // ADAS_ActvACILvl2Sta: 2 = steering, 1 = ready. Angle is ADAS_StrAnglReqVal (14 bit signed, 0.1 deg).
  if (msg->addr == 0xCBU) {
    // Not steering: the angle mirrors the wheel, capped at 119.9 deg like the camera does.
    const AngleSteeringLimits PV5_ANGLE_LIMITS = {
      .max_angle = 1199,
      .angle_deg_to_can = 10.f,
      .frequency = 100U,
    };
    // NOTE: must match openpilot's VehicleModel for KIA_PV5
    const AngleSteeringParams PV5_ANGLE_PARAMS = {
      .slip_factor = -0.0008615807f,  // calc_slip_factor(VM)
      .steer_ratio = 16.f,
      .wheelbase = 2.995f,
    };
    const uint8_t aci_sta = msg->data[3] & 0xFU;
    const uint8_t lvl2_sta = (msg->data[3] >> 4) & 0xFU;
    const int desired_angle = to_signed(GET_BYTES_LE(msg, 4, 2) & 0x3FFFU, 14);
    const bool steer_control_enabled = (lvl2_sta == 2U);
    const bool valid_state = (aci_sta == 0U) && ((lvl2_sta == 1U) || (lvl2_sta == 2U));
    // The vehicle model checks only limit lateral accel and jerk, which allow any angle at low speed.
    // Cap the angle while steering at 140 deg: a related EPS (EV9) drops out near 138 deg.
    const int PV5_MAX_ACTIVE_ANGLE = 1400;
    const bool angle_too_big = steer_control_enabled && safety_max_limit_check(desired_angle, PV5_MAX_ACTIVE_ANGLE, -PV5_MAX_ACTIVE_ANGLE);
    if (!safety_setup.hyundai_canfd_junpilot_pv5 || !valid_state || angle_too_big ||
        steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, PV5_ANGLE_LIMITS, PV5_ANGLE_PARAMS)) {
      tx = false;
    }
  }

  // junpilot (PV5): CRUISE_BUTTONS_ALT2 to the camera. Only RES+/SET-/GAP, never LFA or cruise on/off,
  // and only while stock cruise is engaged and controls are allowed.
  // With openpilot longitudinal only GAP (following distance) is allowed, to keep the camera's distance setting
  // in step with openpilot's (it never changes speed or acceleration), and RES only while the camera is in its
  // standstill hold, to release that hold after openpilot drives off. The camera's SCC_CONTROL never reaches the car
  // in longitudinal mode (only its harder braking may pass), so RES cannot make the car accelerate.
  if (msg->addr == 0x10bU) {
    const uint8_t button = msg->data[10] & 0xFU;
    const bool lfa = GET_BIT(msg, 87U);
    const bool button_ok = (button == HYUNDAI_BTN_RESUME) || (button == HYUNDAI_BTN_SET) || (button == 3U);
    const bool stock_ok = button_ok && safety.cruise_engaged_prev;
    const bool hold_release = (button == HYUNDAI_BTN_RESUME) && safety.junpilot_cam_standstill;
    const bool long_ok = (button == 3U) || hold_release;
    const bool allowed = safety_setup.hyundai_canfd_junpilot_pv5 && !lfa && safety.controls_allowed &&
                         (safety_setup.hyundai_longitudinal ? long_ok : stock_ok);
    if (!allowed) {
      tx = false;
    }
  }

  // UDS: only tester present ("\x02\x3E\x80\x00\x00\x00\x00\x00") allowed on diagnostics address
  if ((safety_setup.hyundai_canfd_lka_steer_msg && (msg->addr == 0x730U)) || (!safety_setup.hyundai_camera_scc && (msg->addr == 0x7D0U))) {
    if (GET_BYTES_64_LE(msg, 0, 8) != 0x0000000000803E02ULL) {
      tx = false;
    }
  }

  // ACCEL: safety check
  if (msg->addr == 0x1a0U) {
    int desired_accel_raw = from_offset(GET_BYTES_LE(msg, 16, 2) & 0x7FFU, 1023);
    int desired_accel_val = from_offset(GET_BYTES_LE(msg, 17, 2) >> 4, 1023);

    bool violation = false;

    if (safety_setup.hyundai_longitudinal) {
      const bool raw_violation = longitudinal_accel_checks(desired_accel_raw, HYUNDAI_LONG_LIMITS);
      const bool val_violation = longitudinal_accel_checks(desired_accel_val, HYUNDAI_LONG_LIMITS);
      violation = raw_violation || val_violation;
      // junpilot (PV5): lateral-only (LFA) control also sets controls_allowed, so longitudinal needs its own permission
      if (safety_setup.hyundai_canfd_junpilot_pv5 && !safety.junpilot_long_allowed &&
          ((desired_accel_raw != 0) || (desired_accel_val != 0))) {
        violation = true;
      }
      // junpilot (PV5): the camera's own braking request may always pass through unchanged, even when
      // openpilot is not engaged or it is beyond our limits (stock AEB / ACC braking stays available)
      if (violation && safety_setup.hyundai_canfd_junpilot_pv5 && safety.junpilot_cam_accel_valid) {
        const bool same = (desired_accel_raw == safety.junpilot_cam_accel_a) && (desired_accel_val == safety.junpilot_cam_accel_b);
        const bool braking = (safety.junpilot_cam_accel_a <= 0) && (safety.junpilot_cam_accel_b <= 0);
        if (same && braking) {
          violation = false;
        }
      }
    } else {
      // only used to cancel on here
      const uint8_t acc_mode = (msg->data[8] >> 4) & 0x7U;
      if (acc_mode != 4U) {
        violation = true;
      }

      if ((desired_accel_raw != 0) || (desired_accel_val != 0)) {
        violation = true;
      }
    }

    if (violation) {
      tx = false;
    }
  }

  return tx;
}

static safety_config hyundai_canfd_init(uint16_t param) {
  const uint16_t HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT = 128;
  const uint16_t HYUNDAI_PARAM_CANFD_ALT_BUTTONS = 32;
  const uint16_t HYUNDAI_PARAM_JUNPILOT_PV5 = 1024;

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_ALT_COMMON_TX_MSGS(0, 1)
  };

  static const CanMsg HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_LKA_STEER_MSG_COMMON_TX_MSGS(0, 1)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(1)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(1, true)
    {0x51,  0, 32, .check_relay = false},  // ADRV_0x51
    {0x730, 1,  8, .check_relay = false},  // tester present for ADAS ECU disable
    {0x160, 1, 16, .check_relay = false},  // ADRV_0x160
    {0x1EA, 1, 32, .check_relay = false},  // ADRV_0x1ea
    {0x200, 1,  8, .check_relay = false},  // ADRV_0x200
    {0x345, 1,  8, .check_relay = false},  // ADRV_0x345
    {0x1DA, 1, 32, .check_relay = false},  // ADRV_0x1da
  };

  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, false)
  };

  // ADRV_0x160 is checked for radar liveness
  static const CanMsg HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS[] = {
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
    {0x160, 0, 16, .check_relay = true},  // ADRV_0x160
    {0x7D0, 0, 8, .check_relay = false},  // tester present for radar ECU disable
  };

  // ADRV_0x160 is checked for relay malfunction
#define HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(longitudinal) \
    HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2) \
    HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0) \
    HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, (longitudinal)) \
    {0x160, 0, 16, .check_relay = (longitudinal)}, /* ADRV_0x160 */ \

  hyundai_common_init(param);

  safety_setup.hyundai_canfd_alt_buttons = GET_FLAG(param, HYUNDAI_PARAM_CANFD_ALT_BUTTONS);
  safety_setup.hyundai_canfd_lka_steer_msg_alt = GET_FLAG(param, HYUNDAI_PARAM_CANFD_LKA_STEER_MSG_ALT);
  safety_setup.hyundai_canfd_junpilot_pv5 = GET_FLAG(param, HYUNDAI_PARAM_JUNPILOT_PV5);
  const bool junpilot_pv5 = safety_setup.hyundai_canfd_junpilot_pv5;

  safety_config ret;
  if (safety_setup.hyundai_longitudinal) {
    if (safety_setup.hyundai_canfd_lka_steer_msg) {
      static const RxCheck hyundai_canfd_lka_steer_msg_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
      };

      ret = BUILD_SAFETY_CFG(hyundai_canfd_lka_steer_msg_long_rx_checks, HYUNDAI_CANFD_LKA_STEER_MSG_LONG_TX_MSGS);
    } else {
      // Longitudinal checks for LFA steering
      static const RxCheck hyundai_canfd_long_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_long_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(true)
      };

      if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_long_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_long_rx_checks, ret);
      }

      // junpilot (PV5): same as non-long PV5 plus our SCC_CONTROL (camera's blocked). The camera's ADRV_0x160
      // (AEB settings) is NOT replaced, and PV5 uses its own rx checks (0x10B buttons, 0x35 counter).
      static const CanMsg hyundai_canfd_pv5_long_tx_msgs[] = {
        HYUNDAI_CANFD_CRUISE_BUTTON_TX_MSGS(2)
        HYUNDAI_CANFD_LFA_STEERING_COMMON_TX_MSGS(0)
        HYUNDAI_CANFD_SCC_CONTROL_COMMON_TX_MSGS(0, true)
        {0xCB, 0, 24, .check_relay = true},   // LFA_ALT, angle steering
        {0xEA, 2, 24, .check_relay = true},   // MDPS status to the camera
        {0x161, 0, 32, .check_relay = true},  // CCNC cluster display
        {0x10B, 2, 16, .check_relay = false}, // GAP button to the camera only, see tx hook
      };
      static const RxCheck hyundai_canfd_pv5_long_rx_checks[] = {
        HYUNDAI_CANFD_PV5_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      if (junpilot_pv5) {
        SET_RX_CHECKS(hyundai_canfd_pv5_long_rx_checks, ret);
        SET_TX_MSGS(hyundai_canfd_pv5_long_tx_msgs, ret);
      } else if (safety_setup.hyundai_camera_scc) {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_LONG_TX_MSGS, ret);
      }
    }
  } else {
    if (safety_setup.hyundai_canfd_lka_steer_msg) {
      // *** LKA steering checks ***
      // E-CAN is on bus 1, SCC messages are sent on cars with ADRV ECU.
      // Does not use the alt buttons message
      static const RxCheck hyundai_canfd_lka_steer_msg_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(1)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(1)
      };

      SET_RX_CHECKS(hyundai_canfd_lka_steer_msg_rx_checks, ret);
      if (safety_setup.hyundai_canfd_lka_steer_msg_alt) {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_ALT_TX_MSGS, ret);
      } else {
        SET_TX_MSGS(HYUNDAI_CANFD_LKA_STEER_MSG_TX_MSGS, ret);
      }
    } else if (!safety_setup.hyundai_camera_scc) {
      // Radar sends SCC messages on these cars instead of camera
      static const RxCheck hyundai_canfd_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      static const RxCheck hyundai_canfd_alt_buttons_radar_scc_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(0)
      };

      SET_TX_MSGS(HYUNDAI_CANFD_LFA_STEERING_TX_MSGS, ret);

      if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_radar_scc_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_radar_scc_rx_checks, ret);
      }
    } else {
      // *** LFA steering checks ***
      // Camera sends SCC messages on LFA steering cars.
      // Both button messages exist on some platforms, so we ensure we track the correct one using flag
      static const RxCheck hyundai_canfd_rx_checks[] = {
        HYUNDAI_CANFD_STD_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_alt_buttons_rx_checks[] = {
        HYUNDAI_CANFD_ALT_BUTTONS_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const RxCheck hyundai_canfd_pv5_rx_checks[] = {
        HYUNDAI_CANFD_PV5_RX_CHECKS(0)
        HYUNDAI_CANFD_SCC_ADDR_CHECK(2)
      };

      static const CanMsg hyundai_canfd_lfa_steering_camera_scc_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
      };

      // junpilot (PV5): cruise buttons (CRUISE_BUTTONS_ALT2) may be sent to the camera, see tx hook
      static const CanMsg hyundai_canfd_pv5_tx_msgs[] = {
        HYUNDAI_CANFD_LFA_STEERING_CAMERA_SCC_TX_MSGS(false)
        {0x10B, 2, 16, .check_relay = false},
        {0xCB, 0, 24, .check_relay = true},  // LFA_ALT, angle steering (camera's is blocked)
        {0xEA, 2, 24, .check_relay = true},
        {0x161, 0, 32, .check_relay = true},  // CCNC cluster display, lanes from openpilot while steering  // MDPS status to the camera, angle-steering state mirrored from the camera's request
      };

      if (junpilot_pv5) {
        SET_TX_MSGS(hyundai_canfd_pv5_tx_msgs, ret);
      } else {
        SET_TX_MSGS(hyundai_canfd_lfa_steering_camera_scc_tx_msgs, ret);
      }

      if (junpilot_pv5 && safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_pv5_rx_checks, ret);
      } else if (safety_setup.hyundai_canfd_alt_buttons) {
        SET_RX_CHECKS(hyundai_canfd_alt_buttons_rx_checks, ret);
      } else {
        SET_RX_CHECKS(hyundai_canfd_rx_checks, ret);
      }
    }
  }

  return ret;
}

static const safety_hooks hyundai_canfd_hooks = {
  .init = hyundai_canfd_init,
  .rx = hyundai_canfd_rx_hook,
  .tx = hyundai_canfd_tx_hook,
  .get_counter = hyundai_canfd_get_counter,
  .get_checksum = hyundai_canfd_get_checksum,
  .compute_checksum = hyundai_common_canfd_compute_checksum,
};

#endif  // SAFETY_MODES_HYUNDAI_CANFD_H
