#ifndef SAFETY_MODES_CHRYSLER_H
#define SAFETY_MODES_CHRYSLER_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/chrysler_common.h"

// Chrysler Pacifica/Jeep addresses
#define CHRYSLER_EPS_2            0x220  // EPS driver input torque
#define CHRYSLER_ESP_1            0x140  // Brake pedal and vehicle speed
#define CHRYSLER_ESP_8            0x11C  // Brake pedal and vehicle speed
#define CHRYSLER_ECM_5            0x22F  // Throttle position sensor
#define CHRYSLER_DAS_3            0x1F4  // ACC engagement states from DASM
#define CHRYSLER_DAS_6            0x2A6  // LKAS HUD and auto headlight control from DASM
#define CHRYSLER_LKAS_COMMAND     0x292  // LKAS controls from DASM
#define CHRYSLER_CRUISE_BUTTONS   0x23B  // Cruise control buttons

// RAM DT addresses
#define CHRYSLER_RAM_DT_EPS_2            0x31
#define CHRYSLER_RAM_DT_ESP_1            0x83
#define CHRYSLER_RAM_DT_ESP_8            0x79
#define CHRYSLER_RAM_DT_ECM_5            0x9D
#define CHRYSLER_RAM_DT_DAS_3            0x99
#define CHRYSLER_RAM_DT_DAS_6            0xFA
#define CHRYSLER_RAM_DT_LKAS_COMMAND     0xA6
#define CHRYSLER_RAM_DT_CRUISE_BUTTONS   0xB1

// RAM HD addresses
#define CHRYSLER_RAM_HD_EPS_2            0x220
#define CHRYSLER_RAM_HD_ESP_1            0x140
#define CHRYSLER_RAM_HD_ESP_8            0x11C
#define CHRYSLER_RAM_HD_ECM_5            0x22F
#define CHRYSLER_RAM_HD_DAS_3            0x1F4
#ifdef ALLOW_DEBUG
#define CHRYSLER_RAM_HD_DAS_6            0x275
#endif
#define CHRYSLER_RAM_HD_LKAS_COMMAND     0x276
#define CHRYSLER_RAM_HD_CRUISE_BUTTONS   0x23A

// Opt-in factory-ACC set-speed/follow-gap adjustments on Pacifica. Bits 0 and 1 are platform flags.
#define CHRYSLER_PARAM_ACC_SPEED_GAP     0x4U
#define CHRYSLER_PARAM_LATERAL           0x8U
#define CHRYSLER_ACC_INPUT_TIMEOUT       100000U  // five 50 Hz frames
#define CHRYSLER_LATERAL_LEASE_TIMEOUT   250000U  // 10 Hz host-demand heartbeat, two missed frames
#define CHRYSLER_LATERAL_MAIN_TIMEOUT    500000U  // physical Main to factory OFF->ready transition
#define CHRYSLER_LATERAL_RX_HOLDOFF      250000U  // after any generic RX-invalid event
#define CHRYSLER_LATERAL_MIN_SPEED       17500    // Pacifica PHEV HIGHER_MIN_STEERING_SPEED: strict > 17.5 m/s
#define CHRYSLER_ACC_ADJUSTMENT_INTERVAL 50000U   // at most 20 Hz
#define CHRYSLER_ACC_OPERATOR_HOLDOFF    250000U  // after the last physical button press
#define CHRYSLER_ACC_ACTIVE_STABLE_TIME  250000U  // continuous ACC_ACTIVE before the first adjustment
#define CHRYSLER_CRUISE_BUTTON_MASK      0x1DFU

typedef struct {
  uint32_t EPS_2;
  uint32_t ESP_1;
  uint32_t ESP_8;
  uint32_t ECM_5;
  uint32_t DAS_3;
  uint32_t LKAS_COMMAND;
  uint32_t CRUISE_BUTTONS;
} ChryslerAddrs;

static const ChryslerAddrs *chrysler_get_addrs(void) {
  static const ChryslerAddrs chrysler_addrs = {
    .EPS_2 = CHRYSLER_EPS_2,
    .ESP_1 = CHRYSLER_ESP_1,
    .ESP_8 = CHRYSLER_ESP_8,
    .ECM_5 = CHRYSLER_ECM_5,
    .DAS_3 = CHRYSLER_DAS_3,
    .LKAS_COMMAND = CHRYSLER_LKAS_COMMAND,
    .CRUISE_BUTTONS = CHRYSLER_CRUISE_BUTTONS,
  };
  static const ChryslerAddrs chrysler_ram_dt_addrs = {
    .EPS_2 = CHRYSLER_RAM_DT_EPS_2,
    .ESP_1 = CHRYSLER_RAM_DT_ESP_1,
    .ESP_8 = CHRYSLER_RAM_DT_ESP_8,
    .ECM_5 = CHRYSLER_RAM_DT_ECM_5,
    .DAS_3 = CHRYSLER_RAM_DT_DAS_3,
    .LKAS_COMMAND = CHRYSLER_RAM_DT_LKAS_COMMAND,
    .CRUISE_BUTTONS = CHRYSLER_RAM_DT_CRUISE_BUTTONS,
  };
  static const ChryslerAddrs chrysler_ram_hd_addrs = {
    .EPS_2 = CHRYSLER_RAM_HD_EPS_2,
    .ESP_1 = CHRYSLER_RAM_HD_ESP_1,
    .ESP_8 = CHRYSLER_RAM_HD_ESP_8,
    .ECM_5 = CHRYSLER_RAM_HD_ECM_5,
    .DAS_3 = CHRYSLER_RAM_HD_DAS_3,
    .LKAS_COMMAND = CHRYSLER_RAM_HD_LKAS_COMMAND,
    .CRUISE_BUTTONS = CHRYSLER_RAM_HD_CRUISE_BUTTONS,
  };
  return (safety_setup.chrysler_platform == CHRYSLER_RAM_DT) ? &chrysler_ram_dt_addrs :
         ((safety_setup.chrysler_platform == CHRYSLER_RAM_HD) ? &chrysler_ram_hd_addrs : &chrysler_addrs);
}

static uint8_t chrysler_get_counter(const CANPacket_t *msg) {
  const uint32_t counter_byte = (GET_LEN(msg) == 3U) ? 1U : 6U;
  return (uint8_t)(msg->data[counter_byte] >> 4);
}

static bool chrysler_lateral_mode(void) {
  return (safety_setup.current_safety_mode == SAFETY_CHRYSLER) && safety_setup.chrysler_pachypilot_lateral &&
         (safety_setup.chrysler_platform == CHRYSLER_PACIFICA);
}

static void chrysler_lateral_revoke(void) {
  safety.chrysler_lateral_ready = false;
  safety.chrysler_lateral_main_pending = false;
}

static bool chrysler_lateral_host_lease(uint32_t ts) {
  return safety.chrysler_lateral_host_demand &&
         (safety_get_ts_elapsed(ts, safety.chrysler_lateral_host_demand_ts) <= CHRYSLER_LATERAL_LEASE_TIMEOUT);
}

static bool chrysler_lateral_common_valid(uint32_t ts) {
  const bool available_fresh = safety.chrysler_lateral_available_seen &&
                               (safety_get_ts_elapsed(ts, safety.chrysler_lateral_available_ts) <= CHRYSLER_ACC_INPUT_TIMEOUT);
  const bool brake_fresh = safety.chrysler_acc_brake_seen &&
                           (safety_get_ts_elapsed(ts, safety.chrysler_acc_brake_ts) <= CHRYSLER_ACC_INPUT_TIMEOUT);
  const bool buttons_fresh = safety.chrysler_acc_physical_buttons_seen &&
                             (safety_get_ts_elapsed(ts, safety.chrysler_acc_physical_buttons_ts) <= CHRYSLER_ACC_INPUT_TIMEOUT);
  const bool speed_fresh = safety.chrysler_lateral_speed_seen &&
                           (safety_get_ts_elapsed(ts, safety.chrysler_lateral_speed_ts) <= CHRYSLER_ACC_INPUT_TIMEOUT);
  const bool eps_fresh = safety.chrysler_lateral_eps_seen &&
                         (safety_get_ts_elapsed(ts, safety.chrysler_lateral_eps_ts) <= CHRYSLER_ACC_INPUT_TIMEOUT);
  const bool rx_valid = !safety.chrysler_lateral_rx_invalid_seen ||
                        (safety_get_ts_elapsed(ts, safety.chrysler_lateral_rx_invalid_ts) >= CHRYSLER_LATERAL_RX_HOLDOFF);
  return chrysler_lateral_host_lease(ts) && available_fresh && brake_fresh && buttons_fresh && speed_fresh && eps_fresh && rx_valid &&
         !safety.brake_pressed && !safety.chrysler_lateral_faulted && !safety.safety_rx_checks_invalid &&
         !safety.relay_malfunction && ((safety.chrysler_acc_physical_buttons & 0x1U) == 0U);
}

static bool chrysler_lateral_allowed(uint32_t ts) {
  bool allowed = false;
  if (chrysler_lateral_mode()) {
    const bool valid = chrysler_lateral_common_valid(ts);
    if (!valid || (safety.chrysler_lateral_ready && !safety.chrysler_lateral_available)) {
      chrysler_lateral_revoke();
    }
    // Readiness may be established while parked; the factory PHEV speed floor applies only to nonzero torque authorization.
    const bool speed_allowed = safety.vehicle_speed.min > CHRYSLER_LATERAL_MIN_SPEED;
    allowed = safety.chrysler_lateral_ready && speed_allowed;
  }
  return allowed;
}

static void chrysler_lateral_heartbeat(bool demand, uint32_t ts) {
  if (chrysler_lateral_mode()) {
    // A false demand or an expired lease revokes immediately. A new/true demand only supplies a lease; it never supplies consent.
    if (!demand || (safety.chrysler_lateral_host_demand && !chrysler_lateral_host_lease(ts))) {
      chrysler_lateral_revoke();
    }
    safety.chrysler_lateral_host_demand = demand;
    if (demand) {
      safety.chrysler_lateral_host_demand_ts = ts;
    }
  }
}

static void chrysler_lateral_physical_rx(uint16_t buttons, bool had_sample) {
  if (chrysler_lateral_mode()) {
    const bool acc_main = (buttons & 0x80U) != 0U;
    const bool main_rising = had_sample && acc_main && !safety.chrysler_lateral_main_prev;
    const bool cancel = (buttons & 0x1U) != 0U;
    const bool cruise_main = (buttons & 0x40U) != 0U;
    if (cancel || cruise_main || (main_rising && safety.chrysler_lateral_available)) {
      chrysler_lateral_revoke();
    } else if (main_rising) {
      // Preauthorization is required before this edge. The first physical sample and an already-ready ACC cannot arm.
      if (safety.chrysler_lateral_available_seen && chrysler_lateral_common_valid(safety_ts)) {
        safety.chrysler_lateral_main_pending = true;
        safety.chrysler_lateral_main_pending_ts = safety_ts;
      } else {
        chrysler_lateral_revoke();
      }
    } else if (safety.chrysler_lateral_main_pending &&
               (safety_get_ts_elapsed(safety_ts, safety.chrysler_lateral_main_pending_ts) > CHRYSLER_LATERAL_MAIN_TIMEOUT)) {
      chrysler_lateral_revoke();
    } else {
      // No edge: retain a valid observer state. SET/RES and speed/gap presses never arm or re-arm lateral permission.
    }
    safety.chrysler_lateral_main_prev = acc_main;
  }
}

static void chrysler_lateral_das_rx(bool available, bool faulted) {
  if (chrysler_lateral_mode()) {
    const bool had_sample = safety.chrysler_lateral_available_seen;
    const bool was_available = safety.chrysler_lateral_available;
    safety.chrysler_lateral_available = available;
    safety.chrysler_lateral_available_seen = true;
    safety.chrysler_lateral_available_ts = safety_ts;
    safety.chrysler_lateral_faulted = faulted;

    if ((had_sample && was_available && !available) || faulted) {
      chrysler_lateral_revoke();
    }

    const bool ready_rising = had_sample && !was_available && available;
    if (ready_rising && safety.chrysler_lateral_main_pending) {
      const bool pending_fresh = safety_get_ts_elapsed(safety_ts, safety.chrysler_lateral_main_pending_ts) <= CHRYSLER_LATERAL_MAIN_TIMEOUT;
      if (pending_fresh && chrysler_lateral_common_valid(safety_ts)) {
        safety.chrysler_lateral_ready = true;
        safety.chrysler_lateral_main_pending = false;
      } else {
        chrysler_lateral_revoke();
      }
    }
  }
}

static void chrysler_acc_physical_stop(void) {
  if (safety_setup.chrysler_acc_speed_gap) {
    safety.chrysler_acc_stop_latched = true;
    safety.chrysler_acc_driver_engage_pending = false;
  }
}

static void chrysler_acc_note_stale_session(uint32_t ts) {
  if (safety.chrysler_acc_active_seen &&
      (safety_get_ts_elapsed(ts, safety.chrysler_acc_active_ts) > CHRYSLER_ACC_INPUT_TIMEOUT)) {
    safety.chrysler_acc_stop_latched = true;
    safety.chrysler_acc_driver_engage_pending = false;
  }
}

static void chrysler_rx_hook(const CANPacket_t *msg) {
  // Measured EPS torque
  if (msg_matches(msg, chrysler_get_addrs()->EPS_2, 0U)) {
    int torque_meas_new = from_offset(GET_BYTES_BE(msg, 4, 2) & 0x7FFU, 1024);
    update_sample(&safety.torque_meas, torque_meas_new);
    if (safety_setup.chrysler_pachypilot_lateral) {
      safety.chrysler_lateral_eps_seen = true;
      safety.chrysler_lateral_eps_ts = safety_ts;
    }
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  const unsigned int das_3_bus = (safety_setup.chrysler_platform == CHRYSLER_PACIFICA) ? 0U : 2U;
  if (msg_matches(msg, chrysler_get_addrs()->DAS_3, das_3_bus)) {
    bool cruise_engaged = GET_BIT(msg, 21U);
    pcm_cruise_check(cruise_engaged);
    if (safety_setup.chrysler_acc_speed_gap) {
      const bool stale_session = safety.chrysler_acc_active_seen &&
                                 (safety_get_ts_elapsed(safety_ts, safety.chrysler_acc_active_ts) > CHRYSLER_ACC_INPUT_TIMEOUT);
      chrysler_acc_note_stale_session(safety_ts);
      const bool new_active_session = cruise_engaged && (!safety.chrysler_acc_active || !safety.chrysler_acc_active_seen || stale_session);
      if (new_active_session) {
        safety.chrysler_acc_active_since = safety_ts;
        const bool engage_fresh = safety.chrysler_acc_driver_engage_pending &&
                                  (safety_get_ts_elapsed(safety_ts, safety.chrysler_acc_driver_engage_ts) <= CHRYSLER_ACC_OPERATOR_HOLDOFF) &&
                                  safety.chrysler_acc_physical_buttons_seen &&
                                  (safety_get_ts_elapsed(safety_ts, safety.chrysler_acc_physical_buttons_ts) <= CHRYSLER_ACC_INPUT_TIMEOUT);
        if (safety.chrysler_acc_stop_latched && engage_fresh) {
          safety.chrysler_acc_stop_latched = false;
          safety.chrysler_acc_driver_engage_pending = false;
        }
      }
      safety.chrysler_acc_active = cruise_engaged;
      safety.chrysler_acc_active_seen = true;
      safety.chrysler_acc_active_ts = safety_ts;
    }
    chrysler_lateral_das_rx(GET_BIT(msg, 20U), ((msg->data[5] >> 6U) & 0x3U) != 0U);
  }

  // The powertrain bus carries physical switch frames. TX loopback is returned over USB, not through this RX hook;
  // reject the flags as well so synthetic loopback cannot arm or refresh this prerequisite.
  const bool pachypilot_enabled = safety_setup.chrysler_acc_speed_gap || safety_setup.chrysler_pachypilot_lateral;
  if (pachypilot_enabled && msg_matches(msg, CHRYSLER_CRUISE_BUTTONS, 0U, 3U) && !msg->returned && !msg->rejected) {
    const bool had_physical_sample = safety.chrysler_acc_physical_buttons_seen;
    safety.chrysler_acc_physical_buttons_seen = true;
    safety.chrysler_acc_physical_buttons = (uint16_t)(GET_BYTES_LE(msg, 0, 2) & CHRYSLER_CRUISE_BUTTON_MASK);
    safety.chrysler_acc_physical_counter = (uint8_t)(msg->data[1] >> 4);
    safety.chrysler_acc_physical_buttons_ts = safety_ts;
    safety.chrysler_acc_physical_sample_used = false;
    if (safety.chrysler_acc_physical_buttons != 0U) {
      safety.chrysler_acc_operator_override_seen = true;
      safety.chrysler_acc_operator_override_ts = safety_ts;
    }
    if ((safety.chrysler_acc_physical_buttons & 0xC1U) != 0U) {
      chrysler_acc_physical_stop();
    } else if (safety.chrysler_acc_stop_latched && ((safety.chrysler_acc_physical_buttons & 0x18U) != 0U)) {
      safety.chrysler_acc_driver_engage_pending = true;
      safety.chrysler_acc_driver_engage_ts = safety_ts;
    } else {
      // Release, speed and gap frames do not clear a latched physical stop.
    }
    chrysler_lateral_physical_rx(safety.chrysler_acc_physical_buttons, had_physical_sample);
  }

  // TODO: use the same message for both
  // update vehicle moving
  if ((safety_setup.chrysler_platform != CHRYSLER_PACIFICA) && msg_matches(msg, chrysler_get_addrs()->ESP_8, 0U)) {
    safety.vehicle_moving = GET_BYTES_BE(msg, 4, 2) != 0U;
  }
  if ((safety_setup.chrysler_platform == CHRYSLER_PACIFICA) && msg_matches(msg, 514U, 0U)) {
    uint32_t speed_l = GET_BYTES_BE(msg, 0, 2) >> 4;
    uint32_t speed_r = GET_BYTES_BE(msg, 2, 2) >> 4;
    safety.vehicle_moving = (speed_l | speed_r) != 0U;
    if (safety_setup.chrysler_pachypilot_lateral) {
      // SPEED_1.SPEED_LEFT/RIGHT are big-endian 12-bit values, scaled 0.071028 m/s per count (not km/h).
      const uint32_t speed_sum = speed_l + speed_r;
      const float speed = (float)speed_sum * 0.5f * 0.071028f;
      UPDATE_VEHICLE_SPEED(speed);
      safety.chrysler_lateral_speed_seen = true;
      safety.chrysler_lateral_speed_ts = safety_ts;
    }
  }

  // exit controls on rising edge of gas press
  if (msg_matches(msg, chrysler_get_addrs()->ECM_5, 0U)) {
    safety.gas_pressed = msg->data[0U] != 0U;
    if (safety_setup.chrysler_acc_speed_gap) {
      safety.chrysler_acc_gas_seen = true;
      safety.chrysler_acc_gas_ts = safety_ts;
    }
  }

  // exit controls on rising edge of brake press
  if (msg_matches(msg, chrysler_get_addrs()->ESP_1, 0U)) {
    safety.brake_pressed = ((msg->data[0U] & 0xFU) >> 2U) == 1U;
    if (pachypilot_enabled) {
      safety.chrysler_acc_brake_seen = true;
      safety.chrysler_acc_brake_ts = safety_ts;
    }
    if (safety.brake_pressed) {
      chrysler_acc_physical_stop();
      chrysler_lateral_revoke();
    }
  }
}

static bool chrysler_acc_input_fresh(bool seen, uint32_t timestamp) {
  return seen && (safety_get_ts_elapsed(safety_ts, timestamp) <= CHRYSLER_ACC_INPUT_TIMEOUT);
}

static bool chrysler_acc_adjustment_allowed(const CANPacket_t *msg, uint32_t buttons) {
  const bool is_adjustment = (buttons == 0x2U) || (buttons == 0x4U) || (buttons == 0x8U) || (buttons == 0x100U);
  const bool acc_active = safety.chrysler_acc_active && chrysler_acc_input_fresh(safety.chrysler_acc_active_seen, safety.chrysler_acc_active_ts) &&
                          (safety_get_ts_elapsed(safety_ts, safety.chrysler_acc_active_since) >= CHRYSLER_ACC_ACTIVE_STABLE_TIME);
  const bool operator_holdoff_elapsed = !safety.chrysler_acc_operator_override_seen ||
                                        (safety_get_ts_elapsed(safety_ts, safety.chrysler_acc_operator_override_ts) >= CHRYSLER_ACC_OPERATOR_HOLDOFF);
  const bool pedals_fresh = chrysler_acc_input_fresh(safety.chrysler_acc_brake_seen, safety.chrysler_acc_brake_ts) &&
                            chrysler_acc_input_fresh(safety.chrysler_acc_gas_seen, safety.chrysler_acc_gas_ts);
  const bool buttons_fresh = chrysler_acc_input_fresh(safety.chrysler_acc_physical_buttons_seen, safety.chrysler_acc_physical_buttons_ts);
  const bool rate_allowed = !safety.chrysler_acc_adjustment_seen ||
                            (safety_get_ts_elapsed(safety_ts, safety.chrysler_acc_adjustment_ts) >= CHRYSLER_ACC_ADJUSTMENT_INTERVAL);
  const uint8_t expected_counter = (safety.chrysler_acc_physical_counter + 1U) % 16U;
  const uint8_t tx_counter = (uint8_t)(msg->data[1] >> 4);
  const bool valid_msg = (chrysler_compute_checksum(msg) == chrysler_get_checksum(msg)) && (tx_counter == expected_counter);
  const bool allowed = !safety.chrysler_acc_stop_latched && is_adjustment && safety.controls_allowed && acc_active && pedals_fresh && buttons_fresh &&
                       !safety.brake_pressed && !safety.gas_pressed && (safety.chrysler_acc_physical_buttons == 0U) && operator_holdoff_elapsed &&
                       !safety.chrysler_acc_physical_sample_used && rate_allowed && valid_msg;
  if (allowed) {
    safety.chrysler_acc_physical_sample_used = true;
    safety.chrysler_acc_adjustment_seen = true;
    safety.chrysler_acc_adjustment_ts = safety_ts;
  }
  return allowed;
}

static bool chrysler_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits CHRYSLER_STEERING_LIMITS = {
    .max_torque = 261,
    .max_rt_delta = 112,
    .max_rate_up = 3,
    .max_rate_down = 3,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };

  const TorqueSteeringLimits CHRYSLER_RAM_DT_STEERING_LIMITS = {
    .max_torque = 350,
    .max_rt_delta = 112,
    .max_rate_up = 6,
    .max_rate_down = 6,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };

  const TorqueSteeringLimits CHRYSLER_RAM_HD_STEERING_LIMITS = {
    .max_torque = 361,
    .max_rt_delta = 182,
    .max_rate_up = 14,
    .max_rate_down = 14,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };

  bool tx = true;

  // STEERING
  if (msg->addr == chrysler_get_addrs()->LKAS_COMMAND) {
    int start_byte = (safety_setup.chrysler_platform == CHRYSLER_PACIFICA) ? 0 : 1;
    int desired_torque = from_offset(GET_BYTES_BE(msg, start_byte, 2) & 0x7FFU, 1024);

    const TorqueSteeringLimits limits = (safety_setup.chrysler_platform == CHRYSLER_PACIFICA) ? CHRYSLER_STEERING_LIMITS :
                                        (safety_setup.chrysler_platform == CHRYSLER_RAM_DT) ? CHRYSLER_RAM_DT_STEERING_LIMITS : CHRYSLER_RAM_HD_STEERING_LIMITS;

    bool steer_req = (safety_setup.chrysler_platform == CHRYSLER_PACIFICA) ? GET_BIT(msg, 4U) : ((msg->data[3] & 0x7U) == 2U);
    // In independent-lateral mode stock controls_allowed is never a fallback after consent is revoked.
    const bool torque_permission = safety_setup.chrysler_pachypilot_lateral ? chrysler_lateral_allowed(safety_ts) : safety.controls_allowed;
    if (steer_torque_cmd_checks_with_permission(desired_torque, steer_req, limits, torque_permission)) {
      tx = false;
    }
  }

  // FORCE CANCEL: cancel retains priority; resume and opt-in ACC adjustments are mutually exclusive
  if (msg->addr == chrysler_get_addrs()->CRUISE_BUTTONS) {
    bool allowed;
    if (!safety_setup.chrysler_acc_speed_gap) {
      // Preserve the stock policy exactly when the cruise capability is not explicitly selected.
      const bool is_cancel = msg->data[0] == 1U;
      const bool is_resume = msg->data[0] == 0x10U;
      allowed = is_cancel || (is_resume && safety.controls_allowed);
    } else {
      chrysler_acc_note_stale_session(safety_ts);
      const uint32_t buttons = GET_BYTES_LE(msg, 0, 2) & CHRYSLER_CRUISE_BUTTON_MASK;
      const bool is_cancel = buttons == 0x1U;
      const bool is_resume = buttons == 0x10U;
      allowed = is_cancel || (is_resume && safety.controls_allowed && !safety.chrysler_acc_stop_latched) || chrysler_acc_adjustment_allowed(msg, buttons);
    }
    if (!allowed) {
      tx = false;
    }
  }

  return tx;
}

static safety_config chrysler_init(uint16_t param) {
  const uint32_t CHRYSLER_PARAM_RAM_DT = 1U;  // set for Ram DT platform
  const uint32_t CHRYSLER_PARAM_RAM_HD = 2U;  // set for Ram HD platform

  static const RxCheck chrysler_ram_dt_rx_checks[] = {
    {.msg = {{CHRYSLER_RAM_DT_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_ESP_8, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_DT_DAS_3, 2, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const RxCheck chrysler_rx_checks[] = {
    {.msg = {{CHRYSLER_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{514, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_DAS_3, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const RxCheck chrysler_acc_rx_checks[] = {
    {.msg = {{CHRYSLER_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{514, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_DAS_3, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_CRUISE_BUTTONS, 0, 3, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const CanMsg CHRYSLER_TX_MSGS[] = {
    {CHRYSLER_CRUISE_BUTTONS, 0, 3, .check_relay = false},
    {CHRYSLER_LKAS_COMMAND, 0, 6, .check_relay = true},
    {CHRYSLER_DAS_6, 0, 8, .check_relay = true},
  };

  static const CanMsg CHRYSLER_RAM_DT_TX_MSGS[] = {
    {CHRYSLER_RAM_DT_CRUISE_BUTTONS, 2, 3, .check_relay = false},
    {CHRYSLER_RAM_DT_LKAS_COMMAND, 0, 8, .check_relay = true},
    {CHRYSLER_RAM_DT_DAS_6, 0, 8, .check_relay = true},
  };

#ifdef ALLOW_DEBUG
  static const RxCheck chrysler_ram_hd_rx_checks[] = {
    {.msg = {{CHRYSLER_RAM_HD_EPS_2, 0, 8, 100U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ESP_1, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ESP_8, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_ECM_5, 0, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
    {.msg = {{CHRYSLER_RAM_HD_DAS_3, 2, 8, 50U, .max_counter = 15U, .ignore_quality_flag = true}, { 0 }, { 0 }}},
  };

  static const CanMsg CHRYSLER_RAM_HD_TX_MSGS[] = {
    {CHRYSLER_RAM_HD_CRUISE_BUTTONS, 2, 3, .check_relay = false},
    {CHRYSLER_RAM_HD_LKAS_COMMAND, 0, 8, .check_relay = true},
    {CHRYSLER_RAM_HD_DAS_6, 0, 8, .check_relay = true},
  };

#endif

  safety_config ret;
  safety_setup.chrysler_acc_speed_gap = false;
  safety_setup.chrysler_pachypilot_lateral = false;

  bool enable_ram_dt = GET_FLAG(param, CHRYSLER_PARAM_RAM_DT);
  bool enable_ram_hd = GET_FLAG(param, CHRYSLER_PARAM_RAM_HD);

  if (enable_ram_dt) {
    safety_setup.chrysler_platform = CHRYSLER_RAM_DT;
    ret = BUILD_SAFETY_CFG(chrysler_ram_dt_rx_checks, CHRYSLER_RAM_DT_TX_MSGS);
#ifdef ALLOW_DEBUG
  } else if (enable_ram_hd) {
    safety_setup.chrysler_platform = CHRYSLER_RAM_HD;
    ret = BUILD_SAFETY_CFG(chrysler_ram_hd_rx_checks, CHRYSLER_RAM_HD_TX_MSGS);
#endif
  } else {
    safety_setup.chrysler_platform = CHRYSLER_PACIFICA;
#ifdef ALLOW_DEBUG
    safety_setup.chrysler_acc_speed_gap = GET_FLAG(param, CHRYSLER_PARAM_ACC_SPEED_GAP);
    safety_setup.chrysler_pachypilot_lateral = GET_FLAG(param, CHRYSLER_PARAM_LATERAL);
#else
    // RAM_HD has no release-mode platform branch, so its flag must explicitly exclude both capabilities.
    safety_setup.chrysler_acc_speed_gap = GET_FLAG(param, CHRYSLER_PARAM_ACC_SPEED_GAP) && !enable_ram_hd;
    safety_setup.chrysler_pachypilot_lateral = GET_FLAG(param, CHRYSLER_PARAM_LATERAL) && !enable_ram_hd;
#endif
    const bool pachypilot_enabled = safety_setup.chrysler_acc_speed_gap || safety_setup.chrysler_pachypilot_lateral;
    ret = pachypilot_enabled ? BUILD_SAFETY_CFG(chrysler_acc_rx_checks, CHRYSLER_TX_MSGS) :
                              BUILD_SAFETY_CFG(chrysler_rx_checks, CHRYSLER_TX_MSGS);
  }
  return ret;
}

static const safety_hooks chrysler_hooks = {
  .init = chrysler_init,
  .rx = chrysler_rx_hook,
  .tx = chrysler_tx_hook,
  .get_counter = chrysler_get_counter,
  .get_checksum = chrysler_get_checksum,
  .compute_checksum = chrysler_compute_checksum,
};

#endif  // SAFETY_MODES_CHRYSLER_H
