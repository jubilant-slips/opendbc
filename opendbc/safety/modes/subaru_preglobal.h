#ifndef SAFETY_MODES_SUBARU_PREGLOBAL_H
#define SAFETY_MODES_SUBARU_PREGLOBAL_H

#include "opendbc/safety/declarations.h"
#include "opendbc/safety/modes/subaru_common.h"

// Preglobal platform
// 0x160 is ES_Brake
// 0x161 is ES_CruiseThrottle
// 0x162 is ES_Status
// 0x164 is ES_LKAS
// 0x166 is ES_DashStatus

#define MSG_SUBARU_PG_CruiseControl         0x144U
#define MSG_SUBARU_PG_Throttle              0x140U
#define MSG_SUBARU_PG_Wheel_Speeds          0xD4U
#define MSG_SUBARU_PG_Brake_Pedal           0xD1U
#define MSG_SUBARU_PG_Brake_Type            0xD3U
#define MSG_SUBARU_PG_ES_LKAS               0x164U
#define MSG_SUBARU_PG_ES_Brake              0x160U
#define MSG_SUBARU_PG_ES_Distance           0x161U
#define MSG_SUBARU_PG_ES_Status             0x162U
#define MSG_SUBARU_PG_ES_DashStatus         0x166U
#define MSG_SUBARU_PG_Steering_Torque       0x371U
#define MSG_SUBARU_PG_BodyInfo              0x374U

#define SUBARU_PG_MAIN_BUS 0U
#define SUBARU_PG_CAM_BUS  2U

#define SUBARU_PG_COMMON_TX_MSGS \
  {MSG_SUBARU_PG_ES_Distance, SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \
  {MSG_SUBARU_PG_ES_LKAS,     SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \

#define SUBARU_PG_STOP_AND_GO_TX_MSGS \
  {MSG_SUBARU_PG_Throttle,    SUBARU_PG_CAM_BUS,  8, .check_relay = false}, \
  {MSG_SUBARU_PG_Brake_Pedal, SUBARU_PG_CAM_BUS,  4, .check_relay = false}, \

// The camera's longitudinal messages. The forward hook blocks the camera's own, except during its AEB.
// Brake_Type and Throttle are copies of the car's messages, sent to the camera.
// ES_DashStatus is a copy of the camera's, for the dash to show openpilot's set speed.
#define SUBARU_PG_LONG_TX_MSGS \
  {MSG_SUBARU_PG_ES_LKAS,     SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \
  {MSG_SUBARU_PG_ES_Distance, SUBARU_PG_MAIN_BUS, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_PG_ES_Brake,    SUBARU_PG_MAIN_BUS, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_PG_ES_Status,   SUBARU_PG_MAIN_BUS, 8, .check_relay = true, .disable_static_blocking = true}, \
  {MSG_SUBARU_PG_ES_DashStatus, SUBARU_PG_MAIN_BUS, 8, .check_relay = true}, \
  {MSG_SUBARU_PG_Brake_Type,  SUBARU_PG_CAM_BUS,  7, .check_relay = true}, \
  {MSG_SUBARU_PG_Throttle,    SUBARU_PG_CAM_BUS,  8, .check_relay = true}, \

// A copy of the car's CruiseControl that tells the camera cruise is off
#define SUBARU_PG_EYESIGHT_CRUISE_OFF_TX_MSGS \
  {MSG_SUBARU_PG_CruiseControl, SUBARU_PG_CAM_BUS, 8, .check_relay = true}, \

// A copy of the car's BodyInfo that tells the camera a door is open
#define SUBARU_PG_EYESIGHT_DOOR_OPEN_TX_MSGS \
  {MSG_SUBARU_PG_BodyInfo,    SUBARU_PG_CAM_BUS,  8, .check_relay = true}, \

// TODO: do checksum and counter checks after adding the signals to the outback dbc file
#define SUBARU_PG_COMMON_RX_CHECKS \
  {.msg = {{MSG_SUBARU_PG_Throttle,       SUBARU_PG_MAIN_BUS, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_PG_Steering_Torque, SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_PG_CruiseControl,   SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_PG_Wheel_Speeds,    SUBARU_PG_MAIN_BUS, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_PG_Brake_Pedal,     SUBARU_PG_MAIN_BUS, 4, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

#define SUBARU_PG_LONG_RX_CHECKS \
  {.msg = {{MSG_SUBARU_PG_Brake_Type,    SUBARU_PG_MAIN_BUS, 7, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_PG_ES_Brake,      SUBARU_PG_CAM_BUS,  8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
  {.msg = {{MSG_SUBARU_PG_ES_DashStatus, SUBARU_PG_CAM_BUS,  8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

static bool subaru_pg_seen_throttle_pedal(uint8_t pedal) {
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_PEDAL_HISTORY_LEN; i++) {
    seen |= safety.subaru_throttle_pedal[i] == pedal;
  }
  return seen;
}

static bool subaru_pg_seen_brake_pedal(bool pressed) {
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_PEDAL_HISTORY_LEN; i++) {
    seen |= safety.subaru_brake_pedal[i] == pressed;
  }
  return seen;
}

static uint32_t subaru_pg_pcb_warning(const CANPacket_t *msg) {
  const uint32_t SUBARU_PG_PCB_WARNING_BITS = 0x08010000U;  // bits 16 and 27 of ES_Brake
  return GET_BYTES_LE(msg, 0, 4) & SUBARU_PG_PCB_WARNING_BITS;
}

// The copy has to be one of the car's last messages, with nothing changed but cruise off (bit 49) and the parity (bit 8)
static bool subaru_pg_cruise_off_copy(const CANPacket_t *msg) {
  const uint32_t SUBARU_PG_PARITY_BIT = 0x100U;
  const uint32_t SUBARU_PG_CRUISE_ACTIVATED_BIT = 0x20000U;
  bool seen = false;
  for (uint8_t i = 0U; i < SUBARU_CRUISE_HISTORY_LEN; i++) {
    const bool low = (GET_BYTES_LE(msg, 0, 4) | SUBARU_PG_PARITY_BIT) == (safety.subaru_cruise_control[i][0] | SUBARU_PG_PARITY_BIT);
    const bool high = GET_BYTES_LE(msg, 4, 4) == (safety.subaru_cruise_control[i][1] & ~SUBARU_PG_CRUISE_ACTIVATED_BIT);
    seen |= low && high;
  }
  return seen;
}

// The copy has to be one of the car's last two messages. The only change can be one opened door (bit 24), never a closed
// one. While the camera has a collision event it has to be the real one.
static bool subaru_pg_door_open_copy(const CANPacket_t *msg) {
  const uint32_t SUBARU_PG_DOOR_OPEN_BIT = safety.subaru_aeb_event ? 0U : 0x1000000U;
  const uint32_t low = GET_BYTES_LE(msg, 0, 4);
  const uint32_t high = GET_BYTES_LE(msg, 4, 4);
  const bool last = (high == safety.subaru_body_info[1]) &&
                    ((low == safety.subaru_body_info[0]) || (low == (safety.subaru_body_info[0] | SUBARU_PG_DOOR_OPEN_BIT)));
  const bool prev = (high == safety.subaru_body_info_prev[1]) &&
                    ((low == safety.subaru_body_info_prev[0]) || (low == (safety.subaru_body_info_prev[0] | SUBARU_PG_DOOR_OPEN_BIT)));
  return last || prev;
}

// The copy has to be one of the camera's last two messages, with nothing changed but the set speed.
// A camera that believes cruise is off doesn't show it as active either, so then that bit can differ too.
static bool subaru_pg_seen_dash_status(const CANPacket_t *msg) {
  const uint32_t SUBARU_PG_SET_SPEED_MASK = safety_setup.subaru_eyesight_cruise_off ? 0xFF020000U : 0xFF000000U;
  const uint32_t low = GET_BYTES_LE(msg, 0, 4) | SUBARU_PG_SET_SPEED_MASK;
  const uint32_t high = GET_BYTES_LE(msg, 4, 4);
  const bool last = (low == (safety.subaru_dash_status[0] | SUBARU_PG_SET_SPEED_MASK)) && (high == safety.subaru_dash_status[1]);
  const bool prev = (low == (safety.subaru_dash_status_prev[0] | SUBARU_PG_SET_SPEED_MASK)) && (high == safety.subaru_dash_status_prev[1]);
  return last || prev;
}

static LongitudinalLimits subaru_pg_long_limits(void) {
  // Holding speed takes more throttle the faster the car goes, so a flat limit is too loose at low speed.
  // This keeps every car with a longitudinal tune under 2 m/s^2; check it before adding one.
  const struct lookup_t SUBARU_PG_MAX_GAS_LOOKUP = {
    {2.0f, 5.0f, 29.0f},           // m/s
    {2550.0f, 2916.0f, 4250.0f},
  };
  // 1 m/s fudge, so a frame openpilot already clipped isn't refused on an older speed sample
  const float fudged_speed = vehicle_speed_ms(safety.vehicle_speed.max) + 1.0f;

  const LongitudinalLimits limits = {
    .min_gas = 808,       // appears to be engine braking
    .max_gas = safety_min_int((int)safety_interpolate(SUBARU_PG_MAX_GAS_LOOKUP, fudged_speed), 4100),
    .inactive_gas = 1818, // this is zero acceleration
    .max_brake = 600,     // approx -3.5 m/s^2

    .min_transmission_rpm = 0,
    .max_transmission_rpm = 3600,
  };
  return limits;
}

static void subaru_preglobal_rx_hook(const CANPacket_t *msg) {
  if (msg_matches(msg, MSG_SUBARU_PG_Steering_Torque, SUBARU_PG_MAIN_BUS)) {
    int torque_driver_new = to_signed(GET_BYTES_LE(msg, 3, 2) >> 5, 11);
    torque_driver_new = safety_setup.subaru_pg_reversed_driver_torque ? -torque_driver_new : torque_driver_new;
    update_sample(&safety.torque_driver, torque_driver_new);
  }

  // enter controls on rising edge of ACC, exit controls on ACC off
  if (msg_matches(msg, MSG_SUBARU_PG_CruiseControl, SUBARU_PG_MAIN_BUS)) {
    bool cruise_engaged = GET_BIT(msg, 49U);
    pcm_cruise_check(cruise_engaged);
    safety.acc_main_on = GET_BIT(msg, 48U);

    safety.subaru_cruise_control[safety.subaru_cruise_control_idx][0] = GET_BYTES_LE(msg, 0, 4);
    safety.subaru_cruise_control[safety.subaru_cruise_control_idx][1] = GET_BYTES_LE(msg, 4, 4);
    safety.subaru_cruise_control_idx = (safety.subaru_cruise_control_idx + 1U) % SUBARU_CRUISE_HISTORY_LEN;
  }

  if (msg_matches(msg, MSG_SUBARU_PG_BodyInfo, SUBARU_PG_MAIN_BUS)) {
    safety.subaru_body_info_prev[0] = safety.subaru_body_info[0];
    safety.subaru_body_info_prev[1] = safety.subaru_body_info[1];
    safety.subaru_body_info[0] = GET_BYTES_LE(msg, 0, 4);
    safety.subaru_body_info[1] = GET_BYTES_LE(msg, 4, 4);
  }

  // update vehicle moving with any non-zero wheel speed
  if (msg_matches(msg, MSG_SUBARU_PG_Wheel_Speeds, SUBARU_PG_MAIN_BUS)) {
    safety.vehicle_moving = (GET_BYTES_LE(msg, 0, 4) | GET_BYTES_LE(msg, 4, 4)) != 0U;

    uint32_t speed = GET_BYTES_LE(msg, 0, 2) + GET_BYTES_LE(msg, 2, 2) + GET_BYTES_LE(msg, 4, 2) + GET_BYTES_LE(msg, 6, 2);
    UPDATE_VEHICLE_SPEED((float)speed / 4.0f * 0.0592f * KPH_TO_MS);
  }

  if (msg_matches(msg, MSG_SUBARU_PG_Brake_Pedal, SUBARU_PG_MAIN_BUS)) {
    safety.brake_pressed = ((GET_BYTES_LE(msg, 0, 4) >> 16) & 0xFFU) > 0U;
  }

  if (msg_matches(msg, MSG_SUBARU_PG_Brake_Type, SUBARU_PG_MAIN_BUS)) {
    safety.subaru_brake_pedal[safety.subaru_brake_pedal_idx] = GET_BIT(msg, 46U);
    safety.subaru_brake_pedal_idx = (safety.subaru_brake_pedal_idx + 1U) % SUBARU_PEDAL_HISTORY_LEN;
  }

  // Stock AEB. Bits 16 and 27 are the warning, bit 19 the braking stage. Bit 22 (Cruise_Brake_Active) with
  // cruise off is the pre-charge that leads them; normal ACC braking sets only that one, with cruise on.
  // The camera takes the brake when it asks for at least as much as openpilot, and keeps it while its event
  // still asks for pressure or it asks for more than openpilot. The warning can come without any pressure and
  // outlast the braking. The car has to keep seeing it, or it stops acknowledging it in Brake_Type and the
  // camera faults, which turns off AEB. So the camera also keeps the brake while neither asks for any.
  // Bits 18 and 25 come with full braking, or alone and without pressure when the driver brakes before the warning.
  // They have to reach the car too: the camera faulted 0.55 s after they didn't.
  if (msg_matches(msg, MSG_SUBARU_PG_ES_Brake, SUBARU_PG_CAM_BUS)) {
    // what the camera believes, not whether cruise is really on
    bool precharge = GET_BIT(msg, 22U) && (safety_setup.subaru_eyesight_cruise_off || !safety.cruise_engaged_prev);
    safety.subaru_pcb_warning_prev = safety.subaru_pcb_warning;
    safety.subaru_pcb_warning = subaru_pg_pcb_warning(msg);
    bool full_braking = GET_BIT(msg, 18U) || GET_BIT(msg, 25U);
    bool aeb_event = GET_BIT(msg, 19U) || full_braking || (safety.subaru_pcb_warning != 0U) || precharge;
    safety.subaru_aeb_event = aeb_event;
    int stock_brake = (int)GET_BYTES_LE(msg, 0, 2);
    if (safety.subaru_stock_aeb) {
      safety.subaru_stock_aeb = (aeb_event && ((stock_brake > 0) || (safety.subaru_brake == 0))) || (stock_brake > safety.subaru_brake);
    } else {
      safety.subaru_stock_aeb = aeb_event && (stock_brake >= safety.subaru_brake);
    }
  }

  if (msg_matches(msg, MSG_SUBARU_PG_ES_DashStatus, SUBARU_PG_CAM_BUS)) {
    safety.subaru_dash_status_prev[0] = safety.subaru_dash_status[0];
    safety.subaru_dash_status_prev[1] = safety.subaru_dash_status[1];
    safety.subaru_dash_status[0] = GET_BYTES_LE(msg, 0, 4);
    safety.subaru_dash_status[1] = GET_BYTES_LE(msg, 4, 4);
  }

  if (msg_matches(msg, MSG_SUBARU_PG_Throttle, SUBARU_PG_MAIN_BUS)) {
    safety.subaru_throttle_pedal[safety.subaru_throttle_pedal_idx] = msg->data[0];
    safety.subaru_throttle_pedal_idx = (safety.subaru_throttle_pedal_idx + 1U) % SUBARU_PEDAL_HISTORY_LEN;
    safety.gas_pressed = msg->data[0] != 0U;
  }
}

static bool subaru_preglobal_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits SUBARU_PG_STEERING_LIMITS = {
    .max_torque = 2047,
    .max_rt_delta = 940,
    .max_rate_up = 50,
    .max_rate_down = 70,
    .driver_torque_multiplier = 10,
    .driver_torque_allowance = 75,
    .type = TorqueDriverLimited,
  };

  bool tx = true;

  // steer cmd checks
  if (msg->addr == MSG_SUBARU_PG_ES_LKAS) {
    int desired_torque = -1 * to_signed((GET_BYTES_LE(msg, 0, 4) >> 8) & 0x1FFFU, 13);

    bool steer_req = GET_BIT(msg, 24U);

    if (steer_torque_cmd_checks(desired_torque, steer_req, SUBARU_PG_STEERING_LIMITS)) {
      tx = false;
    }
  }

  if (safety_setup.subaru_longitudinal) {
    const LongitudinalLimits limits = subaru_pg_long_limits();
    bool violation = false;

    if (msg->addr == MSG_SUBARU_PG_ES_Brake) {
      const int brake = (int)GET_BYTES_LE(msg, 0, 2);
      // only the camera may claim AEB. openpilot can relay the warning from the camera's last two messages
      const uint32_t false_warning = subaru_pg_pcb_warning(msg) & ~(safety.subaru_pcb_warning | safety.subaru_pcb_warning_prev);
      const bool aeb_claim = (false_warning != 0U) || GET_BIT(msg, 18U) || GET_BIT(msg, 19U) || GET_BIT(msg, 25U);
      violation = longitudinal_brake_checks(brake, limits) || aeb_claim;
      // a refused brake can't hold off stock AEB
      safety.subaru_brake = violation ? 0 : brake;
      violation |= safety.subaru_stock_aeb;
    }

    if (msg->addr == MSG_SUBARU_PG_ES_Distance) {
      const uint32_t throttle = GET_BYTES_LE(msg, 0, 2);
      // the bits above the throttle are always 1 on stock; 2 was seen commanding full throttle
      const bool stock_top_bits = (throttle >> 13) == 1U;
      const uint32_t gas = throttle & 0x1FFFU;
      violation = longitudinal_gas_checks((int)gas, limits) || !stock_top_bits || safety.subaru_stock_aeb;
    }

    if (msg->addr == MSG_SUBARU_PG_ES_Status) {
      violation = longitudinal_transmission_rpm_checks((int)GET_BYTES_LE(msg, 2, 2), limits) || safety.subaru_stock_aeb;
    }

    if (msg->addr == MSG_SUBARU_PG_ES_DashStatus) {
      violation = !subaru_pg_seen_dash_status(msg);
    }

    if (msg->addr == MSG_SUBARU_PG_CruiseControl) {
      violation = !subaru_pg_cruise_off_copy(msg);
    }

    if (msg->addr == MSG_SUBARU_PG_BodyInfo) {
      violation = !subaru_pg_door_open_copy(msg);
    }

    // the copies sent to the camera must carry the driver's real pedals
    if (msg->addr == MSG_SUBARU_PG_Brake_Type) {
      violation = !subaru_pg_seen_brake_pedal(GET_BIT(msg, 46U));
    }

    if (msg->addr == MSG_SUBARU_PG_Throttle) {
      // except for a small gas tap that releases the camera's standstill hold
      const bool hold_release_tap = (msg->data[0] == 5U) && safety.controls_allowed && (vehicle_speed_ms(safety.vehicle_speed.max) < 2.0f);
      violation = !subaru_pg_seen_throttle_pedal(msg->data[0]) && !hold_release_tap;
    }

    if (violation) {
      tx = false;
    }
  }

  return tx;
}

static bool subaru_preglobal_fwd_hook(int bus_num, int addr) {
  const uint32_t es_addr = (uint32_t)addr;
  const bool es_long = (es_addr == MSG_SUBARU_PG_ES_Distance) || (es_addr == MSG_SUBARU_PG_ES_Brake) || (es_addr == MSG_SUBARU_PG_ES_Status);
  return ((unsigned int)bus_num == SUBARU_PG_CAM_BUS) && es_long && safety_setup.subaru_longitudinal && !safety.subaru_stock_aeb;
}

static safety_config subaru_preglobal_init(uint16_t param) {
  static const CanMsg SUBARU_PG_TX_MSGS[] = {
    SUBARU_PG_COMMON_TX_MSGS
  };

  static const CanMsg subaru_pg_stop_and_go_tx_msgs[] = {
    SUBARU_PG_COMMON_TX_MSGS
    SUBARU_PG_STOP_AND_GO_TX_MSGS
  };

  static const CanMsg SUBARU_PG_LONG_TX_MSGS_LIST[] = {
    SUBARU_PG_LONG_TX_MSGS
  };

  static const CanMsg SUBARU_PG_LONG_EYESIGHT_CRUISE_OFF_TX_MSGS_LIST[] = {
    SUBARU_PG_LONG_TX_MSGS
    SUBARU_PG_EYESIGHT_CRUISE_OFF_TX_MSGS
  };

  static const CanMsg SUBARU_PG_LONG_EYESIGHT_DOOR_OPEN_TX_MSGS_LIST[] = {
    SUBARU_PG_LONG_TX_MSGS
    SUBARU_PG_EYESIGHT_CRUISE_OFF_TX_MSGS
    SUBARU_PG_EYESIGHT_DOOR_OPEN_TX_MSGS
  };

  static const RxCheck subaru_preglobal_rx_checks[] = {
    SUBARU_PG_COMMON_RX_CHECKS
  };

  static const RxCheck subaru_preglobal_long_rx_checks[] = {
    SUBARU_PG_COMMON_RX_CHECKS
    SUBARU_PG_LONG_RX_CHECKS
  };

  // the car sends BodyInfo every 1.2 s
  static const RxCheck subaru_preglobal_door_open_rx_checks[] = {
    SUBARU_PG_COMMON_RX_CHECKS
    SUBARU_PG_LONG_RX_CHECKS
    {.msg = {{MSG_SUBARU_PG_BodyInfo,      SUBARU_PG_MAIN_BUS, 8, 1U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true, .ignore_frequency_check = true}, { 0 }, { 0 }}},
  };

  subaru_common_init();

  const uint16_t SUBARU_PG_PARAM_REVERSED_DRIVER_TORQUE = 4;

  safety_setup.subaru_pg_reversed_driver_torque = GET_FLAG(param, SUBARU_PG_PARAM_REVERSED_DRIVER_TORQUE);

  safety_setup.subaru_longitudinal = false;
#ifdef ALLOW_DEBUG
  const uint16_t SUBARU_PG_PARAM_LONGITUDINAL = 2;
  safety_setup.subaru_longitudinal = GET_FLAG(param, SUBARU_PG_PARAM_LONGITUDINAL);
#endif

  safety_config ret = safety_setup.subaru_stop_and_go ? BUILD_SAFETY_CFG(subaru_preglobal_rx_checks, subaru_pg_stop_and_go_tx_msgs) : \
                                           BUILD_SAFETY_CFG(subaru_preglobal_rx_checks, SUBARU_PG_TX_MSGS);
  if (safety_setup.subaru_longitudinal) {
    ret = safety_setup.subaru_eyesight_cruise_off ? BUILD_SAFETY_CFG(subaru_preglobal_long_rx_checks, SUBARU_PG_LONG_EYESIGHT_CRUISE_OFF_TX_MSGS_LIST) : \
                                                    BUILD_SAFETY_CFG(subaru_preglobal_long_rx_checks, SUBARU_PG_LONG_TX_MSGS_LIST);
    if (safety_setup.subaru_eyesight_cruise_off && safety_setup.subaru_eyesight_door_open) {
      ret = BUILD_SAFETY_CFG(subaru_preglobal_door_open_rx_checks, SUBARU_PG_LONG_EYESIGHT_DOOR_OPEN_TX_MSGS_LIST);
    }
  }
  return ret;
}

const safety_hooks subaru_preglobal_hooks = {
  .init = subaru_preglobal_init,
  .rx = subaru_preglobal_rx_hook,
  .tx = subaru_preglobal_tx_hook,
  .fwd = subaru_preglobal_fwd_hook,
};

#endif  // SAFETY_MODES_SUBARU_PREGLOBAL_H
