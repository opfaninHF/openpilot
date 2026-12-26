#pragma once

#include "opendbc/safety/declarations.h"

// GWM Tank 500 and Haval Raptor 2023-24.
// Bus 0 = vehicle (powertrain/chassis/ESP/EPS), bus 2 = front camera/ADAS.
// The stock camera originates ACC_CMD/STEER_CMD/LATERAL_STATE on bus 2.
// Vehicle-side stalk and EPS feedback travel to the camera. Stock longitudinal
// commands resume when the host releases control or its active commands stop.

#define GWM_MAIN_BUS 0U
#define GWM_CAM_BUS  2U

#define GWM_ADDR_ACC_CMD        0x143U
#define GWM_ADDR_STEER_CMD      0x12BU
#define GWM_ADDR_STALK          0x0A1U
#define GWM_ADDR_WHEEL_SPEEDS   0x13BU
#define GWM_ADDR_STEER_RELATED  0x147U
#define GWM_ADDR_STEER_ANGLE    0x15BU
#define GWM_ADDR_OVERALL        0x060U
#define GWM_ADDR_ACC            0x2ABU

// safetyParam bits (mirror GwmSafetyFlags in values.py)
#define GWM_LONG_CONTROL     1U
#define GWM_LONG_KEEP        2U
#define GWM_LONG_STATE_OWNER 4U
#define GWM_STALK_BLIND      8U

#define GWM_STEER_MAX        253
#define GWM_STEER_DELTA_UP   4
#define GWM_STEER_DELTA_DOWN 6
#define GWM_STEER_DRIVER_ALLOWANCE 50
#define GWM_STEER_DRIVER_MULTIPLIER 2

// Per-car longitudinal scaling is carried in safetyParam (see values.py), not
// hardcoded, so one safety model serves every GWM platform:
//   bits 0-3  : GwmSafetyFlags
//   bits 4-11 : brake neutral raw byte (b13 for 0% brake)
//   bits 12-15: gas neutral raw / 16 (GAS_CMD raw for a 0% request)
#define GWM_MAX_GAS_RAW      8000  // upper backstop on the 13-bit GAS_CMD field
// Strongest brake the host may command, as a fraction of the neutral byte. The
// stock/controller brake ladder tops out near 75% of neutral; 768/1000 keeps the
// Tank limit at its historical 139 counts (181 * 768 / 1000 = 139).
#define GWM_BRAKE_MAX_NUM    768U
#define GWM_BRAKE_MAX_DEN    1000U

static uint8_t gwm_brake_neutral = 181U;
static uint8_t gwm_gas_neutral = 192U;
static bool gwm_raptor = false;

static const TorqueSteeringLimits GWM_STEER_LIMITS = {
  .max_torque = GWM_STEER_MAX,
  .max_rate_up = GWM_STEER_DELTA_UP,
  .max_rate_down = GWM_STEER_DELTA_DOWN,
  .max_rt_delta = 52,  // at most 13 updates in the 250 ms window at 50 Hz
  .driver_torque_allowance = GWM_STEER_DRIVER_ALLOWANCE,
  .driver_torque_multiplier = GWM_STEER_DRIVER_MULTIPLIER,
  .type = TorqueDriverLimited,
};

static bool gwm_longitudinal = false;
static bool gwm_long_keep = false;
static bool gwm_long_state_owner = false;
#define GWM_TX_TIMEOUT_US 40000U  // two 50 Hz command intervals

typedef struct {
  uint8_t first;
  uint8_t first_xor;
  uint8_t second;
  uint8_t second_xor;
} GwmRxBlocks;

// Each selected block covers the measured signals and its rolling counter.
static GwmRxBlocks gwm_rx_blocks(int addr) {
  GwmRxBlocks blocks = {8U, 0x95U, 16U, 0xAEU};  // pedals
  if (addr == GWM_ADDR_STALK) {
    blocks = (GwmRxBlocks){0U, 0x2DU, 0U, 0x2DU};
  } else if (addr == GWM_ADDR_WHEEL_SPEEDS) {
    blocks = (GwmRxBlocks){0U, 0x7FU, 40U, 0x1AU};
  } else if (addr == GWM_ADDR_STEER_RELATED) {
    blocks = (GwmRxBlocks){0U, 0xCEU, 8U, 0x61U};
  } else if (addr == GWM_ADDR_ACC) {
    blocks = (GwmRxBlocks){8U, 0x25U, 16U, 0x40U};
  } else if (addr == GWM_ADDR_ACC_CMD) {
    // The command frame carries a third synchronized counter/checksum block;
    // command_integrity() validates all three before the frame is observed.
    blocks = (GwmRxBlocks){8U, 0xEFU, 24U, 0x87U};
  }
  return blocks;
}

static uint8_t gwm_block_checksum(const CANPacket_t *msg, uint8_t start, uint8_t xorout) {
  uint8_t crc = 0U;
  for (uint8_t i = 1U; i < 8U; i++) {
    crc = crc8_update(crc, msg->data[start + i], 0x1DU);
  }
  return crc ^ xorout;
}

// A damaged host payload cannot take over forwarding from the factory camera.
static bool gwm_command_integrity(const CANPacket_t *msg) {
  bool acc = msg->addr == GWM_ADDR_ACC_CMD;
  uint8_t count = msg->data[15] & 0xFU;
  bool valid = (count < 15U) && (count == (msg->data[23] & 0xFU));
  if (acc) {
    valid = valid && (count == (msg->data[31] & 0xFU));
  } else {
    int torque_raw = to_signed((int)(((msg->data[12] & 0x7FU) << 3U) | (msg->data[13] >> 5U)), 10);
    uint8_t dir = msg->data[12] >> 7U;
    uint8_t req = (msg->data[15] >> 5U) & 1U;
    uint8_t reflected = (uint8_t)(((msg->data[9] & 3U) << 6U) | (msg->data[10] >> 2U));
    uint8_t basic = (60U - count - (8U * req) - (2U * dir) + (req * dir)) & 0x3FU;
    valid = valid && ((dir != 0U) == (torque_raw > 0)) && (reflected == (uint8_t)(-torque_raw)) && ((msg->data[9] >> 2U) == basic);
  }
  const uint8_t xors[7] = {0U, acc ? 0xEFU : 0x9BU, acc ? 0x8AU : (gwm_raptor ? 0xD5U : 0x34U), acc ? 0x87U : 0U, 0U, 0U, 0U};
  for (uint8_t i = 0U; i < 7U; i++) {
    uint8_t start = i * 8U;
    valid = valid && (msg->data[start] == gwm_block_checksum(msg, start, xors[i]));
  }
  return valid;
}

static uint32_t gwm_new_get_checksum(const CANPacket_t *msg) {
  GwmRxBlocks b = gwm_rx_blocks(msg->addr);
  return ((uint32_t)msg->data[b.first] << 8U) | msg->data[b.second];
}

static uint32_t gwm_new_compute_checksum(const CANPacket_t *msg) {
  GwmRxBlocks b = gwm_rx_blocks(msg->addr);
  return ((uint32_t)gwm_block_checksum(msg, b.first, b.first_xor) << 8U) | gwm_block_checksum(msg, b.second, b.second_xor);
}

static uint8_t gwm_new_get_counter(const CANPacket_t *msg) {
  GwmRxBlocks b = gwm_rx_blocks(msg->addr);
  return msg->data[b.first + 7U] & 0xFU;
}

static bool gwm_new_counters_valid(const CANPacket_t *msg) {
  GwmRxBlocks b = gwm_rx_blocks(msg->addr);
  uint8_t counter = gwm_new_get_counter(msg);
  return (counter < 15U) && (counter == (msg->data[b.second + 7U] & 0xFU));
}

static void gwm_new_observe_fwd(const CANPacket_t *msg) {
  if ((msg->bus == GWM_CAM_BUS) && (msg->addr == GWM_ADDR_ACC_CMD) && (GET_LEN(msg) == 64U) &&
      gwm_command_integrity(msg)) {
    int domain = msg->data[9] & 0x1FU;
    int state = msg->data[19] >> 4U;
    // Factory transition, brake hold, or settled hold. The camera owns this sequence.
    if (gwm_raptor) {
      safety.gwm_stock_holds_control = (state == 0) && ((domain == 20) || (domain == 21) || (domain == 25));
    } else {
      safety.gwm_stock_holds_control = ((domain == 20) && (state == 5)) || ((domain == 25) && ((state == 6) || (state == 7)));
    }
    // In the legacy handoff mode the factory camera owns hold transitions.
    // Host-owner mode keeps the host command latch active and lets the TX
    // hook arbitrate by forwarding only one ACC_CMD source at a time.
    if (safety.gwm_stock_holds_control && !gwm_long_state_owner) {
      safety.gwm_acc_tx_active = false;
    }
  }
}

static void gwm_new_rx_hook(const CANPacket_t *msg) {
  gwm_new_observe_fwd(msg);

  if (msg->bus == GWM_MAIN_BUS) {
    // The momentary AP enable stalk arms host control. Cancel always disarms.
    if (msg->addr == GWM_ADDR_STALK) {
      bool ap_cancel = GET_BIT(msg, 46U);
      bool ap_enable = GET_BIT(msg, 47U);
      if (ap_cancel) {
        safety.controls_allowed = false;
        safety.gwm_ap_enable_armed = false;
      } else if (safety.brake_pressed) {
        safety.gwm_ap_enable_armed = false;
      } else if (ap_enable) {
        if (!safety.gwm_ap_enable_prev) {
          safety.gwm_ap_enable_armed = true;
        }
      } else if (safety.gwm_ap_enable_prev && safety.gwm_ap_enable_armed) {
        // AP enable is momentary; engage only after a clean press/release.
        safety.controls_allowed = true;
        safety.gwm_ap_enable_armed = false;
      }
      safety.gwm_ap_enable_prev = ap_enable;
    }

    // driver torque (0x147, 11-bit signed at b9/b10)
    if (msg->addr == GWM_ADDR_STEER_RELATED) {
      int torque_driver_new = (int)(((msg->data[9] & 0x7FU) << 4U) | (msg->data[10] >> 4U));
      torque_driver_new = to_signed(torque_driver_new, 11);
      update_sample(&safety.torque_driver, torque_driver_new);
    }

    // gas / brake (0x060)
    if (msg->addr == GWM_ADDR_OVERALL) {
      safety.gas_pressed = msg->data[9] != 0U;          // GAS_POSITION raw
      safety.brake_pressed = GET_BIT(msg, 86U);          // BRAKE_PRESSED
    }

    // Each wheel has an unsigned 13-bit speed. Any rolling wheel means moving.
    if (msg->addr == GWM_ADDR_WHEEL_SPEEDS) {
      uint32_t fl = (uint32_t)(((msg->data[1] & 0x1FU) << 8U) | msg->data[2]);
      uint32_t fr = (uint32_t)(((msg->data[3] & 0x1FU) << 8U) | msg->data[4]);
      uint32_t rl = (uint32_t)(((msg->data[41] & 0x1FU) << 8U) | msg->data[42]);
      uint32_t rr = (uint32_t)(((msg->data[43] & 0x1FU) << 8U) | msg->data[44]);
      uint32_t total = fl + fr + rl + rr;
      safety.vehicle_moving = total > 0U;
      UPDATE_VEHICLE_SPEED(((float)total / 4.0F) * 0.05924739F * KPH_TO_MS);
    }
  }

  // cruise state from the camera ACC message (0x2AB)
  if ((msg->bus == GWM_CAM_BUS) && (msg->addr == GWM_ADDR_ACC)) {
    int cruise_state = (msg->data[18] >> 3U) & 0x7U;   // CRUISE_STATE_2
    bool cruise_engaged = (cruise_state == 3) || (cruise_state == 5);
    // Stock ACC is not an engagement source; the AP stalk owns that transition.
    if (!cruise_engaged && safety.cruise_engaged_prev && !gwm_long_keep) {
      safety.controls_allowed = false;
    }
    safety.cruise_engaged_prev = cruise_engaged;
  }

  // Driver override: brake releases both axes. Accelerator only releases the
  // longitudinal command so lateral control can remain engaged.
  if (safety.brake_pressed) {
    safety.controls_allowed = false;
    safety.gwm_ap_enable_armed = false;
  }
  if (safety.gas_pressed) {
    // Hand throttle authority back to the driver without dropping steering.
    safety.gwm_acc_tx_active = false;
  }
  if (!safety.controls_allowed) {
    safety.gwm_acc_tx_active = false;
    safety.gwm_steer_tx_active = false;
  }
}

static bool gwm_new_tx_hook(const CANPacket_t *msg) {
  bool allowed = false;

  if ((msg->addr == GWM_ADDR_STEER_CMD) && gwm_command_integrity(msg)) {
    // 10-bit signed torque (offset 1) at b12 low7 + b13 high3
    int raw = (int)(((msg->data[12] & 0x7FU) << 3U) | (msg->data[13] >> 5U));
    int torque = to_signed(raw, 10) + 1;
    bool steer_req = GET_BIT(msg, 125U);

    bool violation = steer_torque_cmd_checks(torque, steer_req, GWM_STEER_LIMITS);
    allowed = safety.controls_allowed && !violation;
    if (allowed) {
      safety.gwm_steer_last_tx_us = microsecond_timer_get();
      safety.gwm_steer_tx_active = steer_req;
    }
  }

  if ((msg->addr == GWM_ADDR_ACC_CMD) && gwm_command_integrity(msg)) {
    int acc_mode = msg->data[17] >> 4U;
    int long_state = msg->data[19] >> 4U;
    int domain = msg->data[9] & 0x1FU;
    int brake_magnitude = (int)gwm_brake_neutral - (int)msg->data[13];
    int gas_raw = (int)(((msg->data[27] & 0x1FU) << 8U) | msg->data[28]);
    int standstill_1 = (msg->data[12] >> 5U) & 1U;
    int standstill_2 = (msg->data[27] >> 5U) & 7U;
    int standstill_3 = (msg->data[29] >> 7U) & 1U;
    bool gas_request = (domain == 12) && (brake_magnitude == 0);
    bool brake_request = (domain == 13) && (gas_raw == (int)gwm_gas_neutral);
    bool demand;
    bool release;
    if (gwm_raptor) {
      bool stock_state = (long_state == 0) && (acc_mode == 0) && (standstill_1 == 0) && (standstill_2 == 4);
      demand = stock_state && ((gas_request && (standstill_3 == 1)) ||
                               (brake_request && (standstill_3 == 0)));
      // Raptor releases by stopping host ACC_CMD transmission; the factory
      // camera frame is then forwarded again by the 40 ms TX timeout.
      release = false;
    } else {
      demand = (long_state == 3) && (gas_request || brake_request);
      release = (long_state == 2) && gas_request && (gas_raw == (int)gwm_gas_neutral);
    }
    const LongitudinalLimits limits = {
      .max_accel = 0, .min_accel = 0, .inactive_accel = 0,
      .max_gas = GWM_MAX_GAS_RAW, .min_gas = gwm_gas_neutral, .inactive_gas = gwm_gas_neutral,
      .max_brake = (int)(((uint32_t)gwm_brake_neutral * GWM_BRAKE_MAX_NUM) / GWM_BRAKE_MAX_DEN),
      .max_transmission_rpm = 0, .min_transmission_rpm = 0, .inactive_transmission_rpm = 0,
      .inactive_speed = 0,
    };
    bool violation = longitudinal_brake_checks(brake_magnitude, limits);
    violation |= longitudinal_gas_checks(gas_raw, limits);
    bool valid_acc_mode = gwm_raptor ? (acc_mode == 0) : (acc_mode == 2);
    allowed = valid_acc_mode && (demand || release) && (brake_magnitude >= 0) && !violation &&
              safety.controls_allowed && gwm_longitudinal &&
              (gwm_long_state_owner || !safety.gwm_stock_holds_control) && !safety.gas_pressed;
    if (allowed) {
      safety.gwm_acc_last_tx_us = microsecond_timer_get();
      safety.gwm_acc_tx_active = demand;
    }
  }

  if (msg->addr == GWM_ADDR_STALK) {
    // The host requests cancel or resume. Real stalk traffic uses the forwarding path.
    bool cancel = GET_BIT(msg, 46U);
    bool resume = GET_BIT(msg, 47U);
    allowed = ((cancel && !resume) || (resume && !cancel && safety.controls_allowed && !safety.vehicle_moving)) &&
              ((msg->data[7] & 0xFU) < 15U) && (msg->data[0] == gwm_block_checksum(msg, 0U, 0x2DU));
  }

  return allowed;
}

static bool gwm_new_fwd_hook(int bus_num, int addr) {
  bool block_msg = false;
  if ((bus_num == GWM_CAM_BUS) && safety.controls_allowed) {
    if (addr == GWM_ADDR_STEER_CMD) {
      if (safety_get_ts_elapsed(microsecond_timer_get(), safety.gwm_steer_last_tx_us) >= GWM_TX_TIMEOUT_US) {
        safety.gwm_steer_tx_active = false;
      }
      block_msg = safety.gwm_steer_tx_active;
    }
    if (addr == GWM_ADDR_ACC_CMD) {
      if (safety_get_ts_elapsed(microsecond_timer_get(), safety.gwm_acc_last_tx_us) >= GWM_TX_TIMEOUT_US) {
        safety.gwm_acc_tx_active = false;
      }
      block_msg = safety.gwm_acc_tx_active;
    }
  }
  return block_msg;
}

static safety_config gwm_new_init(uint16_t param) {
  // Only the two explicit Tank/Raptor calibration profiles are accepted here.
  uint16_t profile = param >> 4U;
  gwm_raptor = profile == 140U;
  bool tank = profile == ((12U << 8U) | 181U);
  gwm_longitudinal = ((param & GWM_LONG_CONTROL) != 0U) && (tank || gwm_raptor);
  gwm_long_keep = (param & GWM_LONG_KEEP) != 0U;
  gwm_long_state_owner = ((param & GWM_LONG_STATE_OWNER) != 0U) && gwm_longitudinal;
  safety.gwm_ap_enable_prev = false;
  safety.gwm_ap_enable_armed = false;
  gwm_brake_neutral = gwm_raptor ? 140U : 181U;
  gwm_gas_neutral = gwm_raptor ? 0U : 192U;
  safety.gwm_acc_tx_active = false;
  safety.gwm_acc_last_tx_us = 0U;
  safety.gwm_steer_tx_active = false;
  safety.gwm_steer_last_tx_us = 0U;
  safety.gwm_stock_holds_control = false;

  static RxCheck gwm_rx_checks[] = {
    {.msg = {{GWM_ADDR_STALK, GWM_MAIN_BUS, 8, 100U, .max_counter = 14U}, {0}, {0}}},
    {.msg = {{GWM_ADDR_WHEEL_SPEEDS, GWM_MAIN_BUS, 64, 50U, .max_counter = 14U}, {0}, {0}}},
    {.msg = {{GWM_ADDR_STEER_RELATED, GWM_MAIN_BUS, 64, 50U, .max_counter = 14U}, {0}, {0}}},
    {.msg = {{GWM_ADDR_OVERALL, GWM_MAIN_BUS, 64, 100U, .max_counter = 14U}, {0}, {0}}},
    {.msg = {{GWM_ADDR_ACC_CMD, GWM_CAM_BUS, 64, 50U, .max_counter = 14U}, {0}, {0}}},
    {.msg = {{GWM_ADDR_ACC, GWM_CAM_BUS, 64, 10U, .max_counter = 14U}, {0}, {0}}},
  };

  static CanMsg gwm_tx_msgs[] = {
    {GWM_ADDR_ACC_CMD, GWM_MAIN_BUS, 64, .check_relay = false},
    {GWM_ADDR_STEER_CMD, GWM_MAIN_BUS, 64, .check_relay = false},
    {GWM_ADDR_STALK, GWM_CAM_BUS, 8, .check_relay = false},
  };

  safety_config cfg = BUILD_SAFETY_CFG(gwm_rx_checks, gwm_tx_msgs);
  return cfg;
}

// Keep the original Haval H6 safety model available. Its identifiers are
// prefixed at include time so both protocol generations can share SafetyModel.gwm.
#undef GWM_ADAS_ACTIVATION
#undef GWM_GAS
#undef GWM_BRAKE
#undef GWM_SPEED
#undef GWM_RX_STEER_RELATED
#undef GWM_STEER_CMD
#undef GWM_CRUISE
#undef GWM_LONG_CONTROL
#undef GWM_BLIND_SPOT
#undef GWM_HUD
#undef GWM_MAIN_BUS
#undef GWM_CAMERA_BUS
#define gwm_get_counter gwm_legacy_get_counter
#define gwm_get_checksum gwm_legacy_get_checksum
#define gwm_compute_checksum gwm_legacy_compute_checksum
#define gwm_rx_hook gwm_legacy_rx_hook
#define gwm_tx_hook gwm_legacy_tx_hook
#define gwm_init gwm_legacy_init
#define gwm_hooks gwm_legacy_hooks
#include "opendbc/safety/modes/gwm_legacy.h"
#undef GWM_ADAS_ACTIVATION
#undef GWM_GAS
#undef GWM_BRAKE
#undef GWM_SPEED
#undef GWM_RX_STEER_RELATED
#undef GWM_STEER_CMD
#undef GWM_CRUISE
#undef GWM_LONG_CONTROL
#undef GWM_BLIND_SPOT
#undef GWM_HUD
#undef GWM_MAIN_BUS
#undef GWM_CAMERA_BUS
#undef gwm_get_counter
#undef gwm_get_checksum
#undef gwm_compute_checksum
#undef gwm_rx_hook
#undef gwm_tx_hook
#undef gwm_init
#undef gwm_hooks

static bool gwm_new_protocol = false;

static uint8_t gwm_get_counter(const CANPacket_t *msg) {
  return gwm_new_protocol ? gwm_new_get_counter(msg) : gwm_legacy_get_counter(msg);
}

static uint32_t gwm_get_checksum(const CANPacket_t *msg) {
  return gwm_new_protocol ? gwm_new_get_checksum(msg) : gwm_legacy_get_checksum(msg);
}

static uint32_t gwm_compute_checksum(const CANPacket_t *msg) {
  return gwm_new_protocol ? gwm_new_compute_checksum(msg) : gwm_legacy_compute_checksum(msg);
}

static bool gwm_get_quality_flag_valid(const CANPacket_t *msg) {
  return !gwm_new_protocol || gwm_new_counters_valid(msg);
}

static void gwm_rx_hook(const CANPacket_t *msg) {
  if (gwm_new_protocol) {
    gwm_new_rx_hook(msg);
  } else {
    gwm_legacy_rx_hook(msg);
  }
}

static bool gwm_tx_hook(const CANPacket_t *msg) {
  return gwm_new_protocol ? gwm_new_tx_hook(msg) : gwm_legacy_tx_hook(msg);
}

static bool gwm_fwd_hook(int bus_num, int addr) {
  return gwm_new_protocol && gwm_new_fwd_hook(bus_num, addr);
}

static safety_config gwm_init(uint16_t param) {
  uint16_t profile = param >> 4U;
  gwm_new_protocol = (profile == ((12U << 8U) | 181U)) || (profile == 140U);
  return gwm_new_protocol ? gwm_new_init(param) : gwm_legacy_init(param);
}

const safety_hooks gwm_hooks = {
  .init = gwm_init,
  .rx = gwm_rx_hook,
  .tx = gwm_tx_hook,
  .fwd = gwm_fwd_hook,
  .get_counter = gwm_get_counter,
  .get_checksum = gwm_get_checksum,
  .compute_checksum = gwm_compute_checksum,
  .get_quality_flag_valid = gwm_get_quality_flag_valid,
};
