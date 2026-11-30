/**
 * @file battery_message.hpp
 * @brief The base's battery, which the MIB publishes to ROS 2: sensor_msgs/BatteryState on
 * /base/battery_state.
 *
 * - C++20. Each struct IS the wire layout: XCDR1, fields in declaration order.
 * - A standard ROS 2 type, on purpose: `ros2 topic echo`, rosbag2 and any battery monitor
 *   read it as is. So the names are the ROS 2 wire names, and there is no mirror .msg on
 *   rammp-interfaces-ros2: the ROS definition is the source of truth, and the struct here
 *   mirrors it field for field (identical on Humble and Jazzy).
 * - The MIB reads the voltage from the leg actuators' MCP266 controllers over CAN (their
 *   main battery input). It measures nothing else: as sensor_msgs/BatteryState asks, every
 *   float it does not measure is NaN, and the power supply enums are UNKNOWN.
 *
 * Example (espp, `rtps` a started espp::RtpsParticipant): the MIB publishing the battery
 *
 *   espp::Publisher<rammp::BatteryState> battery_pub(
 *       rtps, {.topic = rammp::kBaseBatteryState.name,
 *              .type_name = rammp::kBaseBatteryState.type,
 *              .reliability = espp::RtpsParticipant::Reliability::RELIABLE});
 */

#ifndef RAMMP_RTPS_BATTERY_MESSAGE_HPP
#define RAMMP_RTPS_BATTERY_MESSAGE_HPP

#include <cstdint>
#include <string>
#include <vector>

#include "messages/header.hpp"
#include "messages/topic.hpp"

/* -------------------------------------------------------------------------
 * Topics and types: ROS 2 wire names (see the file comment). Under the "base" namespace,
 * like the base's odometry (odometry_message.hpp).
 * ---------------------------------------------------------------------- */

/* MIB -> anyone. Reliable: a ROS 2 subscriber's default QoS is reliable, and a best-effort
   writer never matches a reliable reader. */
#define RAMMP_ROS_TOPIC_BASE_BATTERY_STATE "rt/base/battery_state"
#define RAMMP_ROS_TYPE_BATTERY_STATE "sensor_msgs::msg::dds_::BatteryState_"

namespace rammp {

struct BatteryState;

inline constexpr Topic<BatteryState> kBaseBatteryState{RAMMP_ROS_TOPIC_BASE_BATTERY_STATE,
                                                       RAMMP_ROS_TYPE_BATTERY_STATE};

/* -------------------------------------------------------------------------
 * sensor_msgs/BatteryState's constants. uint8 on the wire, so plain constants rather than
 * enum classes: the struct fields stay the ROS types.
 * ---------------------------------------------------------------------- */

/** power_supply_status */
inline constexpr uint8_t kPowerSupplyStatusUnknown = 0;
inline constexpr uint8_t kPowerSupplyStatusCharging = 1;
inline constexpr uint8_t kPowerSupplyStatusDischarging = 2;
inline constexpr uint8_t kPowerSupplyStatusNotCharging = 3;
inline constexpr uint8_t kPowerSupplyStatusFull = 4;

/** power_supply_health */
inline constexpr uint8_t kPowerSupplyHealthUnknown = 0;
inline constexpr uint8_t kPowerSupplyHealthGood = 1;
inline constexpr uint8_t kPowerSupplyHealthOverheat = 2;
inline constexpr uint8_t kPowerSupplyHealthDead = 3;
inline constexpr uint8_t kPowerSupplyHealthOvervoltage = 4;
inline constexpr uint8_t kPowerSupplyHealthUnspecFailure = 5;
inline constexpr uint8_t kPowerSupplyHealthCold = 6;
inline constexpr uint8_t kPowerSupplyHealthWatchdogTimerExpire = 7;
inline constexpr uint8_t kPowerSupplyHealthSafetyTimerExpire = 8;

/** power_supply_technology */
inline constexpr uint8_t kPowerSupplyTechnologyUnknown = 0;
inline constexpr uint8_t kPowerSupplyTechnologyNimh = 1;
inline constexpr uint8_t kPowerSupplyTechnologyLion = 2;
inline constexpr uint8_t kPowerSupplyTechnologyLipo = 3;
inline constexpr uint8_t kPowerSupplyTechnologyLife = 4;
inline constexpr uint8_t kPowerSupplyTechnologyNicd = 5;
inline constexpr uint8_t kPowerSupplyTechnologyLimn = 6;

/* -------------------------------------------------------------------------
 * Messages
 * ---------------------------------------------------------------------- */

/** sensor_msgs/BatteryState: one battery's state. NaN = not measured. */
struct BatteryState {
  Header header;                       /**< stamp: when the voltage was read; frame_id: "" */
  float voltage;                       /**< V */
  float temperature;                   /**< C */
  float current;                       /**< A, negative while discharging */
  float charge;                        /**< Ah */
  float capacity;                      /**< Ah, last full charge */
  float design_capacity;               /**< Ah */
  float percentage;                    /**< 0..1 */
  uint8_t power_supply_status;         /**< kPowerSupplyStatus* */
  uint8_t power_supply_health;         /**< kPowerSupplyHealth* */
  uint8_t power_supply_technology;     /**< kPowerSupplyTechnology* */
  bool present;                        /**< the battery is there */
  std::vector<float> cell_voltage;     /**< V per cell; empty if not measured */
  std::vector<float> cell_temperature; /**< C per cell; empty if not measured */
  std::string location;                /**< where the battery is */
  std::string serial_number;           /**< "" if unknown */
};

} // namespace rammp

#endif /* RAMMP_RTPS_BATTERY_MESSAGE_HPP */
