/**
 * @file imu_message.hpp
 * @brief The base's IMU, which the MIB publishes to ROS 2: sensor_msgs/Imu on /base/imu.
 *
 * - C++20. Each struct IS the wire layout: XCDR1, fields in declaration order.
 * - A standard ROS 2 type, on purpose: `ros2 topic echo`, rosbag2, robot_localization and
 *   imu_tools read it as is. So the names are the ROS 2 wire names, and there is no mirror
 *   .msg on rammp-interfaces-ros2: the ROS definition is the source of truth, and the struct
 *   here mirrors it field for field (identical on Humble and Jazzy).
 * - The MIB's IMU is a Bosch BNO055 on the MIB board, read at 100 Hz, its fusion running on
 *   the chip. Vectors and the orientation are in the IMU's own axes, frame kBaseImuFrame:
 *   where the board sits on the chassis and which way it faces is a transform from the base
 *   frame to kBaseImuFrame, which the MIB does not publish.
 * - Covariances follow sensor_msgs/Imu: all zeros = not known; element 0 = -1 = that field is
 *   not provided (ignore it).
 *
 * Example (espp, `rtps` a started espp::RtpsParticipant): the MIB publishing the IMU
 *
 *   espp::Publisher<rammp::Imu> imu_pub(
 *       rtps, {.topic = rammp::kBaseImu.name,
 *              .type_name = rammp::kBaseImu.type,
 *              .reliability = espp::RtpsParticipant::Reliability::RELIABLE});
 */

#ifndef RAMMP_RTPS_IMU_MESSAGE_HPP
#define RAMMP_RTPS_IMU_MESSAGE_HPP

#include <array>

#include "messages/geometry_message.hpp"
#include "messages/header.hpp"
#include "messages/topic.hpp"

/* -------------------------------------------------------------------------
 * Topics and types: ROS 2 wire names (see the file comment). Under the "base" namespace,
 * like the base's odometry (odometry_message.hpp).
 * ---------------------------------------------------------------------- */

/* MIB -> anyone. Reliable: a ROS 2 subscriber's default QoS is reliable, and a best-effort
   writer never matches a reliable reader. A reliable writer still serves best-effort
   (sensor data QoS) readers. */
#define RAMMP_ROS_TOPIC_BASE_IMU "rt/base/imu"
#define RAMMP_ROS_TYPE_IMU "sensor_msgs::msg::dds_::Imu_"

namespace rammp {

struct Imu;

inline constexpr Topic<Imu> kBaseImu{RAMMP_ROS_TOPIC_BASE_IMU, RAMMP_ROS_TYPE_IMU};

/** The IMU's frame: header.frame_id of every /base/imu sample. */
inline constexpr char kBaseImuFrame[] = "base_imu_link";

/** A row-major 3x3 covariance, as sensor_msgs/Imu declares it: float64[9]. */
using Covariance3 = std::array<double, 9>;

/* -------------------------------------------------------------------------
 * Messages
 * ---------------------------------------------------------------------- */

/** sensor_msgs/Imu: orientation, angular velocity and linear acceleration. */
struct Imu {
  Header header;                           /**< stamp: when it was read; frame_id: kBaseImuFrame */
  Quaternion orientation;                  /**< unit quaternion */
  Covariance3 orientation_covariance;      /**< rad^2 */
  Vector3 angular_velocity;                /**< rad/s */
  Covariance3 angular_velocity_covariance; /**< (rad/s)^2 */
  Vector3 linear_acceleration;             /**< m/s^2, including gravity */
  Covariance3 linear_acceleration_covariance; /**< (m/s^2)^2 */
};

} // namespace rammp

#endif /* RAMMP_RTPS_IMU_MESSAGE_HPP */
