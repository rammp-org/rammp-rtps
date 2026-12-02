# rammp-rtps

Shared RTPS topic and type definitions for Rammp projects.

Any Rammp project that publishes/subscribes over RTPS should define topic names
and types in this repository, then consume this repository as a submodule.

## Repository layout

- [`components/rammp_rtps_messages`](./components/rammp_rtps_messages): shared
  RTPS message topics, type names, constants, enums, and payload structs.
  - `messages/topic.hpp`: `Topic<Message>`, the typed topic/type handle every
    message header uses.
  - `messages/battery_message.hpp`: the base's battery, MIB -> ROS 2:
    `sensor_msgs/BatteryState` on `/base/battery_state`, the voltage the leg actuators'
    MCP266 controllers read. Standard ROS 2 type and names.
  - `messages/control_message.hpp`: token arbitration for the base: who owns it
    (`ControlStatus`) and the tokened `TwistSetpoint`. ROS 2 types and names.
  - `messages/estop_message.hpp`: the robot-wide e-stop, any node <-> the MIB. ROS 2
    facing: the arm and the Jetson read it as `rammp_common_interfaces/msg/EStop`.
  - `messages/geometry_message.hpp`: the ROS 2 `geometry_msgs` types (`Vector3`,
    `Point`, `Quaternion`, `Pose`, `Twist`, their covariance forms, `Transform`,
    `TransformStamped`), shared by the messages that carry one.
  - `messages/header.hpp`: the ROS 2 `Time` and `Header`, shared by the messages
    that carry one.
  - `messages/imu_message.hpp`: the base's IMU, MIB -> ROS 2: `sensor_msgs/Imu` on
    `/base/imu`, the MIB board's BNO055 in its own frame (`base_imu_link`). Standard
    ROS 2 type and names.
  - `messages/joint_state_message.hpp`: the base's joint positions, MIB -> ROS 2:
    `sensor_msgs/JointState` on `/base/joint_states`, with the base URDF's joint names
    and units. Standard ROS 2 type and names.
  - `messages/joystick_message.hpp`: joystick <-> MIB. `XYTwist` and `DriveCommand`
    are ROS 2 facing (below): the Jetson reads the stick and sends drive requests.
    `DriveProfileCommand` changes a drive profile's limits, from the joystick or a
    bench tool.
  - `messages/mib_message.hpp`: the MIB's state, which the joystick draws and the
    Jetson reads. ROS 2 facing. `DriveProfileState`, every drive profile's limits in
    force, is not: no ROS 2 node reads it, so it keeps the rammp names.
  - `messages/motor_message.hpp`: MIB <-> PACE RACER motor controllers, per
    axis from `RAMMP_AXIS_TABLE`: command, state, and live speed-loop tuning
    (API version 3: a negative gain sets it to exactly 0). How to use it:
    [`docs/RACER-MOTOR-API.md`](./docs/RACER-MOTOR-API.md).
  - `messages/odometry_message.hpp`: the base's wheel odometry, MIB -> ROS 2:
    `nav_msgs/Odometry` on `/base/odom` and the `odom -> base_link` transform on
    `/tf`. Standard ROS 2 types and names.
  - `messages/push_assist_message.hpp`: push-assist handles -> MIB: `HandleForce`,
    the force on each push handle, which the MIB drives on in `PUSH_ASSIST`.
- [`components/rammp_rtps_actions`](./components/rammp_rtps_actions): shared
  RTPS action definitions.
- [`components/rammp_rtps_services`](./components/rammp_rtps_services): shared
  RTPS service definitions.
  - `services/control_service.hpp`: acquire, release, and revoke control of the
    base. ROS 2 types and names.
- [`components/rammp_rtps_interface`](./components/rammp_rtps_interface):
  aggregate header-only component that includes messages, actions, and services.

## Add a new RTPS topic and type

1. Add the message `struct` to the header for its publisher/subscriber pair under
  `components/rammp_rtps_messages/include/messages/` (C++20; the struct is the
  XCDR1 wire layout, fields in order), and include that header from `messages.hpp`.
2. Give its enums a fixed wire width: `enum class X : uint8_t` (no plain enums).
3. Name it with the pattern, in the "Topics and types" block at the top:
  `#define RAMMP_TOPIC_<PUBLISHER>_<MESSAGE> "rammp/<publisher>/<message>"`,
  `#define RAMMP_TYPE_<MESSAGE> "rammp/msg/<Message>"`, and the typed
  `inline constexpr Topic<Message> k<Publisher><Message>{...}` built from them, so a
  publisher or subscriber for the wrong message does not compile.
4. If a ROS 2 node (the Jetson) sends or reads it, the message is **ROS 2 facing**
  and uses ROS 2 wire names instead, so a ROS 2 node matches it with no bridge:
  `#define RAMMP_ROS_TOPIC_<PUBLISHER>_<MESSAGE> "rt/rammp/<publisher>/<message>"`
  (ROS 2 prefixes every topic with `rt/`) and
  `#define RAMMP_ROS_TYPE_<MESSAGE> "<pkg>::msg::dds_::<Message>_"`, where `<pkg>` is
  the package the message lives in on
  [rammp-interfaces-ros2](https://github.com/rammp-org/rammp-interfaces-ros2)
  (`rammp_base_interfaces` for the base, `rammp_peripheral_interfaces` for the
  joystick, `rammp_common_interfaces` for what no subsystem owns). The `k<...>` handle
  is the same. Add a `.msg` there that mirrors the struct field for field, with a
  comment saying the struct here is the source of truth; its fields are snake_case,
  so the struct's are too. espp subscribers use the same names, so one publisher
  serves both sides. A message more than one node sends (`DriveCommand`, `EStop`)
  has no publisher segment: `RAMMP_ROS_TOPIC_DRIVE_COMMAND`, `kDriveCommand`.
  One exception: the base's token arbitration (`control_message.hpp`,
  `control_service.hpp`) is the arm's protocol served under the `base` namespace,
  `rt/base/control_status`, `/base/acquire_control` and so on, so one orchestrator
  client on the Jetson speaks to the arm and the base alike. The base's other ROS 2
  facing topics follow it (`rt/base/odom`, `rt/base/battery_state`,
  `rt/base/joint_states`, `rt/base/imu`).
  A message whose type is a standard ROS 2 one (`nav_msgs/Odometry`,
  `tf2_msgs/TFMessage`, `sensor_msgs/BatteryState`, `sensor_msgs/JointState`,
  `sensor_msgs/Imu`) keeps
  the standard package in its type name, has no `.msg` on rammp-interfaces-ros2, and
  its struct here mirrors the ROS definition; its topic is still named here, in its
  `RAMMP_ROS_TOPIC_*` macro.
5. Add action definitions under `components/rammp_rtps_actions/include/`.
6. Add service definitions under `components/rammp_rtps_services/include/`.

Keep topic names and type names stable once released, since they are consumed by
multiple projects.

## Use in another Rammp project

Add this repository as a submodule and include the topic registry header where
RTPS publishers/subscribers are configured.

Preferred includes:

```cpp
#include "rtps_interface.hpp" // messages, actions, and services
#include "messages.hpp"       // messages only
#include "actions.hpp"        // actions only
#include "services.hpp"       // services only
```
