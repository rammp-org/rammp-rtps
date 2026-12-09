/**
 * @file base_message.hpp
 * @brief RAMMP joystick <-> MIB: send the Lift Drive base to a preset pose (HOLO / FWD, which
 * also picks its drive mode), to HOME or to a ride height, and the base's answer.
 *
 * - C++20. Each struct IS the wire layout: XCDR1, fields in declaration order. Enums are
 *   scoped with a fixed width; new values are appended so old ones keep their numbers.
 * - The joystick asks, the MIB decides (as joystick_message.hpp). The MIB plans the
 *   move (joint order, the middle-wheel ramp, limit checks) and owns every refusal.
 * - The drive mode follows the pose: at HOLONOMIC the MIB drives holonomic, at FORWARD
 *   it drives forward, anywhere else it refuses DriveRequest::ENABLE with the reason.
 *   So there is no "set drive mode" command: a mode button sends the matching pose.
 * - Heights: all six wheels on the ground, chassis level, the plate underside `height_in` whole
 *   inches off the floor. HOME is 3 in. HOLO / FWD <-> HOME only; HOME <-> any height; height
 *   <-> height. A height never goes straight to a driving pose, nor the other way: the MIB says
 *   in BaseStatus.allowed which buttons can start a move from where it is, and the joystick greys
 *   out the rest.
 *
 * Hold-to-run, like MotorJog:
 *   - The joystick resends BasePoseCommand at least every 100 ms while the button is
 *     held. The MIB stops the linkages 300 ms after the last one, so a released button
 *     or a lost link stops the move. pose NONE stops now.
 *   - The MIB starts a move only while MibStatus.system_state is IDLE and the e-stop is
 *     clear. A drive ENABLE, any stick deflection, a DriveCommand DISABLE or an e-stop
 *     during a move stops it (STOPPED, with the reason).
 *   - A stopped move leaves the base between poses. Holding the same button again plans
 *     from where the base is and continues; it never assumes the start pose.
 *
 * Example (espp, `rtps` a started espp::RtpsParticipant): the MIB taking pose requests
 *
 *   espp::Subscriber<rammp::BasePoseCommand> pose_sub(
 *       rtps, {.topic = rammp::kJoystickBasePoseCommand.name,
 *              .type_name = rammp::kJoystickBasePoseCommand.type,
 *              .on_message = [](const rammp::BasePoseCommand &c) { pose_request(c.pose); }});
 */

#ifndef RAMMP_RTPS_BASE_MESSAGE_HPP
#define RAMMP_RTPS_BASE_MESSAGE_HPP

#include <cstdint>
#include <string>

#include "messages/topic.hpp"

/* joystick -> MIB */
#define RAMMP_TOPIC_JOYSTICK_BASE_POSE_COMMAND "rammp/joystick/base_pose_command"
#define RAMMP_TYPE_BASE_POSE_COMMAND "rammp/msg/BasePoseCommand"
/* MIB -> joystick */
#define RAMMP_TOPIC_MIB_BASE_STATUS "rammp/mib/base_status"
#define RAMMP_TYPE_BASE_STATUS "rammp/msg/BaseStatus"

namespace rammp {

struct BasePoseCommand;
struct BaseStatus;

inline constexpr Topic<BasePoseCommand> kJoystickBasePoseCommand{
    RAMMP_TOPIC_JOYSTICK_BASE_POSE_COMMAND, RAMMP_TYPE_BASE_POSE_COMMAND};
inline constexpr Topic<BaseStatus> kMibBaseStatus{RAMMP_TOPIC_MIB_BASE_STATUS,
                                                  RAMMP_TYPE_BASE_STATUS};

/** A preset pose of the base's six wheel linkages. */
enum class BasePose : uint8_t {
  NONE = 0,      /**< command: stop now. status: at no preset (between poses, or unknown) */
  HOLONOMIC = 1, /**< four corner omnis down, X layout: holonomic drive ("HOLO") */
  FORWARD = 2,   /**< middles down, front corners up: forward drive ("FWD") */
  HOME = 3,      /**< all six wheels down, level, plate 3 in off the floor (height_in 3) */
  HEIGHT = 4,    /**< all six wheels down, level, plate `height_in` inches off the floor */
};

/** BaseStatus.allowed bits: the buttons that can start a move from where the base is. */
inline constexpr uint16_t kBaseAllowHolonomic = 1u << 0;
inline constexpr uint16_t kBaseAllowForward = 1u << 1;
/** Height `in` inches (3 = HOME .. 9): bit in - 1. */
inline constexpr uint16_t base_allow_height(uint8_t in) { return static_cast<uint16_t>(1u << (in - 1)); }

/** The drive mode the pose allows: what an ENABLE would drive with right now. */
enum class BaseDriveMode : uint8_t {
  NONE = 0,      /**< no mode allowed here: ENABLE is refused */
  HOLONOMIC = 1, /**< 4 omnis */
  FORWARD = 2,   /**< middles differential, rear omnis free */
};

/** Where a pose request stands. */
enum class BaseMoveState : uint8_t {
  IDLE = 0,    /**< no move asked for */
  MOVING = 1,  /**< moving to `target` */
  REACHED = 2, /**< at `target`; stays until the next request or a drive */
  REFUSED = 3, /**< not started; `reason` says why */
  STOPPED = 4, /**< started, then stopped short of `target`; `reason` says why */
};

/** Ask the MIB to move the base to `pose`. Hold-to-run (see the file comment).
    3 bytes on the wire. */
struct BasePoseCommand {
  BasePose pose;     /**< where to go; NONE = stop now */
  uint8_t height_in; /**< HEIGHT only: 3 (= HOME) .. 9 whole inches; ignored otherwise */
  uint8_t seq;       /**< +1 per press (not per resend), so the MIB can tell a new press */
};

/** The base's pose and the state of the last request. Sent on change and every 200 ms,
    best-effort. The joystick shows a move only from this message, never from its own
    button state. */
struct BaseStatus {
  BasePose pose{BasePose::NONE};               /**< where the base is (HOME / HEIGHT with height_in);
                                                    NONE = between */
  BaseDriveMode drive_mode{BaseDriveMode::NONE}; /**< what ENABLE would drive with here */
  BaseMoveState move{BaseMoveState::IDLE};     /**< the last request's state */
  BasePose target{BasePose::NONE};             /**< the last request's pose */
  uint8_t target_height_in{0};                 /**< ... and its height (HOME / HEIGHT), else 0 */
  uint8_t progress_pct{0};                     /**< 0..100 of the current move; 100 at REACHED */
  uint8_t height_in{0};                        /**< level: the plate's height, whole inches; 0 = not level */
  uint16_t allowed{0};                         /**< kBaseAllow* / base_allow_height bits */
  uint8_t seq{0};                              /**< +1 per message, wraps */
  std::string reason{};                        /**< why REFUSED or STOPPED; "" otherwise.
                                                    Short, shown as is: "DRIVE IS ON" */
};

} // namespace rammp

#endif /* RAMMP_RTPS_BASE_MESSAGE_HPP */
