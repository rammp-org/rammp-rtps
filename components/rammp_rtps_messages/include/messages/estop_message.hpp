/**
 * @file estop_message.hpp
 * @brief RAMMP emergency stop: one broadcast topic, robot-wide. Any node may publish;
 * engaging is fail-safe by design, and only kEStopClearer can end the stop.
 *
 * - C++20. The struct IS the wire layout: XCDR1, fields in declaration order.
 * - ROS 2 facing: the arm and the Jetson read and publish it too, so it uses ROS 2 wire
 *   names (rt/estop, the robot-wide /estop) and rammp_common_interfaces/msg/EStop mirrors
 *   it field for field. This struct is the source of truth. One topic, one protocol, for
 *   every node on the robot, firmware or ROS 2.
 * - The stamp is for the log only. Staleness is judged by receive time on the
 *   receiver's steady clock, never by the stamp, which depends on clock sync.
 *
 * Terms: a "clear attempt" is the clearer's request to end the stop; the stop is
 * "released" only when the attempt succeeds. Between the two the stop stays in effect.
 *
 * What an e-stop message means:
 *
 *   state        clear_target  meaning                                 who sends it
 *   ENGAGED      (any)         engage; always acted on, never age-    any node
 *                          or pub_seq-checked
 *   NOT_ENGAGED  ""            heartbeat: "alive, not engaging";      a watched node, every
 *                          it never ends the stop                  period; others may
 *   NOT_ENGAGED  "<src>"       clear attempt for <src>'s engagement   kEStopClearer only
 *
 * A plain NOT_ENGAGED is not a clear attempt: otherwise any node's normal heartbeat would
 * end another node's stop.
 *
 * Clear attempt (the full rules and races: pace-hmi-fw docs/plans/estop.md):
 *   - A node that wants the stop sends state=ENGAGED at least every kEStopPolicy.period,
 *     and keeps sending it until it accepts a clear attempt.
 *   - Who else has to send: only a node the clearer watches (its deadman list: the HMI).
 *     It sends state=NOT_ENGAGED every period while it does not want the stop; that is
 *     its heartbeat. A node that is not watched (a debug panel's button) may send only
 *     around its own stop and nothing otherwise: its silence does not stop the robot.
 *   - The clearer asks a node to clear if it is watched, if its newest message is
 *     ENGAGED, or if it was heard within kEStopPolicy.timeout. An unwatched node that
 *     has gone quiet after NOT_ENGAGED is not asked, and is not waited for.
 *   - The clearer sets clear_pub_seq to the newest pub_seq it has received from the
 *     target and resends the clear attempt every period, never changing clear_pub_seq
 *     during the attempt.
 *   - The target accepts it only if clear_pub_seq >= its engaged_pub_seq (the pub_seq of
 *     its first ENGAGED after its latest press), then sends NOT_ENGAGED.
 *   - The clearer releases the stop once the target's newest message is NOT_ENGAGED
 *     with pub_seq > clear_pub_seq, received within kEStopPolicy.timeout. If that does
 *     not happen within kEStopPolicy.clear_window, the attempt expires and the stop holds.
 *   - Deadman: a watched source silent longer than kEStopPolicy.timeout counts as engaged.
 *     A node that went quiet while ENGAGED, watched or not, still holds the stop.
 *
 * Example (espp, `rtps` a started espp::RtpsParticipant): a node that watches the stop
 *
 *   espp::Subscriber<rammp::EStop> estop_sub(
 *       rtps, {.topic = rammp::kEStop.name, .type_name = rammp::kEStop.type,
 *              .on_message = [](const rammp::EStop &m) { estop_on_message(m, now()); }});
 */

#ifndef RAMMP_RTPS_ESTOP_MESSAGE_HPP
#define RAMMP_RTPS_ESTOP_MESSAGE_HPP

#include <chrono>
#include <cstdint>
#include <string>

#include "messages/header.hpp" /* Header: stamp for the log only, frame_id sent empty */
#include "messages/topic.hpp"

/* Broadcast: no publisher segment, any node publishes. ROS 2 wire names: the topic is the
   robot-wide /estop (not under rammp/), which the arm already serves and obeys. */
#define RAMMP_ROS_TOPIC_ESTOP "rt/estop"
#define RAMMP_ROS_TYPE_ESTOP "rammp_common_interfaces::msg::dds_::EStop_"

namespace rammp {

/** What an e-stop message asks for. One octet on the wire: the .msg's `uint8 state`, with
    STATE_NOT_ENGAGED / STATE_ENGAGED constants of the same values. A receiver treats any
    value other than NOT_ENGAGED as ENGAGED: the fail-safe reading. */
enum class EStopState : uint8_t {
  NOT_ENGAGED = 0, /**< heartbeat: this node is not asking for the stop */
  ENGAGED = 1,     /**< this node asks for the stop */
};

/** Broadcast emergency stop. See the table at the top for what each combination means. */
struct EStop {
  Header header;            /**< stamp: for the log only, never for decisions */
  EStopState state;         /**< ENGAGED = engage; NOT_ENGAGED = heartbeat, or a clear attempt */
  std::string source;       /**< who published it (node name), for the log and the attempt */
  std::string reason;       /**< free text, for the log */
  uint32_t pub_seq;         /**< this publisher's message number: +1 per message, wraps */
  std::string clear_target; /**< clear attempts only: whose engagement; "" otherwise */
  uint32_t clear_pub_seq;   /**< clear attempts only: newest pub_seq the clearer had received
                                 from clear_target when the attempt started */
};

inline constexpr Topic<EStop> kEStop{RAMMP_ROS_TOPIC_ESTOP, RAMMP_ROS_TYPE_ESTOP};

/** The only source whose clear attempts count: the MIB owns the latch. */
inline constexpr char kEStopClearer[] = "mib";

/** Timing every e-stop node shares. Configurable here, in code: the MIB, the joystick
    and the bench sim all read these values. */
struct EStopPolicy {
  std::chrono::milliseconds period;       /**< every node sends at least this often */
  std::chrono::milliseconds timeout;      /**< a source silent this long counts as engaged
                                               (if deadman); also how fresh the
                                               releasing NOT_ENGAGED must be */
  bool deadman;                           /**< false: only ENGAGED stops; silence is
                                               just logged */
  std::chrono::milliseconds clear_window; /**< a clear attempt not completed within
                                               this expires; the stop holds */
};

inline constexpr EStopPolicy kEStopPolicy{
    .period = std::chrono::milliseconds{100},
    .timeout = std::chrono::milliseconds{300},
    .deadman = true,
    .clear_window = std::chrono::milliseconds{1000},
};
static_assert(kEStopPolicy.timeout >= 2 * kEStopPolicy.period,
              "one lost message must not trip the deadman");
static_assert(kEStopPolicy.clear_window > kEStopPolicy.timeout,
              "a clear attempt must outlast a round trip and a lost message");

/** Wrap-safe: is pub_seq `a` newer than pub_seq `b`? (RFC 1982 serial-number arithmetic.) */
constexpr bool estop_seq_newer(uint32_t a, uint32_t b) {
  return a != b && static_cast<uint32_t>(a - b) < 0x8000'0000u;
}
/** Wrap-safe a >= b. */
constexpr bool estop_seq_at_least(uint32_t a, uint32_t b) {
  return a == b || estop_seq_newer(a, b);
}
static_assert(estop_seq_newer(1, 0) && !estop_seq_newer(0, 1) && !estop_seq_newer(5, 5));
static_assert(estop_seq_newer(0, 0xFFFF'FFFFu), "wraps");
static_assert(estop_seq_at_least(7, 7) && estop_seq_at_least(0, 0xFFFF'FFF0u));

} // namespace rammp

#endif /* RAMMP_RTPS_ESTOP_MESSAGE_HPP */
