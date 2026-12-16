#ifndef IO__ETHERCAT__MAILBOX_PROTOCOL_HPP
#define IO__ETHERCAT__MAILBOX_PROTOCOL_HPP

#include <cstddef>
#include <cstdint>
#include <type_traits>

// Shared-memory contract between Heavy_Robot (owner) and the vision process
// (peer): Linux, same host, native byte order (little endian), C++17.
// Matches Heavy_Robot/ipc/mailbox_protocol.h (layout 3, version 0x48520003).
//
// Each direction lives in its own seqlock slot:
//   robot_to_vision : written by the controller every control cycle
//   vision_to_robot : written by the vision process for every new correction
namespace io::ethercat::protocol
{

inline constexpr std::uint32_t kVersion = 0x48520003U;  // "HR", layout 3

// Controller -> vision, published once per control cycle.
struct RobotToVision
{
  float q[4] = {1.0F, 0.0F, 0.0F, 0.0F};  // body-to-world quaternion, wxyz
  float yaw_vel = 0.0F;                   // rad/s
  float pitch_vel = 0.0F;                 // rad/s
  float bullet_speed = 0.0F;              // reserved: last actual speed, m/s (0 = unknown)
  std::uint16_t bullet_count = 0U;        // reserved: allowed 17 mm shots
  std::uint8_t enemy_color = 0U;          // reserved: 0 unknown, 1 red, 2 blue
  std::uint8_t reserved = 0U;             // pad, write zero
};

// Vision -> controller, relative gimbal increments (applied to current angle) per sequence.
struct VisionCommand
{
  std::uint8_t mode = 0U;  // 0: release, 1: gimbal, 2: gimbal + feed
  std::uint8_t reserved[3] = {0U, 0U, 0U};
  float yaw = 0.0F;        // relative yaw increment (rad)
  float yaw_vel = 0.0F;    // rad/s
  float yaw_acc = 0.0F;    // rad/s^2
  float pitch = 0.0F;      // relative pitch increment (rad)
  float pitch_vel = 0.0F;  // rad/s
  float pitch_acc = 0.0F;  // rad/s^2
};

// Seqlock slot: seq == 0 means never written; otherwise even when stable and
// odd while data is being replaced.
template <typename T> struct alignas(8) Slot
{
  std::uint32_t seq;
  std::uint32_t reserved;
  T data;
};

using RobotSlot = Slot<RobotToVision>;
using CommandSlot = Slot<VisionCommand>;

struct Region
{
  std::uint32_t version;
  std::uint32_t reserved;  // write zero, ignore on read
  RobotSlot robot_to_vision;
  CommandSlot vision_to_robot;
};

static_assert(std::is_standard_layout_v<RobotToVision> &&
              std::is_trivially_copyable_v<RobotToVision>);
static_assert(std::is_standard_layout_v<VisionCommand> &&
              std::is_trivially_copyable_v<VisionCommand>);
static_assert(std::is_standard_layout_v<RobotSlot> && std::is_trivially_copyable_v<RobotSlot>);
static_assert(std::is_standard_layout_v<CommandSlot> && std::is_trivially_copyable_v<CommandSlot>);
static_assert(std::is_standard_layout_v<Region> && std::is_trivially_copyable_v<Region>);

static_assert(offsetof(RobotToVision, q) == 0 && offsetof(RobotToVision, yaw_vel) == 16 &&
              offsetof(RobotToVision, pitch_vel) == 20 &&
              offsetof(RobotToVision, bullet_speed) == 24 &&
              offsetof(RobotToVision, bullet_count) == 28 &&
              offsetof(RobotToVision, enemy_color) == 30 &&
              offsetof(RobotToVision, reserved) == 31 && sizeof(RobotToVision) == 32);
static_assert(offsetof(VisionCommand, mode) == 0 && offsetof(VisionCommand, yaw) == 4 &&
              offsetof(VisionCommand, yaw_vel) == 8 && offsetof(VisionCommand, yaw_acc) == 12 &&
              offsetof(VisionCommand, pitch) == 16 && offsetof(VisionCommand, pitch_vel) == 20 &&
              offsetof(VisionCommand, pitch_acc) == 24 && sizeof(VisionCommand) == 28);
static_assert(offsetof(RobotSlot, data) == 8 && sizeof(RobotSlot) == 40);
static_assert(offsetof(CommandSlot, data) == 8 && sizeof(CommandSlot) == 40);
static_assert(offsetof(Region, version) == 0 && offsetof(Region, reserved) == 4 &&
              offsetof(Region, robot_to_vision) == 8 && offsetof(Region, vision_to_robot) == 48 &&
              sizeof(Region) == 88);

}  // namespace io::ethercat::protocol

#endif  // IO__ETHERCAT__MAILBOX_PROTOCOL_HPP
