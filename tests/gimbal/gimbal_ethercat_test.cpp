#include <Eigen/Geometry>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>

#include "io/ethercat/mailbox.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tools/runtime/yaml_config.hpp"

using namespace std::chrono_literals;

namespace
{

Eigen::Quaterniond zxy_quat(double yaw, double pitch, double roll)
{
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitY());
}

Eigen::Quaterniond zyx_quat(double yaw, double pitch, double roll)
{
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}

template <typename Predicate> bool wait_until(Predicate && pred, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (pred())
      return true;
    std::this_thread::sleep_for(5ms);
  }
  return pred();
}

void publish_pose(io::ethercat::Mailbox & owner, const Eigen::Quaterniond & q, float yaw_vel = 0.0F,
                  float pitch_vel = 0.0F, float bullet_speed = 0.0F, std::uint8_t enemy_color = 0U)
{
  io::ethercat::protocol::RobotToVision state{};
  state.q[0] = static_cast<float>(q.w());
  state.q[1] = static_cast<float>(q.x());
  state.q[2] = static_cast<float>(q.y());
  state.q[3] = static_cast<float>(q.z());
  state.yaw_vel = yaw_vel;
  state.pitch_vel = pitch_vel;
  state.bullet_speed = bullet_speed;
  state.enemy_color = enemy_color;
  owner.publish_state(state);
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc >= 2) {
    const auto parsed = io::GimbalConfig::parse(tools::YamlConfig(argv[1]));
    assert(parsed.transport == io::GimbalTransport::ethercat);
    assert(parsed.frame == tools::GimbalFrame::zyx_neg_x);
    assert(!parsed.ethercat.shm_name.empty());
    assert(parsed.ethercat.default_bullet_speed > 0.0F);
    assert(parsed.ethercat.stale_timeout_ms > 0);
  }

  const std::string shm_name = "/dust_ethercat_test_" + std::to_string(getpid());
  io::GimbalConfig config;
  config.transport = io::GimbalTransport::ethercat;
  config.ethercat.shm_name = shm_name;
  config.ethercat.default_bullet_speed = 24.5F;
  config.ethercat.stale_timeout_ms = 120;

  // Peer must start cleanly even before the controller creates the shared memory.
  io::Gimbal gimbal(config);
  assert(gimbal.is_ethercat());
  assert(!gimbal.uses_absolute_target());
  assert(!gimbal.feedback().valid);

  auto owner =
    std::make_unique<io::ethercat::Mailbox>(shm_name, io::ethercat::Mailbox::Role::owner);

  const double imu_yaw = 0.25;
  const double imu_pitch = 0.10;
  publish_pose(*owner, zxy_quat(imu_yaw, imu_pitch, 0.0), 0.35F, -0.15F, 0.0F, 2U);
  assert(wait_until([&] { return gimbal.feedback().valid; }, 1000ms));
  std::this_thread::sleep_for(3ms);
  const auto mid_time = std::chrono::steady_clock::now();
  std::this_thread::sleep_for(3ms);
  publish_pose(*owner, zxy_quat(imu_yaw, imu_pitch, 0.0), 0.35F, -0.15F, 0.0F, 2U);
  assert(wait_until([&] { return gimbal.feedback().sequence >= 2; }, 1000ms));

  const auto fb = gimbal.feedback();
  assert(fb.valid);
  assert(fb.rates_measured);
  assert(std::fabs(fb.state.yaw - static_cast<float>(imu_yaw)) < 1e-3F);
  assert(std::fabs(fb.state.pitch - static_cast<float>(imu_pitch)) < 1e-3F);
  assert(std::fabs(fb.state.yaw_vel - 0.35F) < 1e-5F);
  assert(std::fabs(fb.state.pitch_vel - (-0.15F)) < 1e-5F);
  assert(std::fabs(fb.state.bullet_speed - 24.5F) < 1e-5F);
  assert(fb.state.enemy_color == 2U);

  const auto interp = gimbal.orientation_at(mid_time);
  assert(interp.has_value());

  // Command publishing: relative yaw/pitch increments + mode (1 = control, 2 = control + feed).
  const float delta_yaw = 0.15F;
  const float delta_pitch = 0.05F;
  gimbal.send(true, false, delta_yaw, 0.2F, 0.3F, delta_pitch, -0.1F, -0.2F);

  io::ethercat::protocol::VisionCommand cmd{};
  std::uint32_t cmd_seq = 0U;
  assert(owner->read_command(cmd, cmd_seq));
  assert(cmd.mode == 1U);
  assert(std::fabs(cmd.yaw - delta_yaw) < 1e-3F);
  assert(std::fabs(cmd.yaw_vel - 0.2F) < 1e-5F);
  assert(std::fabs(cmd.yaw_acc - 0.3F) < 1e-5F);
  assert(std::fabs(cmd.pitch - delta_pitch) < 1e-3F);
  assert(std::fabs(cmd.pitch_vel - (-0.1F)) < 1e-5F);
  assert(std::fabs(cmd.pitch_acc - (-0.2F)) < 1e-5F);

  // send_absolute() converts to relative increments against current IMU feedback and forwards fire.
  const float target_yaw = 0.40F;    // 0.40 - 0.25 = +0.15 rad
  const float target_pitch = 0.15F;  // 0.15 - 0.10 = +0.05 rad
  gimbal.send_absolute(true, true, target_yaw, target_pitch);
  std::uint32_t abs_seq = 0U;
  assert(owner->read_command(cmd, abs_seq));
  assert(abs_seq != cmd_seq);
  assert(cmd.mode == 2U);
  assert(std::fabs(cmd.yaw - 0.15F) < 1e-3F);
  assert(std::fabs(cmd.pitch - 0.05F) < 1e-3F);

  // Neutral command explicitly releases vision control (mode = 0).
  gimbal.send(false, false, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
  std::uint32_t neutral_seq = 0U;
  assert(owner->read_command(cmd, neutral_seq));
  assert(neutral_seq != abs_seq);
  assert(cmd.mode == 0U);

  // Simulate controller restart: unlink old shm, wait for stale detection, recreate owner.
  owner.reset();
  assert(wait_until([&] { return !gimbal.feedback().valid; }, 1500ms));

  owner = std::make_unique<io::ethercat::Mailbox>(shm_name, io::ethercat::Mailbox::Role::owner);
  publish_pose(*owner, zxy_quat(-0.30, -0.05, 0.0));
  assert(wait_until([&] { return gimbal.feedback().valid; }, 1500ms));
  assert(std::fabs(gimbal.feedback().state.yaw - (-0.30F)) < 1e-3F);

  // Verify zyx_neg_x frame decoding in EtherCAT transport.
  const std::string zyx_shm = "/dust_ethercat_zyx_test_" + std::to_string(getpid());
  io::GimbalConfig zyx_config = config;
  zyx_config.frame = tools::GimbalFrame::zyx_neg_x;
  zyx_config.ethercat.shm_name = zyx_shm;
  io::ethercat::Mailbox zyx_owner(zyx_shm, io::ethercat::Mailbox::Role::owner);
  io::Gimbal zyx_gimbal(zyx_config);
  assert(zyx_gimbal.frame() == tools::GimbalFrame::zyx_neg_x);
  publish_pose(zyx_owner, zyx_quat(0.42, 0.19, -0.08), -0.5F, 0.25F, 22.8F, 1U);
  assert(wait_until([&] { return zyx_gimbal.feedback().valid; }, 1000ms));
  assert(std::fabs(zyx_gimbal.feedback().state.yaw - 0.42F) < 1e-3F);
  assert(std::fabs(zyx_gimbal.feedback().state.pitch - 0.19F) < 1e-3F);
  assert(std::fabs(zyx_gimbal.feedback().state.bullet_speed - 22.8F) < 1e-3F);
  assert(zyx_gimbal.feedback().state.enemy_color == 1U);

  // Verify disable_send keeps receiving feedback while suppressing all command writes.
  const std::string muted_shm = "/dust_ethercat_muted_test_" + std::to_string(getpid());
  io::GimbalConfig muted_config = config;
  muted_config.disable_send = true;
  muted_config.ethercat.shm_name = muted_shm;
  io::ethercat::Mailbox muted_owner(muted_shm, io::ethercat::Mailbox::Role::owner);
  io::Gimbal muted_gimbal(muted_config);
  publish_pose(muted_owner, zxy_quat(0.12, -0.04, 0.0), 0.1F, -0.2F, 23.0F, 2U);
  assert(wait_until([&] { return muted_gimbal.feedback().valid; }, 1000ms));
  muted_gimbal.send(true, true, 0.2F, 0.1F, 0.05F, -0.1F, 0.0F, 0.0F);
  muted_gimbal.send_absolute(true, true, 0.3F, 0.1F);
  io::VisionToGimbal raw_cmd{};
  raw_cmd.mode = 2;
  raw_cmd.yaw = 0.2F;
  muted_gimbal.send(raw_cmd);
  io::ethercat::protocol::VisionCommand muted_cmd{};
  std::uint32_t muted_seq = 0U;
  assert(!muted_owner.read_command(muted_cmd, muted_seq));

  return 0;
}
