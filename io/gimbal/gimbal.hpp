#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "serial/serial.h"
#include "tools/estimation/angle_rate_estimator.hpp"
#include "tools/estimation/quaternion_buffer.hpp"
#include "tools/math/gimbal_frame.hpp"

namespace tools
{
class YamlConfig;
}

namespace io
{
namespace ethercat
{
class Mailbox;
}
struct __attribute__((packed)) GimbalToVision
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode;  // 0: 空闲, 1: 自瞄
  float q[4];    // wxyz顺序
  float yaw;
  float yaw_vel;  // rad/s
  float pitch;
  float pitch_vel;        // rad/s
  float bullet_speed;     // 最近一次实际弹速，m/s
  uint16_t bullet_count;  // 当前 17 mm 允许发弹量
  uint8_t enemy_color;    // 0: 未知, 1: 红方, 2: 蓝方
  uint16_t crc16;
};

static_assert(sizeof(GimbalToVision) == 44);
static_assert(offsetof(GimbalToVision, q) == 3);
static_assert(offsetof(GimbalToVision, yaw) == 19);
static_assert(offsetof(GimbalToVision, pitch) == 27);
static_assert(offsetof(GimbalToVision, bullet_speed) == 35);
static_assert(offsetof(GimbalToVision, bullet_count) == 39);
static_assert(offsetof(GimbalToVision, enemy_color) == 41);
static_assert(offsetof(GimbalToVision, crc16) == 42);

struct __attribute__((packed)) VisionToGimbal
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode;  // 0: 不控制, 1: 控制云台但不开火，2: 控制云台且开火
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  uint16_t crc16;
};

static_assert(sizeof(VisionToGimbal) <= 64);

enum class GimbalMode
{
  IDLE,     // 空闲
  AUTO_AIM  // 自瞄
};

struct GimbalState
{
  // Note: values are in radians and radians/second
  float yaw;        // yaw angle in radians
  float yaw_vel;    // yaw velocity in radians/sec
  float pitch;      // pitch angle in radians
  float pitch_vel;  // pitch velocity in radians/sec
  float bullet_speed;
  uint16_t bullet_count;  // 当前 17 mm 允许发弹量
  uint8_t enemy_color;    // 0: 未知, 1: 红方, 2: 蓝方
};

struct GimbalFeedback
{
  GimbalState state{};
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  std::chrono::steady_clock::time_point received_at{};
  uint64_t sequence = 0;
  bool valid = false;
  bool rates_measured = false;
  bool fresh_at(std::chrono::steady_clock::time_point now,
                std::chrono::steady_clock::duration timeout) const
  {
    return valid && received_at != std::chrono::steady_clock::time_point{} && now >= received_at &&
           now - received_at <= timeout;
  }
};

enum class GimbalTransport
{
  serial,
  ethercat
};

enum class EthercatYawMode
{
  cascade,
  encoder
};

struct EthercatConfig
{
  std::string shm_name = "/heavy_robot_vision";
  EthercatYawMode yaw_mode = EthercatYawMode::cascade;
  float pitch_offset_rad = -0.17F;
  float pitch_sign = 1.0F;
  float default_bullet_speed = 23.0F;
  int stale_timeout_ms = 500;
};

struct GimbalConfig
{
  GimbalTransport transport = GimbalTransport::serial;
  tools::GimbalFrame frame = tools::GimbalFrame::zxy_neg_y;
  std::string com_port;
  uint32_t baudrate = 460800;
  bool skip_crc = false;
  bool simulate = false;
  EthercatConfig ethercat;

  static GimbalConfig parse(const tools::YamlConfig & yaml);
};

class Gimbal
{
public:
  Gimbal(const std::string & config_path, bool simulate = false);
  explicit Gimbal(const GimbalConfig & config);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  GimbalFeedback feedback() const;
  std::chrono::steady_clock::time_point feedback_timestamp() const;
  void set_external_feedback(const Eigen::Quaterniond & q, std::chrono::steady_clock::time_point t);
  std::string str(GimbalMode mode) const;
  // Returns no sample if the image timestamp cannot be bracketed by valid telemetry.
  std::optional<tools::QuaternionSample> orientation_at(std::chrono::steady_clock::time_point t);
  bool uses_absolute_target() const;
  bool is_ethercat() const;
  tools::GimbalFrame frame() const;

  void send(bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch,
            float pitch_vel, float pitch_acc, uint8_t camera_flag);
  void send(bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch,
            float pitch_vel, float pitch_acc);
  void send_absolute(bool control, bool fire, float absolute_yaw, float absolute_pitch);

  void send(io::VisionToGimbal VisionToGimbal);

private:
  GimbalTransport transport_ = GimbalTransport::serial;
  tools::GimbalFrame frame_ = tools::GimbalFrame::zxy_neg_y;
  EthercatConfig ethercat_config_{};
  serial::Serial serial_;
  mutable std::mutex ethercat_mailbox_mutex_;
  std::unique_ptr<ethercat::Mailbox> ethercat_mailbox_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;

  GimbalToVision rx_data_;
  VisionToGimbal tx_data_;
  bool simulate_ = false;
  bool skip_crc_ = false;
  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_{};
  std::chrono::steady_clock::time_point feedback_timestamp_{};
  Eigen::Quaterniond feedback_q_ = Eigen::Quaterniond::Identity();
  uint64_t feedback_sequence_ = 0;
  bool feedback_valid_ = false;
  bool external_feedback_ = false;
  tools::AngleRateEstimator external_rates_;
  float ethercat_yaw_encoder_ = 0.0F;
  bool ethercat_yaw_encoder_valid_ = false;
  float ethercat_pitch_mech_ = 0.0F;
  bool ethercat_pitch_mech_valid_ = false;
  std::atomic<uint64_t> write_failure_count_{0};
  tools::QuaternionBuffer orientations_{1000};

  bool read(uint8_t * buffer, size_t size);
  bool write_tx_data();
  void publish_ethercat_relative(bool control, bool fire, float delta_yaw, float yaw_vel,
                                 float yaw_acc, float delta_pitch, float pitch_vel,
                                 float pitch_acc);
  void read_thread();
  void ethercat_read_thread();
  void reconnect();
};

}  // namespace io

#endif  // IO__GIMBAL_HPP
