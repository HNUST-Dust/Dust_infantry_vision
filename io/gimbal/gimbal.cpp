#include "gimbal.hpp"
#include "frame_parser.hpp"

#include "io/ethercat/mailbox.hpp"
#include "tools/diagnostics/logger.hpp"
#include "tools/math/math_tools.hpp"
#include "tools/protocol/crc.hpp"
#include "tools/runtime/yaml_config.hpp"

#include <cmath>
#include <filesystem>
#include <stdexcept>

namespace io
{
namespace
{

GimbalConfig make_simulated_config(const std::string & config_path)
{
  GimbalConfig config;
  config.simulate = true;
  if (!config_path.empty() && std::filesystem::is_regular_file(config_path))
    config.frame = tools::parse_gimbal_frame(tools::YamlConfig(config_path));
  return config;
}

double wrap_rad(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

std::int64_t steady_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
           std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

}  // namespace

GimbalConfig GimbalConfig::parse(const tools::YamlConfig & yaml)
{
  GimbalConfig config;
  config.frame = tools::parse_gimbal_frame(yaml);
  const auto transport = yaml.get<std::string>("gimbal_transport", "serial");
  if (transport == "serial") {
    config.transport = GimbalTransport::serial;
    config.com_port = yaml.get<std::string>("com_port");
    config.baudrate = yaml.get("baudrate", config.baudrate);
    config.skip_crc = yaml.get("skip_gimbal_crc", config.skip_crc);
    return config;
  }
  if (transport == "ethercat") {
    config.transport = GimbalTransport::ethercat;
    const auto ethercat = yaml.section("ethercat");
    config.ethercat.shm_name = ethercat.get<std::string>("shm_name", config.ethercat.shm_name);
    const auto yaw_mode = ethercat.get<std::string>("yaw_mode", "cascade");
    if (yaw_mode == "cascade") {
      config.ethercat.yaw_mode = EthercatYawMode::cascade;
    } else if (yaw_mode == "encoder") {
      config.ethercat.yaw_mode = EthercatYawMode::encoder;
    } else {
      ethercat.fail("yaw_mode", "must be cascade or encoder");
    }
    config.ethercat.pitch_offset_rad =
      ethercat.get("pitch_offset_rad", config.ethercat.pitch_offset_rad);
    config.ethercat.pitch_sign = ethercat.get("pitch_sign", config.ethercat.pitch_sign);
    if (config.ethercat.pitch_sign != 1.0F && config.ethercat.pitch_sign != -1.0F)
      ethercat.fail("pitch_sign", "must be 1.0 or -1.0");
    config.ethercat.default_bullet_speed =
      ethercat.get("default_bullet_speed", config.ethercat.default_bullet_speed);
    if (!(config.ethercat.default_bullet_speed > 0.0F))
      ethercat.fail("default_bullet_speed", "must be positive");
    config.ethercat.stale_timeout_ms =
      ethercat.get("stale_timeout_ms", config.ethercat.stale_timeout_ms);
    if (config.ethercat.stale_timeout_ms <= 0)
      ethercat.fail("stale_timeout_ms", "must be positive");
    return config;
  }
  yaml.fail("gimbal_transport", "must be serial or ethercat");
}

Gimbal::Gimbal(const std::string & config_path, bool simulate)
    : Gimbal(simulate ? make_simulated_config(config_path)
                      : GimbalConfig::parse(tools::YamlConfig(config_path)))
{
}

Gimbal::Gimbal(const GimbalConfig & config)
    : transport_(config.transport), frame_(config.frame), ethercat_config_(config.ethercat),
      simulate_(config.simulate)
{
  if (simulate_) {
    state_.bullet_speed = 23.0F;
    feedback_timestamp_ = std::chrono::steady_clock::now();
    feedback_valid_ = true;
    tools::logger()->warn("[Gimbal] Using simulated feedback and serial output.");
    return;
  }

  if (transport_ == GimbalTransport::ethercat) {
    state_.bullet_speed = ethercat_config_.default_bullet_speed;
    tools::logger()->info("[Gimbal] Using EtherCAT shared memory {}", ethercat_config_.shm_name);
    thread_ = std::thread(&Gimbal::ethercat_read_thread, this);
    return;
  }

  skip_crc_ = config.skip_crc;

  try {
    serial_.setPort(config.com_port);
    serial_.setBaudrate(config.baudrate);
    tools::logger()->info("[Gimbal] Serial {} at {} baud", config.com_port, config.baudrate);
    auto timeout = serial::Timeout::simpleTimeout(20);
    serial_.setTimeout(timeout);
    serial_.open();
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    exit(1);
  }

  thread_ = std::thread(&Gimbal::read_thread, this);

  if (!orientations_.wait_first(std::chrono::seconds(5))) {
    quit_ = true;
    orientations_.close();
    if (thread_.joinable())
      thread_.join();
    serial_.close();
    throw std::runtime_error("[Gimbal] Timed out waiting for first quaternion");
  }
  tools::logger()->info("[Gimbal] First q received.");
}

Gimbal::~Gimbal()
{
  quit_ = true;
  orientations_.close();
  if (thread_.joinable())
    thread_.join();
  if (!simulate_ && transport_ == GimbalTransport::serial)
    serial_.close();
  if (transport_ == GimbalTransport::ethercat) {
    std::lock_guard<std::mutex> lock(ethercat_mailbox_mutex_);
    ethercat_mailbox_.reset();
  }
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::chrono::steady_clock::time_point Gimbal::feedback_timestamp() const
{
  return feedback().received_at;
}

GimbalFeedback Gimbal::feedback() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto at =
    simulate_ && !external_feedback_ ? std::chrono::steady_clock::now() : feedback_timestamp_;
  return {state_,
          feedback_q_,
          at,
          feedback_sequence_,
          feedback_valid_,
          !simulate_ && !external_feedback_ &&
            (transport_ == GimbalTransport::serial || transport_ == GimbalTransport::ethercat)};
}

void Gimbal::set_external_feedback(const Eigen::Quaterniond & q,
                                   std::chrono::steady_clock::time_point t)
{
  std::lock_guard<std::mutex> lock(mutex_);
  external_feedback_ = true;
  feedback_valid_ = false;
  if (!q.coeffs().allFinite() || !std::isfinite(q.norm()) || q.norm() < 1e-6) {
    external_rates_ = tools::AngleRateEstimator{};
    return;
  }
  const auto angles = tools::gimbal_eulers(q.normalized(), frame_);
  const auto rates = external_rates_.update(angles.head<2>(), t);
  state_.yaw = static_cast<float>(angles[0]);
  state_.pitch = static_cast<float>(angles[1]);
  state_.yaw_vel = rates ? (*rates)[0] : 0.0F;
  state_.pitch_vel = rates ? (*rates)[1] : 0.0F;
  state_.bullet_speed = 23.0F;
  feedback_timestamp_ = t;
  feedback_q_ = q.normalized();
  ++feedback_sequence_;
  feedback_valid_ = rates.has_value() && rates->allFinite();
}

std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
  case GimbalMode::IDLE:
    return "IDLE";
  case GimbalMode::AUTO_AIM:
    return "AUTO_AIM";
  default:
    return "INVALID";
  }
}

std::optional<tools::QuaternionSample>
Gimbal::orientation_at(std::chrono::steady_clock::time_point t)
{
  if (simulate_)
    return tools::QuaternionSample{Eigen::Quaterniond::Identity(), t, t};
  return orientations_.at(t);
}

bool Gimbal::uses_absolute_target() const
{
  return false;
}

bool Gimbal::is_ethercat() const
{
  return !simulate_ && transport_ == GimbalTransport::ethercat;
}

tools::GimbalFrame Gimbal::frame() const
{
  return frame_;
}

void Gimbal::publish_ethercat_relative(bool control, bool fire, float delta_yaw, float yaw_vel,
                                       float yaw_acc, float delta_pitch, float pitch_vel,
                                       float pitch_acc)
{
  if (simulate_ || transport_ != GimbalTransport::ethercat)
    return;

  ethercat::protocol::VisionCommand cmd{};
  if (control && std::isfinite(delta_yaw) && std::isfinite(delta_pitch)) {
    cmd.mode = fire ? 2U : 1U;
    cmd.yaw = static_cast<float>(wrap_rad(delta_yaw));
    cmd.yaw_vel = std::isfinite(yaw_vel) ? yaw_vel : 0.0F;
    cmd.yaw_acc = std::isfinite(yaw_acc) ? yaw_acc : 0.0F;
    cmd.pitch = ethercat_config_.pitch_sign * delta_pitch;
    cmd.pitch_vel = std::isfinite(pitch_vel) ? ethercat_config_.pitch_sign * pitch_vel : 0.0F;
    cmd.pitch_acc = std::isfinite(pitch_acc) ? ethercat_config_.pitch_sign * pitch_acc : 0.0F;
  }

  std::lock_guard<std::mutex> lock(ethercat_mailbox_mutex_);
  if (ethercat_mailbox_)
    ethercat_mailbox_->publish_command(cmd);
}

void Gimbal::send_absolute(bool control, bool fire, float absolute_yaw, float absolute_pitch)
{
  if (simulate_ || transport_ != GimbalTransport::ethercat)
    return;

  float imu_yaw = 0.0F;
  float imu_pitch = 0.0F;
  bool valid = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    imu_yaw = state_.yaw;
    imu_pitch = state_.pitch;
    valid = feedback_valid_;
  }

  if (!control || !valid || !std::isfinite(absolute_yaw) || !std::isfinite(absolute_pitch)) {
    publish_ethercat_relative(false, false, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
    return;
  }

  const float delta_yaw =
    static_cast<float>(wrap_rad(static_cast<double>(absolute_yaw) - static_cast<double>(imu_yaw)));
  const float delta_pitch =
    static_cast<float>(static_cast<double>(absolute_pitch) - static_cast<double>(imu_pitch));
  publish_ethercat_relative(true, fire, delta_yaw, 0.0F, 0.0F, delta_pitch, 0.0F, 0.0F);
}

void Gimbal::send(io::VisionToGimbal VisionToGimbal)
{
  tx_data_.mode = VisionToGimbal.mode;
  tx_data_.yaw = VisionToGimbal.yaw;
  tx_data_.yaw_vel = VisionToGimbal.yaw_vel;
  tx_data_.yaw_acc = VisionToGimbal.yaw_acc;
  tx_data_.pitch = VisionToGimbal.pitch;
  tx_data_.pitch_vel = VisionToGimbal.pitch_vel;
  tx_data_.pitch_acc = VisionToGimbal.pitch_acc;
  tx_data_.crc16 = tools::get_crc16(reinterpret_cast<uint8_t *>(&tx_data_),
                                    sizeof(tx_data_) - sizeof(tx_data_.crc16));

  if (simulate_)
    return;

  if (transport_ == GimbalTransport::ethercat) {
    publish_ethercat_relative(VisionToGimbal.mode != 0, VisionToGimbal.mode == 2,
                              VisionToGimbal.yaw, VisionToGimbal.yaw_vel, VisionToGimbal.yaw_acc,
                              VisionToGimbal.pitch, VisionToGimbal.pitch_vel,
                              VisionToGimbal.pitch_acc);
    return;
  }

  if (transport_ != GimbalTransport::serial)
    return;

  write_tx_data();
}

void Gimbal::send(bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch,
                  float pitch_vel, float pitch_acc)
{
  tx_data_.mode = control ? (fire ? 2 : 1) : 0;
  tx_data_.yaw = yaw;
  tx_data_.yaw_vel = yaw_vel;
  tx_data_.yaw_acc = yaw_acc;
  tx_data_.pitch = pitch;
  tx_data_.pitch_vel = pitch_vel;
  tx_data_.pitch_acc = pitch_acc;
  tx_data_.crc16 = tools::get_crc16(reinterpret_cast<uint8_t *>(&tx_data_),
                                    sizeof(tx_data_) - sizeof(tx_data_.crc16));

  if (simulate_)
    return;

  if (transport_ == GimbalTransport::ethercat) {
    publish_ethercat_relative(control, fire, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc);
    return;
  }

  if (transport_ != GimbalTransport::serial)
    return;

  // // 打印十六进制数据
  // std::string hex_str;
  // uint8_t * data_ptr = reinterpret_cast<uint8_t *>(&tx_data_);
  // for (size_t i = 0; i < sizeof(tx_data_); ++i) {
  //   hex_str += fmt::format("{:02x} ", data_ptr[i]);
  // }
  // tools::logger()->info("[Gimbal Send HEX] {}", hex_str);

  write_tx_data();
}

bool Gimbal::write_tx_data()
{
  try {
    const auto written = serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
    if (written == sizeof(tx_data_))
      return true;
    const auto failures = ++write_failure_count_;
    if (failures <= 3 || failures % 100 == 0)
      tools::logger()->warn("[Gimbal] Short serial write: {}/{} bytes (failures={})", written,
                            sizeof(tx_data_), failures);
  } catch (const std::exception & e) {
    const auto failures = ++write_failure_count_;
    if (failures <= 3 || failures % 100 == 0)
      tools::logger()->warn("[Gimbal] Failed to write serial (failures={}): {}", failures,
                            e.what());
  }
  return false;
}

bool Gimbal::read(uint8_t * buffer, size_t size)
{
  try {
    return serial_.read(buffer, size) == size;
  } catch (const std::exception & e) {
    // tools::logger()->warn("[Gimbal] Failed to read serial: {}", e.what());
    return false;
  }
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read_thread started.");
  int error_count = 0;
  GimbalFrameParser<GimbalToVision> parser;
  auto last_rate_log = std::chrono::steady_clock::time_point{};

  while (!quit_) {
    if (error_count > 5000000) {
      error_count = 0;
      tools::logger()->warn("[Gimbal] Too many errors, attempting to reconnect...");
      reconnect();
      continue;
    }

    std::array<uint8_t, sizeof(GimbalToVision)> chunk{};
    size_t count = 0;
    try {
      count = serial_.read(chunk.data(), chunk.size());
    } catch (const std::exception &) {
      ++error_count;
      continue;
    }
    if (count == 0) {
      ++error_count;
      continue;
    }
    for (size_t i = 0; i < count && !quit_; ++i) {
      if (!parser.push(chunk[i], rx_data_, skip_crc_))
        continue;
      auto t = std::chrono::steady_clock::now();
      error_count = 0;
      Eigen::Quaterniond q(rx_data_.q[0], rx_data_.q[1], rx_data_.q[2], rx_data_.q[3]);
      if (!q.coeffs().allFinite() || !std::isfinite(q.norm()) || q.norm() < 1e-6 ||
          !std::isfinite(rx_data_.yaw_vel) || !std::isfinite(rx_data_.pitch_vel)) {
        std::lock_guard<std::mutex> lock(mutex_);
        feedback_valid_ = false;
        continue;
      }
      if (!orientations_.push(q, t))
        continue;
      q.normalize();
      // 按配置的云台关节轴顺序（zxy_neg_y 或 zyx_neg_x）提取反馈角。
      Eigen::Vector3d angles = tools::gimbal_eulers(q, frame_);
      double yaw_angle = angles[0];    // yaw (Z)
      double pitch_angle = angles[1];  // pitch (X or Y)
      // double roll_angle  = zxy[2];  // Y

      // tools::logger()->info(
      //   "[Gimbal] Euler from q (ZXY) -> Yaw(Z): {:.4f} rad ({:.2f} deg), Pitch(X): {:.4f} rad ({:.2f} deg), Roll(Y): {:.4f} rad ({:.2f} deg)",
      //   yaw_angle, yaw_angle * 180.0 / M_PI,
      //   pitch_angle, pitch_angle * 180.0 / M_PI,
      //   roll_angle, roll_angle * 180.0 / M_PI);
      // 打印原始数据
      std::string raw_hex;
      for (size_t i = 0; i < sizeof(rx_data_); ++i) {
        raw_hex += fmt::format("{:02x} ", reinterpret_cast<uint8_t *>(&rx_data_)[i]);
      }
      // tools::logger()->debug("[Gimbal] Raw data: {}", raw_hex);

      // 打印四元数
      // tools::logger()->debug("[Gimbal] Quaternion: q=[{}, {}, {}, {}]", q.w(), q.x(), q.y(), q.z());

      // if (last_rate_log == std::chrono::steady_clock::time_point{} ||
      //     t - last_rate_log >= std::chrono::seconds(1)) {
      //   tools::logger()->info(
      //     "[GimbalRxRate] feedback (rad/s): yaw={:.6f}, pitch={:.6f}",
      //     static_cast<float>(rx_data_.yaw_vel), static_cast<float>(rx_data_.pitch_vel));
      //   last_rate_log = t;
      // }

      std::lock_guard<std::mutex> lock(mutex_);

      // MCU angular rates already use rad/s, matching the planner state.
      state_.yaw = yaw_angle;
      state_.yaw_vel = rx_data_.yaw_vel;
      state_.pitch = pitch_angle;
      state_.pitch_vel = rx_data_.pitch_vel;
      state_.bullet_speed = rx_data_.bullet_speed;
      // tools::logger()->info("[Gimbal] bullet_speed: {:.2f}", state_.bullet_speed);
      state_.bullet_count = rx_data_.bullet_count;
      state_.enemy_color = rx_data_.enemy_color;
      feedback_timestamp_ = t;
      feedback_q_ = q;
      ++feedback_sequence_;
      feedback_valid_ = true;

      switch (rx_data_.mode) {
      case 0:
        mode_ = GimbalMode::IDLE;
        break;
      case 1:
        mode_ = GimbalMode::AUTO_AIM;
        break;
      default:
        mode_ = GimbalMode::IDLE;
        tools::logger()->warn("[Gimbal] Invalid mode: {}", rx_data_.mode);
        break;
      }
    }
  }

  tools::logger()->info("[Gimbal] read_thread stopped.");
}

void Gimbal::reconnect()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    feedback_valid_ = false;
  }
  int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    tools::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
    try {
      serial_.close();
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } catch (...) {
    }

    try {
      serial_.open();  // 尝试重新打开
      orientations_.clear();
      tools::logger()->info("[Gimbal] Reconnected serial successfully.");
      break;
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}

void Gimbal::ethercat_read_thread()
{
  tools::logger()->info("[Gimbal] EtherCAT shared-memory read thread started ({}).",
                        ethercat_config_.shm_name);
  const auto stale_timeout = std::chrono::milliseconds(ethercat_config_.stale_timeout_ms);
  std::uint32_t last_seq = 0U;
  auto last_rx_wall = std::chrono::steady_clock::now();
  bool waiting_logged = false;

  const auto sleep_interruptible = [&](std::chrono::milliseconds duration) {
    constexpr auto kStep = std::chrono::milliseconds(20);
    auto remaining = duration;
    while (!quit_ && remaining > std::chrono::milliseconds::zero()) {
      const auto chunk = std::min(remaining, kStep);
      std::this_thread::sleep_for(chunk);
      remaining -= chunk;
    }
  };

  while (!quit_) {
    bool connected = false;
    {
      std::lock_guard<std::mutex> lock(ethercat_mailbox_mutex_);
      connected = ethercat_mailbox_ != nullptr;
    }

    if (!connected) {
      try {
        auto mailbox = std::make_unique<ethercat::Mailbox>(ethercat_config_.shm_name,
                                                           ethercat::Mailbox::Role::peer);
        {
          std::lock_guard<std::mutex> lock(ethercat_mailbox_mutex_);
          ethercat_mailbox_ = std::move(mailbox);
        }
        last_seq = 0U;
        last_rx_wall = std::chrono::steady_clock::now();
        waiting_logged = false;
        tools::logger()->info("[Gimbal] Connected to EtherCAT shared memory {}.",
                              ethercat_config_.shm_name);
      } catch (const std::exception & e) {
        if (!waiting_logged) {
          tools::logger()->warn("[Gimbal] Waiting for EtherCAT shared memory {}: {}",
                                ethercat_config_.shm_name, e.what());
          waiting_logged = true;
        }
        sleep_interruptible(std::chrono::milliseconds(200));
        continue;
      }
    }

    ethercat::protocol::RobotToVision rx{};
    std::uint32_t seq = 0U;
    bool has_sample = false;
    {
      std::lock_guard<std::mutex> lock(ethercat_mailbox_mutex_);
      if (ethercat_mailbox_)
        has_sample = ethercat_mailbox_->read_state(rx, seq);
    }

    const auto now = std::chrono::steady_clock::now();
    if (has_sample && seq != last_seq) {
      last_seq = seq;
      last_rx_wall = now;

      const auto sample_time = now;

      Eigen::Quaterniond q(rx.q[0], rx.q[1], rx.q[2], rx.q[3]);
      const bool sample_ok = q.coeffs().allFinite() && std::isfinite(q.norm()) &&
                             q.norm() >= 1e-6 && std::isfinite(rx.yaw_vel) &&
                             std::isfinite(rx.pitch_vel);
      if (!sample_ok) {
        std::lock_guard<std::mutex> lock(mutex_);
        feedback_valid_ = false;
        continue;
      }

      if (!orientations_.push(q, sample_time))
        continue;

      q.normalize();
      const auto angles = tools::gimbal_eulers(q, frame_);

      std::lock_guard<std::mutex> lock(mutex_);
      state_.yaw = static_cast<float>(angles[0]);
      state_.pitch = static_cast<float>(angles[1]);
      state_.yaw_vel = rx.yaw_vel;
      state_.pitch_vel = rx.pitch_vel;
      state_.bullet_speed = (rx.bullet_speed > 0.0F && std::isfinite(rx.bullet_speed))
                              ? rx.bullet_speed
                              : ethercat_config_.default_bullet_speed;
      state_.bullet_count = rx.bullet_count;
      state_.enemy_color = rx.enemy_color;
      mode_ = GimbalMode::AUTO_AIM;

      feedback_timestamp_ = sample_time;
      feedback_q_ = q;
      ++feedback_sequence_;
      feedback_valid_ = true;
      continue;
    }

    if (now - last_rx_wall > stale_timeout) {
      tools::logger()->warn("[Gimbal] EtherCAT shared memory {} stale for {} ms; reconnecting...",
                            ethercat_config_.shm_name, ethercat_config_.stale_timeout_ms);
      {
        std::lock_guard<std::mutex> lock(ethercat_mailbox_mutex_);
        ethercat_mailbox_.reset();
      }
      orientations_.clear();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        feedback_valid_ = false;
        ethercat_yaw_encoder_valid_ = false;
        ethercat_pitch_mech_valid_ = false;
        external_rates_ = tools::AngleRateEstimator{};
      }
      last_seq = 0U;
      sleep_interruptible(std::chrono::milliseconds(100));
      continue;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  tools::logger()->info("[Gimbal] EtherCAT shared-memory read thread stopped.");
}

}  // namespace io
