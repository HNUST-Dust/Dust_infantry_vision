#include "io/gimbal/gimbal.hpp"

#include <chrono>
#include <opencv2/opencv.hpp>
#include <thread>

#include "tools/runtime/exiter.hpp"
#include "tools/diagnostics/logger.hpp"
#include "tools/math/math_tools.hpp"
#include "tools/diagnostics/plotter.hpp"

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{f              |                        | 是否开火（串口模式）}"
  "{c control      |                        | EtherCAT 模式下启用控制输出（默认只读）}"
  "{yaw_delta      | 0.0                    | EtherCAT 控制模式下相对初始 yaw 的偏移（rad）}"
  "{pitch_delta    | 0.0                    | EtherCAT 控制模式下相对初始 pitch 的偏移（rad）}"
  "{@config-path   | configs/standard3.yaml | 位置参数，yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto test_fire = cli.get<bool>("f");
  auto ethercat_control = cli.get<bool>("control");
  auto yaw_delta = cli.get<float>("yaw_delta");
  auto pitch_delta = cli.get<float>("pitch_delta");
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  tools::Plotter plotter;

  io::Gimbal gimbal(config_path);
  const bool ethercat_mode = gimbal.is_ethercat();
  if (ethercat_mode) {
    tools::logger()->info(
      "[gimbal_test] EtherCAT mode: control={}, yaw_delta={:.3f} rad, pitch_delta={:.3f} rad",
      ethercat_control, yaw_delta, pitch_delta);
  }

  auto t0 = std::chrono::steady_clock::now();
  auto last_log = t0 - 1s;
  auto last_mode = gimbal.mode();
  uint16_t last_bullet_count = 0;
  bool base_latched = false;
  float base_yaw = 0.0F;
  float base_pitch = 0.0F;

  auto fire = false;
  auto fire_count = 0;
  auto fire_stamp = std::chrono::steady_clock::now();
  auto first_fired = false;

  while (!exiter.exit()) {
    auto mode = gimbal.mode();

    if (mode != last_mode) {
      tools::logger()->info("Gimbal mode changed: {}", gimbal.str(mode));
      last_mode = mode;
    }

    auto t = std::chrono::steady_clock::now();
    auto feedback = gimbal.feedback();
    auto state = feedback.state;
    auto orientation = gimbal.orientation_at(t);
    if (!orientation || (ethercat_mode && !feedback.valid)) {
      if (ethercat_mode) {
        gimbal.send(false, false, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
        if (tools::delta_time(t, last_log) >= 1.0) {
          tools::logger()->info("[gimbal_test] Waiting for EtherCAT IMU quaternion...");
          last_log = t;
        }
        std::this_thread::sleep_for(9ms);
      } else {
        gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
      }
      continue;
    }
    auto ypr = tools::gimbal_eulers(orientation->q, gimbal.frame());

    auto fired = state.bullet_count < last_bullet_count;
    last_bullet_count = state.bullet_count;

    if (!first_fired && fired) {
      first_fired = true;
      tools::logger()->info("Gimbal first fired after: {:.3f}s", tools::delta_time(t, fire_stamp));
    }

    if (fire && fire_count > 20) {
      // 0.2 s
      fire = false;
      fire_count = 0;
    } else if (!fire && fire_count > 100) {
      // 1s
      fire = true;
      fire_count = 0;
      fire_stamp = t;
      first_fired = false;
    }
    fire_count++;

    if (ethercat_mode) {
      if (!base_latched) {
        base_yaw = state.yaw;
        base_pitch = state.pitch;
        base_latched = true;
      }
      const float target_yaw = base_yaw + yaw_delta;
      const float target_pitch = base_pitch + pitch_delta;
      const float rel_yaw =
        static_cast<float>(tools::limit_rad(static_cast<double>(target_yaw) - state.yaw));
      const float rel_pitch = target_pitch - state.pitch;
      gimbal.send(ethercat_control, false, rel_yaw, 0.0F, 0.0F, rel_pitch, 0.0F, 0.0F);
      if (tools::delta_time(t, last_log) >= 1.0) {
        tools::logger()->info(
          "[gimbal_test] yaw={:.4f} rad, pitch={:.4f} rad, vyaw={:.3f}, vpitch={:.3f}, "
          "control={}, target=({:.4f}, {:.4f}), delta=({:.4f}, {:.4f})",
          state.yaw, state.pitch, state.yaw_vel, state.pitch_vel, ethercat_control, target_yaw,
          target_pitch, rel_yaw, rel_pitch);
        last_log = t;
      }
    } else {
      gimbal.send(true, test_fire && fire, 1, 0, 0, 0, 0, 0);
    }

    nlohmann::json data;
    data["q_yaw"] = ypr[0];
    data["q_pitch"] = ypr[1];
    data["yaw"] = state.yaw;       // radians
    data["vyaw"] = state.yaw_vel;  // rad/s
    data["pitch"] = state.pitch;
    data["vpitch"] = state.pitch_vel;
    data["bullet_speed"] = state.bullet_speed;
    data["bullet_count"] = state.bullet_count;
    data["fired"] = fired ? 1 : 0;
    data["fire"] = test_fire && fire ? 1 : 0;
    data["t"] = tools::delta_time(t, t0);
    plotter.plot(data);

    std::this_thread::sleep_for(9ms);
  }

  if (ethercat_mode)
    gimbal.send(false, false, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F);
  else
    gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
