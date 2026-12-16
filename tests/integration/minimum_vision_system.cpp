#include <chrono>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/dm_imu/dm_imu.hpp"
#include "tasks/auto_aim/detection/mt_detector.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/geometry/solver.hpp"
#include "tasks/auto_aim/tracking/tracker.hpp"
#include "tools/estimation/angle_rate_estimator.hpp"
#include "tools/runtime/exiter.hpp"
#include "tools/image/img_tools.hpp"
#include "tools/diagnostics/logger.hpp"
#include "tools/math/gimbal_frame.hpp"
#include "tools/math/math_tools.hpp"
#include "tools/diagnostics/plotter.hpp"

const std::string keys = "{help h usage ? |                        | 输出命令行参数说明}"
                         "{@config-path   | configs/standard3.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  tools::Plotter plotter;
  io::Camera camera(config_path);
  io::DM_IMU dm_imu;

  auto_aim::multithread::MultiThreadDetector detector(config_path);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  const auto gimbal_frame = tools::parse_gimbal_frame(tools::YamlConfig(config_path));
  auto_aim::Planner planner(config_path);
  tools::AngleRateEstimator feedback_rates;

  auto detect_thread = std::thread([&]() {
    while (!exiter.exit()) {
      cv::Mat image;
      std::chrono::steady_clock::time_point timestamp;
      camera.read(image, timestamp);
      if (image.empty())
        break;
      detector.submit(image, timestamp, cv::Rect(0, 0, image.cols, image.rows));
    }
  });

  auto last_t = std::chrono::steady_clock::now();
  nlohmann::json data;

  while (!exiter.exit()) {
    auto detection = detector.wait_pop_for(std::chrono::milliseconds(50));
    if (!detection)
      continue;
    auto img = std::move(detection->source);
    auto armors = std::move(detection->armors);
    const auto t = detection->timestamp;

    Eigen::Quaterniond q = dm_imu.imu_at(t);

    solver.set_R_gimbal2world(q);

    Eigen::Vector3d gimbal_pos = tools::gimbal_eulers(solver.R_gimbal2world(), gimbal_frame);

    auto targets = tracker.track(armors, t);

    const std::optional<auto_aim::Target> plan_target =
      targets.empty() ? std::nullopt : std::optional<auto_aim::Target>(targets.front());
    auto_aim::PlanningState state;
    state.R_gimbal2world = solver.R_gimbal2world();
    const auto rates = feedback_rates.update(gimbal_pos.head<2>(), t);
    state.yaw = gimbal_pos[0];
    state.pitch = gimbal_pos[1];
    state.yaw_vel = rates ? (*rates)[0] : 0.0;
    state.pitch_vel = rates ? (*rates)[1] : 0.0;
    state.timestamp = t;
    state.valid = rates.has_value();
    auto plan = planner.plan_at(plan_target, t, 22.0, state);

    auto dt = tools::delta_time(t, last_t);
    last_t = t;

    data["dt"] = dt;
    data["fps"] = 1 / dt;
    data["plan_yaw"] = plan.yaw;
    data["plan_pitch"] = plan.pitch;
    data["fire"] = plan.fire ? 1 : 0;
    plotter.plot(data);
    // 装甲板原始观测数据
    data["armor_num"] = armors.size();
    if (!armors.empty()) {
      auto min_x = 1e10;
      auto & armor = armors.front();
      for (auto & a : armors) {
        if (a.center.x < min_x) {
          min_x = a.center.x;
          armor = a;
        }
      }  //always left
      solver.solve(armor);
      data["armor_x"] = armor.xyz_in_world[0];
      data["armor_y"] = armor.xyz_in_world[1];
      data["armor_yaw"] = armor.ypr_in_world[0];
      data["armor_yaw_raw"] = armor.yaw_raw;
    }

    if (!img.empty() && !targets.empty()) {
      auto target = targets.front();
      tools::draw_text(img, fmt::format("[{}]", tracker.state()), {10, 30}, {255, 255, 255});

      // 当前帧target更新后
      std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 255, 0});
      }

      // planner 的瞄准位置
      Eigen::Vector4d aim_xyza = plan.aim_debug.xyza;
      auto image_points =
        solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
      if (plan.aim_debug.display_valid)
        tools::draw_points(img, image_points, {0, 0, 255});  // red
      else
        tools::draw_points(img, image_points, {255, 0, 0});  // blue

      // 观测器内部数据
      Eigen::VectorXd x = target.ekf_x();
      data["x"] = x[0];
      data["vx"] = x[1];
      data["y"] = x[2];
      data["vy"] = x[3];
      data["z"] = x[4];
      data["vz"] = x[5];
      data["a"] = x[6];
      data["w"] = x[7];
      data["r"] = x[8];
      data["l"] = x[9];
      data["h"] = x[10];
      data["last_id"] = target.last_id;
      data["distance"] = std::sqrt(x[0] * x[0] + x[2] * x[2] + x[4] * x[4]);

      // 卡方检验数据
      data["residual_yaw"] = target.ekf().data.at("residual_yaw");
      data["residual_pitch"] = target.ekf().data.at("residual_pitch");
      data["residual_distance"] = target.ekf().data.at("residual_distance");
      data["residual_angle"] = target.ekf().data.at("residual_angle");
      data["nis"] = target.ekf().data.at("nis");
      data["nees"] = target.ekf().data.at("nees");
      data["nis_fail"] = target.ekf().data.at("nis_fail");
      data["nees_fail"] = target.ekf().data.at("nees_fail");
      data["recent_nis_failures"] = target.ekf().data.at("recent_nis_failures");
    }
    if (!img.empty()) {
      cv::resize(img, img, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
      cv::imshow("reprojection", img);
      if (cv::waitKey(1) == 'q')
        break;
    }
  }

  camera.stop();
  detector.close();
  if (detect_thread.joinable())
    detect_thread.join();
  detector.join();

  return 0;
}
