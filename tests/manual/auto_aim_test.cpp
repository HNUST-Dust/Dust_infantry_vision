#include <fmt/core.h>

#include <chrono>
#include <fstream>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/geometry/solver.hpp"
#include "tasks/auto_aim/tracking/tracker.hpp"
#include "tasks/auto_aim/detection/yolo.hpp"
#include "tools/estimation/angle_rate_estimator.hpp"
#include "tools/runtime/exiter.hpp"
#include "tools/image/img_tools.hpp"
#include "tools/diagnostics/logger.hpp"
#include "tools/math/gimbal_frame.hpp"
#include "tools/math/math_tools.hpp"
#include "tools/diagnostics/plotter.hpp"

const std::string keys = "{help h usage ? |                        | 输出命令行参数说明}"
                         "{@config-path   | configs/standard3.yaml | 位置参数，yaml配置文件路径 }"
                         "{start-index s  | 0                 | 视频起始帧下标    }"
                         "{end-index e    | 0                 | 视频结束帧下标    }"
                         "{@input-path    | assets/demo/demo  | avi和txt文件的路径}";

int main(int argc, char * argv[])
{
  // 读取命令行参数
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }
  auto input_path = cli.get<std::string>(1);
  auto start_index = cli.get<int>("start-index");
  auto end_index = cli.get<int>("end-index");

  tools::Plotter plotter;
  tools::Exiter exiter;

  auto video_path = fmt::format("{}.avi", input_path);
  auto text_path = fmt::format("{}.txt", input_path);
  cv::VideoCapture video(video_path);
  std::ifstream text(text_path);

  auto_aim::YOLO yolo(config_path);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  const auto gimbal_frame = tools::parse_gimbal_frame(tools::YamlConfig(config_path));
  auto_aim::Planner planner(config_path);
  tools::AngleRateEstimator feedback_rates;

  cv::Mat img, drawing;
  auto t0 = std::chrono::steady_clock::now();

  auto_aim::Target last_target;
  double last_t = -1;

  video.set(cv::CAP_PROP_POS_FRAMES, start_index);
  for (int i = 0; i < start_index; i++) {
    double t, w, x, y, z;
    if (!(text >> t >> w >> x >> y >> z))
      break;
  }

  for (int frame_count = start_index; !exiter.exit(); frame_count++) {
    if (end_index > 0 && frame_count > end_index)
      break;

    video.read(img);
    if (img.empty())
      break;

    double t, w, x, y, z;
    if (!(text >> t >> w >> x >> y >> z))
      break;
    auto timestamp = t0 + std::chrono::microseconds(int(t * 1e6));

    /// 自瞄核心逻辑

    solver.set_R_gimbal2world({w, x, y, z});

    auto yolo_start = std::chrono::steady_clock::now();
    auto armors = yolo.detect(img, frame_count);

    auto tracker_start = std::chrono::steady_clock::now();
    auto targets = tracker.track(armors, timestamp);

    const std::optional<auto_aim::Target> plan_target =
      targets.empty() ? std::nullopt : std::optional<auto_aim::Target>(targets.front());
    // 离线回放：基准时刻取视频时间戳 + 5ms 的 detector/planner 预算，对应旧 Aimer 的 to_now=false
    auto planner_start = std::chrono::steady_clock::now();
    auto_aim::PlanningState state;
    state.R_gimbal2world = solver.R_gimbal2world();
    const auto angles = tools::gimbal_eulers(state.R_gimbal2world, gimbal_frame);
    const auto rates = feedback_rates.update(angles.head<2>(), timestamp);
    state.yaw = angles[0];
    state.pitch = angles[1];
    state.yaw_vel = rates ? (*rates)[0] : 0.0;
    state.pitch_vel = rates ? (*rates)[1] : 0.0;
    state.timestamp = timestamp;
    state.valid = rates.has_value();
    auto plan = planner.plan_at(plan_target, timestamp + std::chrono::milliseconds(5), 27.0, state);
    /// 调试输出

    auto finish = std::chrono::steady_clock::now();
    tools::logger()->info("[{}] yolo: {:.1f}ms, tracker: {:.1f}ms, planner: {:.1f}ms", frame_count,
                          tools::delta_time(tracker_start, yolo_start) * 1e3,
                          tools::delta_time(planner_start, tracker_start) * 1e3,
                          tools::delta_time(finish, planner_start) * 1e3);

    tools::draw_text(img,
                     fmt::format("plan is {},{:.4f},{:.4f},fire:{}", plan.control, plan.yaw,
                                 plan.pitch, plan.fire),
                     {10, 60}, {154, 50, 205});

    Eigen::Quaternion gimbal_q = {w, x, y, z};
    tools::draw_text(
      img,
      fmt::format("gimbal yaw{:.4f}",
                  (tools::gimbal_eulers(gimbal_q.toRotationMatrix(), gimbal_frame))[0]),
      {10, 90}, {255, 255, 255});

    nlohmann::json data;

    // 装甲板原始观测数据
    data["armor_num"] = armors.size();
    if (!armors.empty()) {
      const auto & armor = armors.front();
      data["armor_x"] = armor.xyz_in_world[0];
      data["armor_y"] = armor.xyz_in_world[1];
      data["armor_yaw"] = armor.ypr_in_world[0];
      data["armor_yaw_raw"] = armor.yaw_raw;
      data["armor_center_x"] = armor.center_norm.x;
      data["armor_center_y"] = armor.center_norm.y;
    }

    Eigen::Quaternion q{w, x, y, z};
    auto yaw = tools::gimbal_eulers(q, gimbal_frame)[0];
    data["gimbal_yaw"] = yaw;
    data["cmd_yaw"] = plan.yaw;
    data["fire"] = plan.fire;

    if (!targets.empty()) {
      auto target = targets.front();

      if (last_t == -1) {
        last_target = target;
        last_t = t;
        continue;
      }

      std::vector<Eigen::Vector4d> armor_xyza_list;

      // 当前帧target更新后
      armor_xyza_list = target.armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 255, 0});
      }

      // planner 的瞄准位置（决策时刻策略选中的那块装甲板）
      Eigen::Vector4d aim_xyza = plan.aim_debug.xyza;
      auto image_points =
        solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
      if (plan.aim_debug.display_valid)
        tools::draw_points(img, image_points, {0, 0, 255});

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

    plotter.plot(data);

    cv::resize(img, img, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
    cv::imshow("reprojection", img);
    auto key = cv::waitKey(30);
    if (key == 'q')
      break;
  }

  return 0;
}
