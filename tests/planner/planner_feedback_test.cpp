#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tools/estimation/angle_rate_estimator.hpp"
#include "tools/math/trajectory.hpp"
#include "tools/runtime/yaml_config.hpp"

using namespace std::chrono_literals;

namespace
{
void require(bool condition, const std::string & message)
{
  if (!condition)
    throw std::runtime_error(message);
}

struct Config
{
  std::filesystem::path directory;
  std::string path;
  explicit Config(int iterations = 0, bool auto_fire = true, double rho = 0.0)
  {
    char pattern[] = "/tmp/dust-planner-feedback-XXXXXX";
    const char * created = mkdtemp(pattern);
    if (!created)
      throw std::runtime_error("mkdtemp failed");
    directory = created;
    path = (directory / "test.yaml").string();
    std::ofstream out(path);
    out << "yaw_offset: 0\npitch_offset: 0\n"
        << "fire_thresh: 0.01\n"
        << "decision_speed: 8\nlaunch_delay_time: 0.01\n"
        << "comming_angle: 55\nleaving_angle: 20\nfirst_tolerance: 1\n"
        << "second_tolerance: 0.5\njudge_distance: 5\nauto_fire: " << (auto_fire ? "true" : "false")
        << "\n"
        << "max_yaw_acc: 150\nmax_pitch_acc: 100\nQ_yaw: [9e9, 0]\n"
        << "Q_pitch: [9e9, 0]\nR_yaw: [1]\nR_pitch: [1]\n"
        << "\n";
    if (iterations > 0)
      out << "mpc_max_iter: " << iterations << "\n";
    if (rho > 0.0)
      out << "mpc_rho: " << rho << "\n";
    if (!out)
      throw std::runtime_error("test config write failed");
  }
  ~Config()
  {
    std::filesystem::remove_all(directory);
  }
};

Eigen::Matrix3d rotation(double yaw, double pitch, double roll = 0.0)
{
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitY()))
    .toRotationMatrix();
}

auto_aim::PlanningState state_at(std::chrono::steady_clock::time_point at, double yaw = 0.0,
                                 double pitch = 0.0, double yaw_rate = 0.0, double pitch_rate = 0.0,
                                 double roll = 0.0)
{
  auto_aim::PlanningState state;
  state.yaw = yaw;
  state.pitch = pitch;
  state.yaw_vel = yaw_rate;
  state.pitch_vel = pitch_rate;
  state.R_gimbal2world = rotation(yaw, pitch, roll);
  state.timestamp = at;
  state.valid = true;
  state.rates_measured = true;
  return state;
}

auto_aim::Target target_at(std::chrono::steady_clock::time_point at, double yaw, double height = 0)
{
  auto_aim::Armor armor(0, 1.0F, cv::Rect(0, 0, 20, 10), {{0, 0}, {20, 0}, {20, 10}, {0, 10}});
  armor.xyz_in_world = {3 * std::sin(yaw), -3 * std::cos(yaw), height};
  armor.ypr_in_world = {yaw - M_PI / 2, 0, 0};
  return auto_aim::Target(armor, at, 0.25, 4, Eigen::VectorXd::Ones(11));
}

void check_solver(const auto_aim::Plan & plan, const std::string & label)
{
  if (!plan.control) {
    std::cerr << label << ": yaw iter=" << plan.yaw_mpc.iterations
              << " pri=" << plan.yaw_mpc.primal_residual << " dua=" << plan.yaw_mpc.dual_residual
              << "; pitch iter=" << plan.pitch_mpc.iterations
              << " pri=" << plan.pitch_mpc.primal_residual
              << " dua=" << plan.pitch_mpc.dual_residual << "\n";
  }
  require(plan.control && plan.yaw_mpc.solved && plan.pitch_mpc.solved, label + ": no valid solve");
  require(std::abs(plan.yaw_acc) <= 150.002 && std::abs(plan.pitch_acc) <= 100.002,
          label + ": acceleration limit");
}

void check_tiny_costs()
{
  // Compare the first action to the analytic scalar infinite-horizon LQR gain.
  const double expected = ((1 + std::sqrt(1.4)) / 2) / (0.1 + (1 + std::sqrt(1.4)) / 2);
  for (double rho : {0.01, 0.3, 1.0}) {
    TinySolver * solver = nullptr;
    const auto scalar = [](double value) { return Eigen::MatrixXd::Constant(1, 1, value); };
    require(tiny_setup(&solver, scalar(1), scalar(1), scalar(0), scalar(1), scalar(0.1), rho, 1, 1,
                       40, 0) == 0,
            "scalar setup");
    tiny_set_bound_constraints(
      solver, Eigen::MatrixXd::Constant(1, 40, -100), Eigen::MatrixXd::Constant(1, 40, 100),
      Eigen::MatrixXd::Constant(1, 39, -10), Eigen::MatrixXd::Constant(1, 39, 10));
    solver->settings->max_iter = 1000;
    solver->settings->abs_pri_tol = 1e-8;
    solver->settings->abs_dua_tol = 1e-8;
    solver->work->Xref.setOnes();
    tiny_set_x0(solver, Eigen::VectorXd::Zero(1));
    const int status = tiny_solve(solver);
    const double action = solver->work->u(0, 0);
    tiny_cleanup(solver);
    require(status == 0 && std::abs(action - expected) < 1e-4,
            "ADMM penalty must not change the reference cost");
  }
}

void check_acceleration_scaling()
{
  using namespace auto_aim;
  MpcConfig low_config;
  low_config.max_acc = 20;
  low_config.q = {9e9, 1e7};
  auto high_config = low_config;
  high_config.max_acc = 50;
  MpcAxis low(low_config), high(high_config);
  for (double error : {-0.01, -0.003, -0.001, 0.0, 0.001, 0.003, 0.01}) {
    for (double velocity : {-0.1, 0.0, 0.1}) {
      AxisReference reference = AxisReference::Zero();
      reference.row(0).setConstant(error);
      const auto low_result = low.solve({0, velocity}, reference);
      const auto high_result = high.solve({0, velocity}, reference);
      require(low_result.solved && high_result.solved, "Scaling comparison must solve");
      const auto low_acc = (low.inputs() * low_config.max_acc).eval();
      const auto high_acc = (high.inputs() * high_config.max_acc).eval();
      require(low_acc.cwiseAbs().maxCoeff() < 19 && high_acc.cwiseAbs().maxCoeff() < 19,
              "Scaling comparison must stay inside both physical limits for the full horizon");
      require((low_acc - high_acc).cwiseAbs().maxCoeff() < 1e-9 &&
                (low.states() - high.states()).cwiseAbs().maxCoeff() < 1e-10,
              "Inactive acceleration limits must not change low-amplitude control");
    }
  }
  for (double error : {-0.5, 0.5}) {
    AxisReference reference = AxisReference::Zero();
    reference.row(0).setConstant(error);
    const auto result = high.solve({0, 0}, reference);
    require(result.solved, "Large acceleration request must solve");
    const auto accelerations = (high.inputs() * high_config.max_acc).eval();
    require(accelerations.cwiseAbs().maxCoeff() <= 50.0 + 1e-9 && accelerations(0, 0) * error > 0 &&
              std::abs(accelerations(0, 0)) > 20,
            "Fixed scaling must still allow the configured physical acceleration");
    for (int k = 0; k < HORIZON - 1; ++k) {
      require(std::abs(high.states()(0, k + 1) - high.states()(0, k) - DT * high.states()(1, k)) <
                  1e-10 &&
                std::abs(high.states()(1, k + 1) - high.states()(1, k) - DT * accelerations(0, k)) <
                  1e-10,
              "Returned states and physical acceleration must use consistent units");
    }
    const auto repeated = high.solve({0, 0}, reference);
    require(repeated.solved &&
              (high.inputs() * high_config.max_acc - accelerations).cwiseAbs().maxCoeff() < 1e-12,
            "Repeated cold solves must preserve acceleration units");
  }
}

void check_fire_tolerances()
{
  const auto t = std::chrono::steady_clock::now();
  for (bool far : {false, true}) {
    for (double omega : {0.0, 8.0, 9.0, -9.0}) {
      Config config;
      {
        auto yaml = YAML::LoadFile(config.path);
        yaml["first_tolerance"] = 3;
        yaml["second_tolerance"] = 2;
        yaml["first_tolerance_high_speed"] = 4;
        yaml["second_tolerance_high_speed"] = 3;
        yaml["judge_distance"] = far ? 2 : 4;
        std::ofstream out(config.path);
        out << yaml;
      }
      auto_aim::Planner planner(config.path);
      auto target = target_at(t, 0.12);
      target.set_initial_omega(omega);
      const auto plan = planner.plan_at(target, t, 23, state_at(t));
      check_solver(plan, "distance/speed tolerance");
      const double expected = std::abs(omega) > 8 ? (far ? 3 : 4) : (far ? 2 : 3);
      require(std::abs(plan.fire_tolerance - expected / 57.3) < 1e-12,
              "Fire tolerance must select the distance/speed combination");
    }
  }
}

void check_directional_windows()
{
  using namespace auto_aim;
  const double r = 3.0 / 57.3;
  FireWindow window;
  window.enabled = true;
  window.base_tolerance = r;
  window.motion = {FireDirectionState::moving, 1, 1.0};
  require(!window.evaluate(-2.0 / 57.3, 0).passed && window.evaluate(2.0 / 57.3, 0).passed,
          "Reject insufficient lead while retaining the original ahead allowance");
  require(window.evaluate(-1.0 / 57.3, 2.0 / 57.3).passed &&
            !window.evaluate(-1.0 / 57.3, 2.5 / 57.3).passed,
          "Yaw and pitch must share the directional ellipse budget");
  require(!window.evaluate(-r * 0.5, 0).passed && !window.evaluate(r, 0).passed &&
            !window.evaluate(0, r).passed && window.evaluate(-r * 0.499, 0).passed &&
            !window.evaluate(-r * 0.501, 0).passed,
          "Both sides retain strict boundaries");
  for (auto state :
       {FireDirectionState::moving, FireDirectionState::unknown, FireDirectionState::stationary}) {
    window.motion.state = state;
    for (double ratio : {0.25, 0.5, 0.75, 1.0}) {
      window.lag_ratio = ratio;
      for (int y = -24; y <= 24; ++y) {
        for (int p = -24; p <= 24; ++p) {
          const double ey = y * r / 20, ep = p * r / 20;
          const bool old = std::hypot(ey, ep) < r;
          const auto check = window.evaluate(ey, ep);
          require(!check.passed || old, "New gate must be a subset of the old gate");
          if (ratio == 1 || state == FireDirectionState::stationary)
            require(check.passed == old, "Symmetric modes preserve the original circle");
          window.motion.direction = -1;
          require(window.evaluate(-ey, ep).passed == check.passed,
                  "Direction and error mirror together");
          window.motion.direction = 1;
          window.enabled = false;
          require(window.evaluate(ey, ep).passed == old, "Disabled mode preserves the old gate");
          window.enabled = true;
        }
      }
    }
  }
  window.lag_ratio = 0.5;
  window.motion.state = FireDirectionState::unknown;
  require(!window.evaluate(-0.75 * r, 0).passed && !window.evaluate(0.75 * r, 0).passed,
          "Unknown direction tightens both yaw sides");
  for (double invalid :
       {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()})
    require(!window.evaluate(invalid, 0).passed && !window.evaluate(0, invalid).passed,
            "Nonfinite errors must not pass");
  Plan plan;
  plan.control = plan.fire = true;
  plan.fire_tolerance = r;
  plan.fire_window = window;
  plan.fire_window.motion = {FireDirectionState::moving, 1, 1.0};
  plan.absolute_target_yaw = M_PI - 0.01;
  auto sent = plan.relative_to(-M_PI + 0.01, 0);
  require(sent.fire && sent.fire_window_check.passed &&
            std::abs(*sent.fire_window_check.aligned_yaw_error - 0.02) < 1e-7,
          "Latest feedback and wrapped yaw use the same directional gate");
  sent = plan.relative_to(plan.absolute_target_yaw - 0.75 * r, 0);
  require(!sent.fire && !sent.fire_window_check.passed,
          "Latest lagging feedback removes permission");
  plan.fire = false;
  require(!plan.relative_to(plan.absolute_target_yaw, 0).fire,
          "Feedback conversion cannot promote a rejected plan");
}

void check_directional_config()
{
  Config file;
  auto yaml = YAML::LoadFile(file.path);
  const auto save = [&] {
    std::ofstream out(file.path);
    out << yaml;
  };
  require(!auto_aim::PlannerConfig::parse(tools::YamlConfig(file.path))
             .fire_directional_tolerance_enabled,
          "Legacy configuration must default to symmetric tolerance");
  yaml["fire_directional_tolerance_enabled"] = true;
  yaml["fire_lag_tolerance_ratio"] = 0.5;
  yaml["fire_direction_min_yaw_rate"] = 0.05;
  save();
  const auto parsed = auto_aim::PlannerConfig::parse(tools::YamlConfig(file.path));
  const auto replay = YAML::Load(parsed.replay_yaml);
  require(parsed.fire_directional_tolerance_enabled &&
            replay["fire_lag_tolerance_ratio"].as<double>() == 0.5 &&
            replay["fire_direction_min_yaw_rate"].as<double>() == 0.05 &&
            replay["fire_directional_tolerance_enabled"].as<bool>(),
          "Replay config must capture all directional parameters");
  for (const auto & key :
       {"fire_lag_tolerance_ratio", "fire_direction_min_yaw_rate", "first_tolerance"}) {
    const auto original = YAML::Clone(yaml[key]);
    for (double value : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
      yaml[key] = value;
      save();
      bool rejected = false;
      try {
        auto_aim::PlannerConfig::parse(tools::YamlConfig(file.path));
      } catch (const std::invalid_argument &) {
        rejected = true;
      }
      require(rejected, "Invalid directional configuration must fail at load");
    }
    yaml[key] = original;
  }
  yaml["fire_lag_tolerance_ratio"] = 1.01;
  save();
  bool rejected = false;
  try {
    auto_aim::PlannerConfig::parse(tools::YamlConfig(file.path));
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  require(rejected, "Ratio cannot expand the original tolerance");
  yaml["fire_lag_tolerance_ratio"] = 0.5;
  yaml["fire_directional_tolerance_enabled"] = "typo";
  save();
  rejected = false;
  try {
    auto_aim::PlannerConfig::parse(tools::YamlConfig(file.path));
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  require(rejected, "Malformed enable flag must fail instead of silently disabling");
}

void check_tracking_threshold_switches()
{
  const auto t = std::chrono::steady_clock::now();
  for (double omega : {0.0, 8.0, -8.0, 8.01, -8.01}) {
    for (bool allow_high_speed : {false, true}) {
      Config config;
      auto yaml = YAML::LoadFile(config.path);
      yaml["fire_thresh"] = allow_high_speed ? 0.0 : 10.0;
      yaml["fire_thresh_high_speed"] = allow_high_speed ? 10.0 : 0.0;
      yaml["first_tolerance"] = 180.0;
      yaml["first_tolerance_high_speed"] = 180.0;
      {
        std::ofstream out(config.path);
        out << yaml;
      }
      auto_aim::Planner planner(config.path);
      auto target = target_at(t, 0.12);
      target.set_initial_omega(omega);
      const auto initial = state_at(t);
      const auto first = planner.plan_at(target, t, 23, initial);
      check_solver(first, "tracking threshold first solve");
      planner.restore_history({-1, true, first.absolute_target_yaw, t - 2ms});
      auto_aim::PlanningTrace trace;
      const auto plan = planner.plan_at(target, t, 23, initial, &trace);
      check_solver(plan, "tracking threshold switch");
      const bool high_speed = std::abs(omega) > 8.0;
      require(plan.fire == (high_speed == allow_high_speed),
              "MPC tracking threshold must switch by absolute target spin, including boundary");
      const auto replay_yaml = YAML::Load(trace.planner_config_yaml);
      require(replay_yaml["fire_thresh_high_speed"].as<double>() ==
                yaml["fire_thresh_high_speed"].as<double>(),
              "Replay must retain the high-speed tracking threshold");
    }
  }
}

void check_pitch_reference_switches()
{
  Config config;
  auto_aim::Planner planner(config.path);
  const auto t = std::chrono::steady_clock::time_point{} + 1s;
  auto_aim::Target target(3.0, 3.0, 0.2, -0.1);
  target.jumped = true;
  target.predict(t);
  bool saw_switch = false;
  bool saw_tagged_switch = false;
  bool saw_valid_rate = false;
  double peak_rate = 0.0;
  for (int sample = 0; sample < 16; ++sample) {
    const auto now = t + sample * 40ms;
    auto_aim::PlanningTrace trace;
    const auto plan = planner.plan_at(target, now, 23, state_at(now, M_PI / 2, -0.03), &trace);
    require(trace.reference_available, "Spinning target must produce a reference");
    require(trace.reference_tags[0].armor_id == plan.aim_debug.armor_id,
            "Trace identity must describe the armor used for the reference");
    for (int k = 0; k < auto_aim::HORIZON; ++k) {
      const auto & tag = trace.reference_tags[k];
      saw_valid_rate = saw_valid_rate || tag.rate_valid;
      require(!tag.rate_valid || tag.armor_id >= 0, "A valid rate requires a known armor");
      if (!tag.rate_valid)
        require(trace.reference(3, k) == 0, "Unavailable candidates must break rate segments");
      if (k > 0 && tag.armor_id >= 0 && trace.reference_tags[k - 1].armor_id >= 0)
        saw_tagged_switch =
          saw_tagged_switch || tag.armor_id != trace.reference_tags[k - 1].armor_id;
      peak_rate = std::max(peak_rate, std::abs(trace.reference(3, k)));
      if (k > 0)
        saw_switch =
          saw_switch || std::abs(trace.reference(2, k) - trace.reference(2, k - 1)) > 0.015;
      const int left = std::max(0, k - 1), right = std::min(auto_aim::HORIZON - 1, k + 1);
      const double yaw_rate =
        (trace.reference(0, right) - trace.reference(0, left)) / ((right - left) * auto_aim::DT);
      require(std::abs(trace.reference(1, k) - yaw_rate) < 1e-12,
              "Pitch continuity must preserve the existing yaw reference");
    }
  }
  require(saw_switch, "Regression must exercise different-height armor switches");
  require(saw_tagged_switch && saw_valid_rate,
          "Production reference must retain armor identities and usable continuous samples");
  require(peak_rate < 0.5, "Armor switches must not become pitch reference velocity spikes");
}

void check_feedback()
{
  io::Gimbal gimbal("unused", true);
  const auto t = std::chrono::steady_clock::now();
  gimbal.set_external_feedback(Eigen::Quaterniond(rotation(0.1, -0.05)), t);
  require(!gimbal.feedback().valid, "pose-only first sample has no rate");
  gimbal.set_external_feedback(Eigen::Quaterniond(rotation(0.11, -0.055)), t + 10ms);
  const auto sample = gimbal.feedback();
  require(sample.valid && !sample.rates_measured, "estimated rate provenance");
  require(std::abs(sample.state.yaw_vel - 1) < 1e-5 &&
            std::abs(sample.state.pitch_vel + 0.5) < 1e-5,
          "external velocity");
  require(!sample.fresh_at(t + 9ms, 20ms) && !sample.fresh_at(t + 31ms, 20ms),
          "future/stale feedback");
  require(gimbal.feedback_timestamp() == t + 10ms, "external feedback age must not refresh itself");
  std::atomic<bool> done{false};
  std::thread writer([&]() {
    for (int i = 1; i <= 1000; ++i)
      gimbal.set_external_feedback(Eigen::Quaterniond(rotation(0.11 + i * 0.0001, -0.055)),
                                   t + 10ms + i * 1ms);
    done = true;
  });
  bool coherent = true;
  do {
    const auto snapshot = gimbal.feedback();
    const auto angles = tools::eulers(snapshot.q, 2, 0, 1);
    coherent = coherent && std::abs(angles[0] - snapshot.state.yaw) < 1e-6 &&
               std::abs(angles[1] - snapshot.state.pitch) < 1e-6 &&
               snapshot.received_at == t + 10ms + (snapshot.sequence - 2) * 1ms;
  } while (!done);
  writer.join();
  require(coherent, "atomic pose/state/timestamp/sequence snapshot");
  Eigen::Quaterniond invalid = Eigen::Quaterniond::Identity();
  invalid.w() = std::numeric_limits<double>::quiet_NaN();
  gimbal.set_external_feedback(invalid, t);
  require(!gimbal.feedback().valid, "invalid orientation");
  tools::AngleRateEstimator estimator;
  require(!estimator.update({M_PI - 0.01, 0}, t), "first derivative unavailable");
  const auto rates = estimator.update({-M_PI + 0.01, 0}, t + 10ms);
  require(rates && std::abs((*rates)[0] - 2) < 1e-8, "rate unwrap");
  require(!estimator.update({0, 0}, t + 10ms), "duplicate timestamp");
  require(!estimator.update({0, 0}, t + 1s), "discontinuous replay");
}
void check_gimbal_frames()
{
  for (auto frame : {tools::GimbalFrame::zxy_neg_y, tools::GimbalFrame::zyx_neg_x}) {
    const double yaw = 0.35;
    const double pitch = 0.18;
    const double roll = -0.12;
    const Eigen::Matrix3d R = tools::gimbal_rotation(yaw, pitch, roll, frame);
    const Eigen::Vector3d e = tools::gimbal_eulers(R, frame);
    require(std::abs(tools::limit_rad(e[0] - yaw)) < 1e-10 && std::abs(e[1] - pitch) < 1e-10 &&
              std::abs(e[2] - roll) < 1e-10,
            "gimbal_eulers / gimbal_rotation round-trip");

    const Eigen::Vector3d dir = tools::gimbal_yp_to_direction(yaw, pitch, frame);
    const Eigen::Vector2d yp = tools::direction_to_gimbal_yp(dir, frame);
    require(std::abs(tools::limit_rad(yp[0] - yaw)) < 1e-10 && std::abs(yp[1] - pitch) < 1e-10,
            "direction_to_gimbal_yp / gimbal_yp_to_direction round-trip");
  }

  // Verify zyx_neg_x axis signs: -X forward, +Y right (-Y left), +Z up, pitch up > 0.
  const auto fwd = tools::direction_to_gimbal_yp({-1.0, 0.0, 0.0}, tools::GimbalFrame::zyx_neg_x);
  require(std::abs(fwd[0]) < 1e-10 && std::abs(fwd[1]) < 1e-10, "zyx_neg_x -X is zero yaw/pitch");
  const auto left = tools::direction_to_gimbal_yp({0.0, -1.0, 0.0}, tools::GimbalFrame::zyx_neg_x);
  require(std::abs(left[0] - M_PI / 2) < 1e-10 && std::abs(left[1]) < 1e-10,
          "zyx_neg_x -Y is +pi/2 yaw (left)");
  const auto up = tools::direction_to_gimbal_yp({-std::cos(0.2), 0.0, std::sin(0.2)},
                                                tools::GimbalFrame::zyx_neg_x);
  require(std::abs(up[0]) < 1e-10 && std::abs(up[1] - 0.2) < 1e-10,
          "zyx_neg_x +Z elevation gives positive pitch");

  // Planner integration with gimbal_frame: zyx_neg_x
  const auto make_zyx_planner = [](double pitch_offset_deg, const std::string & frame_name) {
    Config cfg;
    std::ofstream out(cfg.path, std::ios::trunc);
    out << "gimbal_frame: " << frame_name << "\n"
        << "yaw_offset: 0\npitch_offset: " << pitch_offset_deg << "\n"
        << "fire_thresh: 0.01\ndecision_speed: 8\nlaunch_delay_time: 0.01\n"
        << "comming_angle: 55\nleaving_angle: 20\nfirst_tolerance: 1\n"
        << "second_tolerance: 0.5\njudge_distance: 5\nauto_fire: true\n"
        << "max_yaw_acc: 150\nmax_pitch_acc: 100\nQ_yaw: [9e9, 0]\n"
        << "Q_pitch: [9e9, 0]\nR_yaw: [1]\nR_pitch: [1]\n";
    out.flush();
    return std::make_unique<auto_aim::Planner>(cfg.path);
  };
  auto planner_zero = make_zyx_planner(0.0, "zyx_neg_x");
  auto planner_up = make_zyx_planner(2.0, "zyx_neg_x");
  const auto t = std::chrono::steady_clock::now();

  // Place a static target at yaw = +0.15 rad (left of -X) and distance = 3.0 m.
  const double target_yaw = 0.15;
  const double dist = 3.0;
  auto_aim::Armor armor(0, 1.0F, cv::Rect(0, 0, 20, 10), {{0, 0}, {20, 0}, {20, 10}, {0, 10}});
  armor.xyz_in_world = {-dist * std::cos(target_yaw), -dist * std::sin(target_yaw), 0.0};
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  armor.ypr_in_world = {std::atan2(armor.xyz_in_world.y(), armor.xyz_in_world.x()), 0.0, 0.0};
  auto_aim::Target target(armor, t, 0.25, 4, Eigen::VectorXd::Ones(11));

  auto_aim::PlanningState state;
  state.yaw = 0.05;
  state.pitch = 0.02;
  state.R_gimbal2world =
    tools::gimbal_rotation(state.yaw, state.pitch, 0.03, tools::GimbalFrame::zyx_neg_x);
  state.timestamp = t;
  state.valid = true;
  state.rates_measured = true;

  const auto plan_zero = planner_zero->plan_at(target, t, 23.0, state);
  check_solver(plan_zero, "zyx_neg_x solve");
  tools::Trajectory ballistic(23.0, dist, 0.0);
  require(std::abs(tools::limit_rad(plan_zero.absolute_target_yaw - target_yaw)) < 1e-4,
          "zyx_neg_x target yaw matches -X forward / +Z CCW");
  require(plan_zero.absolute_target_pitch > 0.0 &&
            std::abs(plan_zero.absolute_target_pitch - ballistic.pitch) < 1e-4,
          "zyx_neg_x gravity compensation produces positive pitch");

  const auto plan_up = planner_up->plan_at(target, t, 23.0, state);
  check_solver(plan_up, "zyx_neg_x pitch_offset solve");
  require(plan_up.absolute_target_pitch - plan_zero.absolute_target_pitch > 0.02,
          "zyx_neg_x positive pitch_offset aims higher (increases pitch)");

  // Invalid gimbal_frame must fail config parsing.
  bool rejected = false;
  try {
    auto bad_planner = make_zyx_planner(0.0, "invalid_axis");
    (void)bad_planner;
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  require(rejected, "invalid gimbal_frame must be rejected");
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    check_tiny_costs();
    check_acceleration_scaling();
    check_pitch_reference_switches();
    check_feedback();
    check_gimbal_frames();
    check_fire_tolerances();
    check_directional_windows();
    check_directional_config();
    check_tracking_threshold_switches();
    Config config(argc > 1 ? std::stoi(argv[1]) : 0, true, argc > 2 ? std::stod(argv[2]) : 0.0);
    auto_aim::Planner planner(config.path);
    const auto t = std::chrono::steady_clock::now();
    auto target = target_at(t, 0.12);
    auto_aim::PlanningTrace trace;
    const auto traced = planner.plan_at(target, t, 23, state_at(t), &trace);
    check_solver(traced, "traced solve");
    require(traced.status == auto_aim::PlanStatus::ok && traced.aim_debug.candidate_available &&
              traced.aim_debug.selection_valid && traced.aim_debug.ballistic_converged &&
              traced.aim_visible_at(t + 2ms),
            "completed aim snapshot");
    require(trace.reference_available && trace.reference.allFinite() && trace.target_available &&
              trace.yaw_config.max_iterations == (argc > 1 ? std::stoi(argv[1]) : 300) &&
              trace.received_state.timestamp == t,
            "complete optional trace");
    auto_aim::MpcAxis replay(trace.yaw_config);
    const auto replayed =
      replay.solve({0, traced.initial_state.yaw_vel}, trace.reference.topRows<2>());
    require(replayed.status == traced.yaw_mpc.status &&
              replayed.iterations == traced.yaw_mpc.iterations &&
              replayed.primal_residual == traced.yaw_mpc.primal_residual,
            "planner and replay share exact solve path");
    for (double velocity : {-0.4, 0.0, 0.4}) {
      const auto measured = state_at(t, 0.07, -0.02, velocity, 0.15, 0.2);
      const auto plan = planner.plan_at(target, t + 5ms, 23, measured);
      check_solver(plan, "measured initial state");
      require(std::abs(plan.initial_state.yaw - (0.07 + velocity * 0.005)) < 1e-10 &&
                plan.initial_state.yaw_vel == velocity &&
                std::abs(plan.initial_state.pitch - (-0.02 + 0.15 * 0.005)) < 1e-10 &&
                plan.initial_state.pitch_vel == 0.15,
              "measured x0 and age propagation");
      require(std::abs(plan.absolute_yaw - plan.initial_state.yaw - velocity * 0.01) < 1e-9,
              "first Euler step must start from feedback, not reference");
      require(std::abs(plan.absolute_pitch - plan.initial_state.pitch - 0.15 * 0.01) < 1e-9,
              "pitch starts from measured angle and rate");
      require(plan.valid_at == plan.planned_at + 10ms, "command time");
      require(std::abs(tools::limit_rad(plan.absolute_target_yaw - 0.12)) < 1e-6,
              "absolute reference with nonzero pitch and roll");
      const auto a = plan.relative_to(0.08, -0.01);
      const auto b = plan.relative_to(0.09, -0.02);
      require(std::abs(tools::limit_rad(0.08 + a.yaw - 0.09 - b.yaw)) < 1e-7 &&
                std::abs(-0.01 + a.pitch + 0.02 - b.pitch) < 1e-7,
              "repeated sends preserve absolute target");
    }
    for (double angle : {-3.0, -1.5, -0.5, 0.5, 1.5, 3.0}) {
      const auto p = planner.plan_at(target_at(t, angle), t, 23, state_at(t));
      check_solver(p, "large step");
      require(p.yaw_acc * angle > 0, "first acceleration follows target");
      require(std::abs(p.absolute_yaw) < 1e-9, "must not issue the 300ms prediction");
    }
    const auto wrapped =
      planner.plan_at(target_at(t, -M_PI + 0.01), t, 23, state_at(t, M_PI - 0.01));
    check_solver(wrapped, "pi boundary");
    require(std::abs(wrapped.target_yaw - 0.02) < 1e-6, "shortest yaw branch");
    const auto multi_turn =
      planner.plan_at(target_at(t, -M_PI + 0.01), t, 23, state_at(t, M_PI - 0.01 + 20 * M_PI));
    check_solver(multi_turn, "multi-turn feedback");
    require(std::abs(multi_turn.target_yaw - wrapped.target_yaw) < 1e-6,
            "equivalent multi-turn yaw coordinate");
    for (double velocity : {-2.0, 2.0}) {
      const auto braking = planner.plan_at(target, t, 23, state_at(t, 0.12, -0.02, velocity));
      check_solver(braking, "braking");
      require(braking.yaw_acc * velocity < 0, "brake measured motion at a static target");
    }
    auto invalid = state_at(t);
    invalid.yaw_vel = std::numeric_limits<double>::infinity();
    require(planner.plan_at(target, t, 23, invalid).status == auto_aim::PlanStatus::state_nonfinite,
            "nonfinite rate reason");
    invalid = state_at(t);
    invalid.valid = false;
    require(planner.plan_at(target, t, 23, invalid).status ==
              auto_aim::PlanStatus::feedback_invalid,
            "missing feedback reason");
    require(planner.plan_at(target, t - 1ms, 23, state_at(t)).status ==
              auto_aim::PlanStatus::feedback_future,
            "future sample reason");
    require(planner.plan_at(target, t + 21ms, 23, state_at(t)).status ==
              auto_aim::PlanStatus::feedback_stale,
            "stale sample reason");
    const auto absent = planner.plan_at(std::nullopt, t, 23, state_at(t), &trace);
    require(absent.status == auto_aim::PlanStatus::no_target && !absent.yaw_mpc.attempted &&
              !absent.pitch_mpc.attempted && !trace.reference_available,
            "upstream failure resets trace");
    invalid = state_at(t);
    invalid.timestamp = {};
    require(planner.plan_at(target, t, 23, invalid).status ==
              auto_aim::PlanStatus::timestamp_missing,
            "missing timestamp reason");
    invalid = state_at(t);
    invalid.R_gimbal2world = rotation(0.2, 0);
    require(planner.plan_at(target, t, 23, invalid).status ==
              auto_aim::PlanStatus::state_frame_mismatch,
            "coordinate mismatch reason");
    invalid.R_gimbal2world.setZero();
    require(planner.plan_at(target, t, 23, invalid).status ==
              auto_aim::PlanStatus::rotation_invalid,
            "invalid rotation reason");

    tools::Trajectory ballistic(23, 3, 0);
    const auto aligned = state_at(t, 0.12, -ballistic.pitch);
    // A prior successful diagnostic solve must not affect the first-fire check.
    planner.plan_at(std::nullopt, t, 23, aligned);
    require(!planner.plan_at(target, t, 23, aligned).fire, "first plan cannot fire");
    auto next = aligned;
    next.timestamp = t + 2ms;
    const auto fire = planner.plan_at(target, t + 2ms, 23, next);
    check_solver(fire, "aligned target");
    require(fire.fire, "aligned measured feedback can fire");
    next.timestamp = t + 4ms;
    next.rates_measured = false;
    require(!planner.plan_at(target, t + 4ms, 23, next).fire,
            "estimated rates cannot authorize fire");
    require(!fire.relative_to(0.5, aligned.pitch).fire, "send-time actual position gate");
    Config disabled(200, false);
    auto_aim::Planner disabled_planner(disabled.path);
    disabled_planner.plan_at(target, t, 23, aligned);
    next = aligned;
    next.timestamp = t + 2ms;
    require(!disabled_planner.plan_at(target, t + 2ms, 23, next).fire, "auto_fire false");

    Config limited(1);
    auto_aim::Planner limited_planner(limited.path);
    const auto failed = limited_planner.plan_at(target, t, 23, state_at(t));
    require(!failed.control && !failed.fire, "iteration exhaustion must reject command");
    require(failed.status == auto_aim::PlanStatus::mpc_failed &&
              failed.yaw_mpc.status == auto_aim::MpcStatus::iteration_limit &&
              failed.yaw_mpc.attempted && failed.pitch_mpc.attempted &&
              !failed.aim_debug.display_valid && failed.aim_debug.candidate_available,
            "iteration exhaustion retains candidate and both axis diagnostics");

    std::vector<double> elapsed;
    int moving_valid = 0;
    double moving_max_ms = 0.0;
    for (int i = 0; i < 80; ++i) {
      auto moving = target_at(t, 0.12, 0.1);
      moving.set_initial_omega(i % 2 == 0 ? 6.0 : -6.0);
      moving.jumped = true;
      moving.predict(t + i * 2ms);
      const auto begin = std::chrono::steady_clock::now();
      const auto plan = planner.plan_at(moving, t + i * 2ms, 23,
                                        state_at(t + i * 2ms, 0.1, -0.06, (i % 3 - 1) * 0.5));
      check_solver(plan, "moving target/armor switches");
      moving_valid += plan.control;
      moving_max_ms =
        std::max(moving_max_ms,
                 std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
                   .count());
    }
    for (int i = 0; i < 120; ++i) {
      const auto begin = std::chrono::steady_clock::now();
      const auto plan = planner.plan_at(target, t, 23, state_at(t, 0.1, -0.02));
      check_solver(plan, "timing sample");
      elapsed.push_back(
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin)
          .count());
    }
    std::sort(elapsed.begin(), elapsed.end());
    std::cout << "PASS planner feedback; timing p50=" << elapsed[60] << "ms p95=" << elapsed[114]
              << "ms max=" << elapsed.back() << "ms; moving valid=" << moving_valid
              << "/80 max=" << moving_max_ms << "ms\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "FAIL: " << error.what() << "\n";
    return 1;
  }
}
