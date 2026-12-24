#include "target.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

#include "tasks/auto_aim/geometry/solver.hpp"
#include "tools/diagnostics/logger.hpp"
#include "tools/math/math_tools.hpp"

namespace auto_aim
{
Target::Target(const Armor & armor, std::chrono::steady_clock::time_point t, double radius,
               int armor_num, Eigen::VectorXd P0_dig)
    : name(armor.name), armor_type(armor.type), jumped(false), last_id(0), update_count_(0),
      armor_num_(armor_num), t_(t), is_switch_(false), is_converged_(false), switch_count_(0),
      fixed_r_(radius)
{
  auto r = radius;
  priority = armor.priority;
  const Eigen::VectorXd & xyz = armor.xyz_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;

  // 旋转中心的坐标
  auto center_x = xyz[0] + r * std::cos(ypr[0]);
  auto center_y = xyz[1] + r * std::sin(ypr[0]);
  auto center_z = xyz[2];
  distance = std::sqrt(tools::square(xyz[0]) + tools::square(xyz[1]));
  // x vx y vy z vz a w r l h
  // a: angle
  // w: angular velocity
  // l: r2 - r1
  // h: z2 - z1
  Eigen::VectorXd x0{{center_x, 0, center_y, 0, center_z, 0, ypr[0], 0, r, 0, 0}};  //初始化预测量
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

Target::Target(double x, double vyaw, double radius, double h) : armor_num_(4), fixed_r_(radius)
{
  Eigen::VectorXd x0{{x, 0, 0, 0, 0, 0, 0, vyaw, radius, 0, h}};
  Eigen::VectorXd P0_dig{{0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}};
  Eigen::MatrixXd P0 = P0_dig.asDiagonal();

  // 防止夹角求和出现异常值
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a + b;
    c[6] = tools::limit_rad(c[6]);
    return c;
  };

  ekf_ = tools::ExtendedKalmanFilter(x0, P0, x_add);  //初始化滤波器（预测量、预测量协方差）
}

void Target::predict(std::chrono::steady_clock::time_point t)
{
  auto dt = tools::delta_time(t, t_);
  predict(dt);
  t_ = t;
}

void Target::predict(double dt)
{
  constexpr double vz_decay_tau_s = 0.2;
  const double vz_decay =
    (armor_num_ == 4) ? std::exp(-std::max(0.0, dt) / vz_decay_tau_s) : 1.0;

  // 状态转移矩阵
  // clang-format off
  Eigen::MatrixXd F{
    {1, dt,  0,  0,  0,       0,  0,  0,  0,  0,  0},
    {0,  1,  0,  0,  0,       0,  0,  0,  0,  0,  0},
    {0,  0,  1, dt,  0,       0,  0,  0,  0,  0,  0},
    {0,  0,  0,  1,  0,       0,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  1,      dt,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  0, vz_decay,  0,  0,  0,  0,  0},
    {0,  0,  0,  0,  0,       0,  1, dt,  0,  0,  0},
    {0,  0,  0,  0,  0,       0,  0,  1,  0,  0,  0},
    {0,  0,  0,  0,  0,       0,  0,  0,  1,  0,  0},
    {0,  0,  0,  0,  0,       0,  0,  0,  0,  1,  0},
    {0,  0,  0,  0,  0,       0,  0,  0,  0,  0,  1}
  };
  // clang-format on

  // Piecewise White Noise Model
  // https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python/blob/master/07-Kalman-Filter-Math.ipynb
  double v1, v2;
  if (name == ArmorName::outpost) {
    v1 = 5;  // 前哨站加速度方差
    v2 = 10;  // 前哨站角加速度方差（先提到和普通车一致，排除过程噪声因素）
  } else {
    v1 = 10;   // 加速度方差
    v2 = 100;  // 角加速度方差
  }
  // 4装甲板地面目标垂向加速度方差远小于水平方向，避免切板高度差泄漏进 vz
  const double vz_var = (armor_num_ == 4) ? 0.1 : v1;
  auto a = dt * dt * dt * dt / 4;
  auto b = dt * dt * dt / 2;
  auto c = dt * dt;
  // 预测过程噪声偏差的方差
  // clang-format off
  Eigen::MatrixXd Q{
    {a * v1, b * v1,      0,      0,          0,          0,      0,      0, 0, 0, 0},
    {b * v1, c * v1,      0,      0,          0,          0,      0,      0, 0, 0, 0},
    {     0,      0, a * v1, b * v1,          0,          0,      0,      0, 0, 0, 0},
    {     0,      0, b * v1, c * v1,          0,          0,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0, a * vz_var, b * vz_var,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0, b * vz_var, c * vz_var,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0,          0,          0, a * v2, b * v2, 0, 0, 0},
    {     0,      0,      0,      0,          0,          0, b * v2, c * v2, 0, 0, 0},
    {     0,      0,      0,      0,          0,          0,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0,          0,          0,      0,      0, 0, 0, 0},
    {     0,      0,      0,      0,          0,          0,      0,      0, 0, 0, 0}
  };
  // clang-format on

  // 4装甲板目标：为 r, l, h 添加过程噪声，防止协方差崩塌
  // 前哨站旋转半径固定，不添加过程噪声
  if (armor_num_ == 4) {
    double v3 = 0.1;
    Q(8, 8) = v3 * c;
    Q(9, 9) = v3 * c;
    Q(10, 10) = v3 * c;
  } else if (armor_num_ == 3 && this->name == ArmorName::outpost) {
    // 前哨站：r 固定，h 已改用固定高度差不参与观测，不需要过程噪声
    // 空：不给 x[8](r), x[9](l), x[10](h) 加噪声

    // 前哨站旋转中心高度固定，不估计 z 方向速度
    // ID 切换时高度变化不应激励 vz，否则 predict 会产生虚假 pitch 速度
    for (int i = 4; i <= 5; i++) {
      for (int j = 4; j <= 5; j++) {
        Q(i, j) = 0;
      }
    }
  }

  // 防止夹角求和出现异常值
  auto f = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    Eigen::VectorXd x_prior = F * x;
    x_prior[6] = tools::limit_rad(x_prior[6]);
    return x_prior;
  };

  // 前哨站转速特判
  if (this->convergened() && this->name == ArmorName::outpost && std::abs(this->ekf_.x[7]) > 2)
    this->ekf_.x[7] = this->ekf_.x[7] > 0 ? 2.51 : -2.51;

  ekf_.predict(F, Q, f);
}

void Target::update(const Armor & armor, int matched_id, const Solver * solver,
                    double image_point_sigma_px, double pnp_point_sigma_px,
                    double pnp_angle_prior_rad)
{
  // 装甲板匹配
  int id = matched_id;
  auto min_total_error = 1e10;
  if (matched_id < 0 || matched_id >= armor_num_) {
    const std::vector<Eigen::Vector4d> & xyza_list = armor_xyza_list();

    if (this->name == ArmorName::outpost && armor_num_ == 3) {
      tools::logger()->debug("[Target] xyza z: {:.3f} {:.3f} {:.3f}", xyza_list[0][2],
                             xyza_list[1][2], xyza_list[2][2]);
    }

    std::vector<std::pair<Eigen::Vector4d, int>> xyza_i_list;
    for (int i = 0; i < armor_num_; i++) {
      xyza_i_list.push_back({xyza_list[i], i});
    }

    std::sort(
      xyza_i_list.begin(), xyza_i_list.end(),
      [](const std::pair<Eigen::Vector4d, int> & a, const std::pair<Eigen::Vector4d, int> & b) {
        Eigen::Vector3d ypd1 = tools::xyz2ypd(a.first.head(3));
        Eigen::Vector3d ypd2 = tools::xyz2ypd(b.first.head(3));
        return ypd1[2] < ypd2[2];
      });

    // 前哨站3装甲板：利用高度差辅助判断 id
    // id=0: 最低, id=1: 中等, id=2: 最高
    // 高度差固定为 102mm（相邻装甲板）
    constexpr double SENTRY_HEIGHT_DIFF = 0.102;
    bool is_sentry_outpost = (this->name == ArmorName::outpost && armor_num_ == 3);

    // 取前3个distance最小的装甲板
    const int match_count = std::min(3, armor_num_);
    for (int i = 0; i < match_count; i++) {
      const auto & xyza = xyza_i_list[i].first;
      Eigen::Vector3d ypd = tools::xyz2ypd(xyza.head(3));

      // 角度误差（法向 yaw + 位置 yaw）
      auto angle_error = std::abs(tools::limit_rad(armor.ypr_in_world[0] - xyza[3])) +
                         std::abs(tools::limit_rad(armor.ypd_in_world[0] - ypd[0]));

      double total_error;
      if (is_sentry_outpost) {
        // 前哨站：法向 yaw + 高度差联合匹配
        // 法向 yaw 提供帧间稳定性，高度差通过 id_offset_ 校正系统性偏移
        double norm_yaw_error = std::abs(tools::limit_rad(armor.ypr_in_world[0] - xyza[3]));
        int predicted_id = xyza_i_list[i].second;
        double h_off = (predicted_id == 0)   ? -SENTRY_HEIGHT_DIFF
                       : (predicted_id == 1) ? SENTRY_HEIGHT_DIFF
                                             : 0.0;
        double predicted_z = ekf_.x[4] + h_off;
        double height_error = std::abs(armor.xyz_in_world[2] - predicted_z);
        total_error = norm_yaw_error + 5.0 * height_error;
        tools::logger()->debug(
          "[Match] i={} pred_id={} total_err={:.4f} norm_yaw_err={:.4f} height_err={:.4f} "
          "obs_z={:.3f} pred_z={:.3f} head_yaw={:.3f} pred_angle={:.3f}",
          i, predicted_id, total_error, norm_yaw_error, height_error, armor.xyz_in_world[2],
          predicted_z, armor.ypr_in_world[0], xyza[3]);
      } else {
        total_error = angle_error;
      }

      if (total_error < min_total_error) {
        id = xyza_i_list[i].second;
        min_total_error = total_error;
      }
    }
  }

  if (this->name == ArmorName::outpost && armor_num_ == 3 && matched_id < 0) {
    tools::logger()->debug("[Match] selected id: {}, min_err={:.4f}, ekf_angle={:.3f}, "
                           "obs_ypd0={:.3f}, obs_head_yaw={:.3f}",
                           id, min_total_error, ekf_.x[6], armor.ypd_in_world[0],
                           armor.ypr_in_world[0]);
  }

  if (id != 0)
    jumped = true;

  if (id != last_id) {
    is_switch_ = true;
  } else {
    is_switch_ = false;
  }

  if (is_switch_)
    switch_count_++;

  last_id = id;
  virtual_update_count_ = 0;
  // tools::logger()->debug(
  //   "[Target] tracking id: {}, name: {}, dist: {:.3f}", id, ARMOR_NAMES[this->name], distance);
  update_count_++;

  const bool image_updated = solver && image_point_sigma_px > 0 &&
                             update_image_points(armor, id, *solver, image_point_sigma_px);
  if (!image_updated)
    update_ypda(armor, id, solver, pnp_point_sigma_px, pnp_angle_prior_rad);
  if (image_updated)
    apply_state_limits(id);

  // 前哨站 ID 映射校正：累积每类 ID 的 obs_z，检测高度排列是否正确
  if (this->name == ArmorName::outpost && armor_num_ == 3) {
    const double alpha = 0.05;
    avg_z_[id] = (1 - alpha) * avg_z_[id] + alpha * armor.xyz_in_world[2];
    z_count_[id]++;

    if (z_count_[0] >= 10 && z_count_[1] >= 10 && z_count_[2] >= 10) {
      // 按 avg_z 从小到大排列对应的 ID
      int order[3] = {0, 1, 2};
      if (avg_z_[order[0]] > avg_z_[order[1]])
        std::swap(order[0], order[1]);
      if (avg_z_[order[1]] > avg_z_[order[2]])
        std::swap(order[1], order[2]);
      if (avg_z_[order[0]] > avg_z_[order[1]])
        std::swap(order[0], order[1]);

      // 置信度：最高最低高度差 > 0.12 才认为数据有效
      if (avg_z_[order[2]] - avg_z_[order[0]] > 0.12 && order[0] != 0) {
        // 校正 x[6]：把 实际最低板的当前预测角度 设为 id=0 的参考角度
        double pred_angle_of_lowest = tools::limit_rad(ekf_.x[6] + order[0] * 2.0 * CV_PI / 3.0);
        tools::logger()->debug("[Target] ID mapping corrected: lowest_matched_id={}, "
                               "x[6]: {:.3f} -> {:.3f}",
                               order[0], ekf_.x[6], pred_angle_of_lowest);
        ekf_.x[6] = pred_angle_of_lowest;
      }
      // 重置累积器，让校正后的新映射重新积累
      for (int j = 0; j < 3; j++)
        z_count_[j] = 0;
    }
  }
}

void Target::update_ypda(const Armor & armor, int id, const Solver * solver, double point_sigma_px,
                         double angle_prior_rad)
{
  //观测jacobi
  Eigen::MatrixXd H = h_jacobian(ekf_.x, id);

  // 测量噪声：优先用 solvePnP 的像素噪声一阶传播 + 位姿先验（距离/视角自适应、满秩带相关性），
  // 传播不可用时回退到内置对角阵，保持旧行为。
  Eigen::MatrixXd R;
  const std::optional<Eigen::Matrix4d> propagated =
    solver ? solver->ypda_measurement_covariance(armor, point_sigma_px, angle_prior_rad)
           : std::nullopt;
  if (propagated) {
    R = *propagated;
  } else {
    auto center_yaw = std::atan2(armor.xyz_in_world[1], armor.xyz_in_world[0]);
    auto delta_angle = tools::limit_rad(armor.ypr_in_world[0] - center_yaw);
    Eigen::VectorXd R_dig{{4e-3, 4e-3, log(std::abs(delta_angle) + 1) + 1,
                           log(std::abs(armor.ypd_in_world[2]) + 1) / 200 + 1e-2}};
    R = R_dig.asDiagonal();
  }

  // 定义非线性转换函数h: x -> z
  auto h = [&](const Eigen::VectorXd & x) -> Eigen::Vector4d {
    Eigen::VectorXd xyz = h_armor_xyz(x, id);
    Eigen::VectorXd ypd = tools::xyz2ypd(xyz);
    auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
    return {ypd[0], ypd[1], ypd[2], angle};
  };

  // 防止夹角求差出现异常值
  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) -> Eigen::VectorXd {
    Eigen::VectorXd c = a - b;
    c[0] = tools::limit_rad(c[0]);
    c[1] = tools::limit_rad(c[1]);
    c[3] = tools::limit_rad(c[3]);
    return c;
  };

  const Eigen::VectorXd & ypd = armor.ypd_in_world;
  const Eigen::VectorXd & ypr = armor.ypr_in_world;
  Eigen::VectorXd z{{ypd[0], ypd[1], ypd[2], ypr[0]}};  //获得观测量

  ekf_.update(z, H, R, h, z_subtract);

  // debug: 看角度残差是否接近π
  if (this->name == ArmorName::outpost && armor_num_ == 3) {
    tools::logger()->debug("[Target] residual_angle={:.4f} residual_yaw={:.4f} omega={:.4f} "
                           "ypr0={:.4f} pred_angle={:.4f}",
                           ekf_.data["residual_angle"], ekf_.data["residual_yaw"], ekf_.x[7],
                           armor.ypr_in_world[0],
                           tools::limit_rad(ekf_.x[6] + id * 2 * CV_PI / armor_num_));
  }

  apply_state_limits(id, &armor);
}

bool Target::update_image_points(const Armor & armor, int id, const Solver & solver,
                                 double point_sigma_px)
{
  constexpr int point_count = 4;
  constexpr int measurement_size = point_count * 2;
  constexpr double position_step_m = 1e-3;
  constexpr double angle_step_rad = 1e-3;
  if (armor.points.size() != point_count || !std::isfinite(point_sigma_px))
    return false;

  Eigen::VectorXd z(measurement_size);
  for (int i = 0; i < point_count; ++i) {
    if (!std::isfinite(armor.points[i].x) || !std::isfinite(armor.points[i].y))
      return false;
    z[2 * i] = armor.points[i].x;
    z[2 * i + 1] = armor.points[i].y;
  }

  const auto h = [&](const Eigen::VectorXd & x) {
    Eigen::VectorXd projected(measurement_size);
    const Eigen::Vector3d xyz = h_armor_xyz(x, id);
    const double yaw = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
    const auto points = solver.reproject_armor(xyz, yaw, armor_type, name);
    if (points.size() != point_count) {
      projected.setConstant(std::numeric_limits<double>::quiet_NaN());
      return projected;
    }
    for (int i = 0; i < point_count; ++i) {
      if (!std::isfinite(points[i].x) || !std::isfinite(points[i].y)) {
        projected.setConstant(std::numeric_limits<double>::quiet_NaN());
        return projected;
      }
      projected[2 * i] = points[i].x;
      projected[2 * i + 1] = points[i].y;
    }
    return projected;
  };

  const Eigen::VectorXd z_pred = h(ekf_.x);
  if (!z_pred.allFinite())
    return false;
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(measurement_size, ekf_.x.size());
  constexpr std::array<int, 7> observed_state_indices = {0, 2, 4, 6, 8, 9, 10};
  for (const int state_index : observed_state_indices) {
    const double step = state_index == 6 ? angle_step_rad : position_step_m;
    Eigen::VectorXd x_plus = ekf_.x;
    Eigen::VectorXd x_minus = ekf_.x;
    x_plus[state_index] += step;
    x_minus[state_index] -= step;
    if (state_index == 6) {
      x_plus[state_index] = tools::limit_rad(x_plus[state_index]);
      x_minus[state_index] = tools::limit_rad(x_minus[state_index]);
    }
    const Eigen::VectorXd z_plus = h(x_plus);
    const Eigen::VectorXd z_minus = h(x_minus);
    if (!z_plus.allFinite() || !z_minus.allFinite())
      return false;
    H.col(state_index) = (z_plus - z_minus) / (2.0 * step);
  }

  const Eigen::MatrixXd R =
    Eigen::MatrixXd::Identity(measurement_size, measurement_size) * tools::square(point_sigma_px);
  ekf_.update(z, H, R, h);
  return ekf_.x.allFinite() && ekf_.P.allFinite();
}

void Target::apply_state_limits(int id, const Armor * armor)
{
  if (armor) {
    distance =
      std::sqrt(tools::square(armor->xyz_in_world[0]) + tools::square(armor->xyz_in_world[1]));
  } else {
    const Eigen::Vector3d armor_xyz = h_armor_xyz(ekf_.x, id);
    distance = std::sqrt(tools::square(armor_xyz[0]) + tools::square(armor_xyz[1]));
  }

  // 仅4装甲板目标：将 r、r+l、vz、h 约束在物理范围内
  if (armor_num_ == 4) {
    constexpr double r_min = 0.05;     // 最小 5cm
    constexpr double r_max = 0.50;     // 最大 50cm
    constexpr double vz_limit = 0.5;   // 地面目标最大垂向速度 0.5 m/s
    constexpr double h_limit = 0.15;   // 高低装甲板最大高度差 ±15cm
    ekf_.x[8] = std::clamp(ekf_.x[8], r_min, r_max);
    // 确保 r+l（第二半径）也在合理范围内
    double r2 = ekf_.x[8] + ekf_.x[9];
    r2 = std::clamp(r2, r_min, r_max);
    ekf_.x[9] = r2 - ekf_.x[8];
    ekf_.x[5] = std::clamp(ekf_.x[5], -vz_limit, vz_limit);
    ekf_.x[10] = std::clamp(ekf_.x[10], -h_limit, h_limit);
  }

  // 前哨站旋转中心高度固定，ID 切换不应产生 z 方向速度
  if (this->name == ArmorName::outpost && armor_num_ == 3) {
    ekf_.x[5] = 0;
    ekf_.P(5, 4) = 0;
    ekf_.P(4, 5) = 0;
  }

  // tools::logger()->debug(
  //   "[Target] r={:.4f}, l={:.4f}, P_r={:.6f}, fixed_r={:.3f}",
  //   ekf_.x[8], ekf_.x[9], ekf_.P(8, 8), fixed_r_);
}

Eigen::VectorXd Target::ekf_x() const
{
  return ekf_.x;
}

const tools::ExtendedKalmanFilter & Target::ekf() const
{
  return ekf_;
}

std::vector<Eigen::Vector4d> Target::armor_xyza_list() const
{
  std::vector<Eigen::Vector4d> _armor_xyza_list;

  for (int i = 0; i < armor_num_; i++) {
    auto angle = tools::limit_rad(ekf_.x[6] + i * 2 * CV_PI / armor_num_);
    Eigen::Vector3d xyz = h_armor_xyz(ekf_.x, i);
    _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return _armor_xyza_list;
}

TargetPredictionState Target::prediction_state() const
{
  TargetPredictionState state;
  if (ekf_.x.size() == 11)
    state.x = ekf_.x;
  state.timestamp = t_;
  state.name = name;
  state.armor_type = armor_type;
  state.armor_num = armor_num_;
  state.jumped = jumped;
  return state;
}

Target Target::from_prediction_state(const TargetPredictionState & state)
{
  if (!state.x.allFinite() || state.armor_num < 0 || state.armor_num > 4 ||
      state.name < ArmorName::one || state.name > ArmorName::not_armor ||
      state.armor_type < ArmorType::big || state.armor_type > ArmorType::small)
    throw std::invalid_argument("Invalid target prediction state");
  Target target(0.0, 0.0, state.x[8], 0.0);
  target.ekf_.x = state.x;
  target.t_ = state.timestamp;
  target.name = state.name;
  target.armor_type = state.armor_type;
  target.armor_num_ = state.armor_num;
  target.jumped = state.jumped;
  return target;
}

void Target::set_initial_omega(double w)
{
  ekf_.x[7] = w;
}

int Target::virtual_update_count() const
{
  return virtual_update_count_;
}

int Target::record_virtual_update()
{
  return ++virtual_update_count_;
}

bool Target::diverged()
{
  auto r_ok = ekf_.x[8] > 0 && ekf_.x[8] < 0.8;
  auto l_ok = ekf_.x[8] + ekf_.x[9] > 0 && ekf_.x[8] + ekf_.x[9] < 0.8;

  if (r_ok && l_ok)
    return false;

  tools::logger()->debug("[Target] r={:.3f}, l={:.3f}", ekf_.x[8], ekf_.x[9]);

  return true;
}

bool Target::convergened()
{
  if (this->name != ArmorName::outpost && update_count_ > 3 && !this->diverged()) {
    is_converged_ = true;
  }

  //前哨站特殊判断
  if (this->name == ArmorName::outpost && update_count_ > 10 && !this->diverged()) {
    is_converged_ = true;
  }

  return is_converged_;
}

// 计算出装甲板中心的坐标（考虑长短轴）
Eigen::Vector3d Target::h_armor_xyz(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto armor_x = x[0] - r * std::cos(angle);
  auto armor_y = x[2] - r * std::sin(angle);

  double armor_z;
  if (armor_num_ == 3 && this->name == ArmorName::outpost) {
    // 前哨站三装甲板：固定高度差102mm，排列 id0=最低 id1=最高 id2=中间
    constexpr double SENTRY_HEIGHT_DIFF = 0.102;  // 102mm
    double h_off = (id == 0) ? -SENTRY_HEIGHT_DIFF : (id == 1) ? SENTRY_HEIGHT_DIFF : 0.0;
    armor_z = x[4] + h_off;
  } else if (use_l_h) {
    armor_z = x[4] + x[10];
  } else {
    armor_z = x[4];
  }

  return {armor_x, armor_y, armor_z};
}

Eigen::MatrixXd Target::h_jacobian(const Eigen::VectorXd & x, int id) const
{
  auto angle = tools::limit_rad(x[6] + id * 2 * CV_PI / armor_num_);
  auto use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto dx_da = r * std::sin(angle);
  auto dy_da = -r * std::cos(angle);

  auto dx_dr = -std::cos(angle);
  auto dy_dr = -std::sin(angle);
  auto dx_dl = (use_l_h) ? -std::cos(angle) : 0.0;
  auto dy_dl = (use_l_h) ? -std::sin(angle) : 0.0;

  // armor_z = x[4]（旋转中心高度）恒成立；只有 4 装甲板目标的 id 1/3 额外叠加
  // h = x[10]（见 h_armor_xyz）。前哨站/基地的高度差是固定常数，不进状态。
  auto dz_dh = (use_l_h) ? 1.0 : 0.0;

  // clang-format off
  Eigen::MatrixXd H_armor_xyza{
    {1, 0, 0, 0, 0, 0, dx_da, 0, dx_dr, dx_dl,      0},
    {0, 0, 1, 0, 0, 0, dy_da, 0, dy_dr, dy_dl,      0},
    {0, 0, 0, 0,     1, 0,     0, 0,     0,     0, dz_dh},
    {0, 0, 0, 0, 0, 0,     1, 0,     0,     0,      0}
  };
  // clang-format on

  Eigen::VectorXd armor_xyz = h_armor_xyz(x, id);
  Eigen::MatrixXd H_armor_ypd = tools::xyz2ypd_jacobian(armor_xyz);
  // clang-format off
  Eigen::MatrixXd H_armor_ypda{
    {H_armor_ypd(0, 0), H_armor_ypd(0, 1), H_armor_ypd(0, 2), 0},
    {H_armor_ypd(1, 0), H_armor_ypd(1, 1), H_armor_ypd(1, 2), 0},
    {H_armor_ypd(2, 0), H_armor_ypd(2, 1), H_armor_ypd(2, 2), 0},
    {                0,                 0,                 0, 1}
  };
  // clang-format on

  return H_armor_ypda * H_armor_xyza;
}

bool Target::checkinit()
{
  return isinit;
}

}  // namespace auto_aim
