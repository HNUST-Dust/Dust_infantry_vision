#ifndef TOOLS__MATH__GIMBAL_FRAME_HPP
#define TOOLS__MATH__GIMBAL_FRAME_HPP

#include <Eigen/Geometry>
#include <cmath>
#include <string>

#include "tools/math/math_tools.hpp"
#include "tools/runtime/yaml_config.hpp"

namespace tools
{

enum class GimbalFrame
{
  // -Y forward, +X left, +Z up; intrinsic Z(yaw)-X(pitch)-Y(roll); pitch up is negative.
  zxy_neg_y,
  // -X forward, +Y right, +Z up; intrinsic Z(yaw)-Y(pitch)-X(roll); pitch up is positive.
  zyx_neg_x
};

inline const char * to_string(GimbalFrame frame)
{
  switch (frame) {
  case GimbalFrame::zxy_neg_y:
    return "zxy_neg_y";
  case GimbalFrame::zyx_neg_x:
    return "zyx_neg_x";
  }
  return "zxy_neg_y";
}

inline GimbalFrame parse_gimbal_frame(const YamlConfig & yaml)
{
  const auto value = yaml.get<std::string>("gimbal_frame", "zxy_neg_y");
  if (value == "zxy_neg_y")
    return GimbalFrame::zxy_neg_y;
  if (value == "zyx_neg_x")
    return GimbalFrame::zyx_neg_x;
  yaml.fail("gimbal_frame", "must be zxy_neg_y or zyx_neg_x");
}

inline Eigen::Vector3d gimbal_eulers(const Eigen::Quaterniond & q, GimbalFrame frame)
{
  if (frame == GimbalFrame::zyx_neg_x)
    return eulers(q, 2, 1, 0);
  return eulers(q, 2, 0, 1);
}

inline Eigen::Vector3d gimbal_eulers(const Eigen::Matrix3d & R, GimbalFrame frame)
{
  if (frame == GimbalFrame::zyx_neg_x)
    return eulers(R, 2, 1, 0);
  return eulers(R, 2, 0, 1);
}

inline Eigen::Matrix3d gimbal_rotation(double yaw, double pitch, double roll, GimbalFrame frame)
{
  if (frame == GimbalFrame::zyx_neg_x) {
    return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
  }
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitY()))
    .toRotationMatrix();
}

inline double gimbal_pitch_offset_sign(GimbalFrame frame)
{
  // pitch_offset > 0 always means aim upward.
  // In zxy_neg_y, pitching upward decreases pitch (-1).
  // In zyx_neg_x, pitching upward increases pitch (+1).
  return frame == GimbalFrame::zyx_neg_x ? 1.0 : -1.0;
}

inline Eigen::Vector2d direction_to_gimbal_yp(const Eigen::Vector3d & dir, GimbalFrame frame)
{
  const double horiz = std::hypot(dir.x(), dir.y());
  if (frame == GimbalFrame::zyx_neg_x) {
    // dir = Rz(yaw) * Ry(pitch) * (-1, 0, 0) = (-cos(y)cos(p), -sin(y)cos(p), +sin(p))
    return {std::atan2(-dir.y(), -dir.x()), std::atan2(dir.z(), horiz)};
  }
  // dir = Rz(yaw) * Rx(pitch) * (0, -1, 0) = (+sin(y)cos(p), -cos(y)cos(p), -sin(p))
  return {std::atan2(dir.x(), -dir.y()), std::atan2(-dir.z(), horiz)};
}

inline Eigen::Vector3d gimbal_yp_to_direction(double yaw, double pitch, GimbalFrame frame)
{
  if (frame == GimbalFrame::zyx_neg_x) {
    return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
           Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) * Eigen::Vector3d(-1.0, 0.0, 0.0);
  }
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX()) * Eigen::Vector3d(0.0, -1.0, 0.0);
}

inline Eigen::Matrix3d gimbal_to_ideal_camera(GimbalFrame frame)
{
  // Ideal OpenCV camera frame: +X right, +Y down, +Z forward.
  if (frame == GimbalFrame::zyx_neg_x) {
    // Gimbal: -X forward, +Y right, +Z up
    return Eigen::Matrix3d{{0.0, 1.0, 0.0}, {0.0, 0.0, -1.0}, {-1.0, 0.0, 0.0}};
  }
  // Gimbal: -Y forward, +X left, +Z up
  return Eigen::Matrix3d{{-1.0, 0.0, 0.0}, {0.0, 0.0, -1.0}, {0.0, -1.0, 0.0}};
}

}  // namespace tools

#endif  // TOOLS__MATH__GIMBAL_FRAME_HPP
