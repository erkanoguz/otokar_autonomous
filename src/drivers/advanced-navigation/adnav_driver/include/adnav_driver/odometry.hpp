#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <string>

#include <GeographicLib/LocalCartesian.hpp>
#include <ins_packets.h>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Matrix3x3.h>

namespace adnav
{
using AxisVariance = std::array<double, 3>;

// ANPP 25 and 26 have no timestamp. Bound reuse by reception time.
struct Uncertainty
{
  using Clock = std::chrono::steady_clock;
  Clock::time_point received{};
  AxisVariance variance{};

  void update(const float * sigma)
  {
    received = {};
    for (int i = 0; i < 3; ++i) {
      if (!std::isfinite(sigma[i]) || sigma[i] <= 0) {
        return;
      }
      variance[i] = static_cast<double>(sigma[i]) * sigma[i];
    }
    received = Clock::now();
  }

  AxisVariance get(double fallback_sigma) const
  {
    if (received != Clock::time_point{} &&
      Clock::now() - received < std::chrono::milliseconds(500))
    {
      return variance;
    }
    const double v = fallback_sigma * fallback_sigma;
    return {v, v, v};
  }
};

class OdometryBuilder
{
public:
  std::string frame = "adnav_enu";
  double velocity_sigma = 0.5;  // m/s
  double attitude_sigma = 0.1;  // rad
  double rate_sigma = 0.02;  // rad/s
  Uncertainty velocity, attitude;

  bool build(const system_state_packet_t & s, sensor_msgs::msg::Imu & imu, nav_msgs::msg::Odometry & out)
  {
    // NED/FRD to ENU/FLU.
    tf2::Quaternion q;
    q.setRPY(s.orientation[0], -s.orientation[1], M_PI_2 - s.orientation[2]);
    imu.orientation.x = q.x();
    imu.orientation.y = q.y();
    imu.orientation.z = q.z();
    imu.orientation.w = q.w();
    imu.angular_velocity.x = s.angular_velocity[0];
    imu.angular_velocity.y = -s.angular_velocity[1];
    imu.angular_velocity.z = -s.angular_velocity[2];
    const auto angles = attitude.get(attitude_sigma);
    for (int i = 0; i < 3; ++i) {
      imu.orientation_covariance[4 * i] = angles[i];
      imu.angular_velocity_covariance[4 * i] = rate_sigma * rate_sigma;
    }

    const auto status = s.filter_status.b;
    const auto fault = s.system_status.b;
    if (!status.ins_filter_initialised || !status.orientation_filter_initialised ||
      !status.heading_initialised || !status.utc_time_initialised ||
      fault.system_failure || fault.gyroscope_sensor_failure || fault.accelerometer_sensor_failure ||
      fault.gyroscope_over_range || fault.accelerometer_over_range ||
      s.unix_time_seconds == 0 || s.microseconds >= 1000000 ||
      !std::isfinite(s.height) || !(std::abs(s.latitude) <= M_PI_2) ||
      !(std::abs(s.longitude) <= M_PI))
    {
      return false;
    }
    for (int i = 0; i < 3; ++i) {
      if (!std::isfinite(s.velocity[i]) || !std::isfinite(s.angular_velocity[i]) ||
        !std::isfinite(s.orientation[i]))
      {
        return false;
      }
    }

    out.header = imu.header;
    out.header.frame_id = frame;
    out.child_frame_id = imu.header.frame_id;
    out.pose.pose.orientation = imu.orientation;
    const double lat = s.latitude * 180 / M_PI;
    const double lon = s.longitude * 180 / M_PI;
    // Keep the initial INS origin through GNSS outages and reacquisition.
    if (!initialized_) {
      origin_.Reset(lat, lon, s.height);
      initialized_ = true;
    }
    auto & p = out.pose.pose.position;
    origin_.Forward(lat, lon, s.height, p.x, p.y, p.z);

    const tf2::Matrix3x3 body_from_enu = tf2::Matrix3x3(q).transpose();
    const auto v = body_from_enu * tf2::Vector3(s.velocity[1], s.velocity[0], -s.velocity[2]);
    auto & twist = out.twist.twist;
    twist.linear.x = v.x();
    twist.linear.y = v.y();
    twist.linear.z = v.z();
    twist.angular = imu.angular_velocity;

    const auto ned = velocity.get(velocity_sigma);
    const AxisVariance enu{ned[1], ned[0], ned[2]};
    const int axis[] = {1, 0, 2};
    for (int i = 0; i < 3; ++i) {
      const double sd = s.standard_deviation[axis[i]];
      out.pose.covariance[7 * i] = std::isfinite(sd) && sd > 0 ? sd * sd : 1e6;
      out.pose.covariance[7 * (i + 3)] = angles[i];
      out.twist.covariance[7 * (i + 3)] = rate_sigma * rate_sigma;
      // Rotate diagonal ENU velocity covariance as R C R^T.
      for (int j = 0; j < 3; ++j) {
        double cov = 0;
        for (int k = 0; k < 3; ++k) {
          cov += body_from_enu[i][k] * enu[k] * body_from_enu[j][k];
        }
        out.twist.covariance[6 * i + j] = cov;
      }
    }
    return true;
  }

private:
  GeographicLib::LocalCartesian origin_;
  bool initialized_ = false;
};
}  // namespace adnav
