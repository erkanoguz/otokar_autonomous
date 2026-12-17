#include <gtest/gtest.h>
#include "odometry.hpp"

class OdometryTest : public testing::Test
{
protected:
  adnav::OdometryBuilder builder;
  system_state_packet_t state{};
  sensor_msgs::msg::Imu imu;
  nav_msgs::msg::Odometry odom;

  void SetUp() override
  {
    state.filter_status.b.ins_filter_initialised = 1;
    state.filter_status.b.orientation_filter_initialised = 1;
    state.filter_status.b.heading_initialised = 1;
    state.filter_status.b.utc_time_initialised = 1;
    state.unix_time_seconds = 123;
    imu.header.stamp.sec = 123;
    imu.header.frame_id = "imu_link";
  }
};

TEST_F(OdometryTest, NorthFacingBody)
{
  state.velocity[0] = 5;
  state.velocity[1] = 2;
  state.velocity[2] = 1;
  state.angular_velocity[2] = 0.5;
  ASSERT_TRUE(builder.build(state, imu, odom));
  EXPECT_EQ(odom.header.frame_id, "adnav_enu");
  EXPECT_EQ(odom.child_frame_id, "imu_link");
  EXPECT_EQ(odom.header.stamp, imu.header.stamp);
  EXPECT_NEAR(odom.twist.twist.linear.x, 5, 1e-6);
  EXPECT_NEAR(odom.twist.twist.linear.y, -2, 1e-6);
  EXPECT_NEAR(odom.twist.twist.linear.z, -1, 1e-6);
  EXPECT_DOUBLE_EQ(odom.twist.twist.angular.z, -0.5);
  EXPECT_EQ(imu.angular_velocity, odom.twist.twist.angular);
  EXPECT_GT(odom.twist.covariance[35], 0);
}

TEST_F(OdometryTest, KeepsOriginWithoutFix)
{
  state.filter_status.b.gnss_fix_type = gnss_fix_3d;
  ASSERT_TRUE(builder.build(state, imu, odom));
  EXPECT_NEAR(odom.pose.pose.position.x, 0, 1e-6);
  state.filter_status.b.gnss_fix_type = gnss_fix_none;
  state.longitude = 1.0 / 6378137.0;
  ASSERT_TRUE(builder.build(state, imu, odom));
  EXPECT_NEAR(odom.pose.pose.position.x, 1, 1e-6);
}

TEST_F(OdometryTest, RotatesVariancesAndExpiresOldSamples)
{
  const float sd[] = {1, 2, 3};
  builder.velocity.update(sd);
  builder.attitude.update(sd);
  state.standard_deviation[1] = 2;
  state.orientation[2] = M_PI_4;
  ASSERT_TRUE(builder.build(state, imu, odom));
  EXPECT_DOUBLE_EQ(odom.pose.covariance[0], 4);
  EXPECT_DOUBLE_EQ(imu.orientation_covariance[8], 9);
  EXPECT_DOUBLE_EQ(odom.pose.covariance[35], 9);
  EXPECT_NEAR(odom.twist.covariance[0], 2.5, 1e-6);
  EXPECT_NEAR(odom.twist.covariance[1], -1.5, 1e-6);
  EXPECT_NEAR(odom.twist.covariance[6], -1.5, 1e-6);
  builder.velocity.received -= std::chrono::seconds(1);
  ASSERT_TRUE(builder.build(state, imu, odom));
  EXPECT_NEAR(odom.twist.covariance[0], 0.25, 1e-6);
}

TEST_F(OdometryTest, RejectsInvalidSolutions)
{
  state.filter_status.b.ins_filter_initialised = 0;
  EXPECT_FALSE(builder.build(state, imu, odom));
  state.filter_status.b.ins_filter_initialised = 1;
  state.system_status.b.gyroscope_sensor_failure = 1;
  EXPECT_FALSE(builder.build(state, imu, odom));
  state.system_status.b.gyroscope_sensor_failure = 0;
  state.velocity[1] = NAN;
  EXPECT_FALSE(builder.build(state, imu, odom));
}
