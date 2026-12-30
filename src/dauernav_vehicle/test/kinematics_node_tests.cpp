#include "dauernav_core/pose_integrator.hpp"
#include "dauernav_vehicle/kinematics_node.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

#include <gtest/gtest.h>
#include <memory>

namespace {

class KinematicsNodeFixture : public ::testing::Test {
protected:
  void SetUp() override {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  void TearDown() override {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(KinematicsNodeFixture, LifecycleRejectsInvalidWheelbase) {
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("wheelbase_m", -1.0)});

  auto node = std::make_shared<dauernav_vehicle::KinematicsNode>(options);
  const auto state = node->configure();
  EXPECT_EQ(state.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(KinematicsNodeFixture, DeterministicStepIntegratesPoseWhenActive) {
  auto node = std::make_shared<dauernav_vehicle::KinematicsNode>();
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  node->set_target_twist(dauernav_core::Twist2D{.linear_x_mps = 2.0, .angular_z_rad_per_s = 0.0});
  const rclcpp::Time stamp(1000, 0, RCL_ROS_TIME);
  node->step(0.5, stamp);

  EXPECT_NEAR(node->current_pose().x_m, 1.0, 1e-9);
  EXPECT_NEAR(node->current_pose().y_m, 0.0, 1e-9);
  EXPECT_NEAR(node->current_pose().yaw_rad, 0.0, 1e-9);

  ASSERT_EQ(node->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
}

TEST_F(KinematicsNodeFixture, SupportsInjectedCustomPoseIntegrator) {
  auto node = std::make_shared<dauernav_vehicle::KinematicsNode>(
      rclcpp::NodeOptions(), std::make_unique<dauernav_core::EulerPoseIntegrator>());
  ASSERT_EQ(node->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(node->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  node->set_target_twist(dauernav_core::Twist2D{.linear_x_mps = 2.0, .angular_z_rad_per_s = 0.0});
  node->step(0.25, rclcpp::Time(2000, 0, RCL_ROS_TIME));

  EXPECT_NEAR(node->current_pose().x_m, 0.5, 1e-9);
  EXPECT_NEAR(node->current_pose().y_m, 0.0, 1e-9);
}

} // namespace
