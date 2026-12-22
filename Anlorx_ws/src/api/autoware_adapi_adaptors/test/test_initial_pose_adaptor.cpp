// Copyright 2026 The Autoware Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "../src/initial_pose_adaptor.hpp"

#include <autoware_localization_msgs/srv/initialize_localization.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <thread>
#include <vector>

namespace autoware::adapi_adaptors
{
class InitialPoseAdaptorTest : public ::testing::Test
{
protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};

TEST_F(InitialPoseAdaptorTest, SendsRvizPoseAndParticleCovarianceToLocalAutoService)
{
  using namespace std::chrono_literals;
  using Initialize = autoware_localization_msgs::srv::InitializeLocalization;
  using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
  auto harness = std::make_shared<rclcpp::Node>("initial_pose_adaptor_test");
  Initialize::Request::SharedPtr received;
  const auto service = harness->create_service<Initialize>(
    "/test_4ws/initialize",
    [&received](Initialize::Request::SharedPtr request, Initialize::Response::SharedPtr response) {
      received = request;
      response->status.success = true;
    });
  ASSERT_NE(service, nullptr);
  const auto publisher = harness->create_publisher<Pose>("/test_4ws/initialpose", 1);

  rclcpp::NodeOptions options;
  options.arguments(
    {"--ros-args", "-r", "~/initialpose:=/test_4ws/initialpose", "-r",
     "/localization/initialize:=/test_4ws/initialize", "-r",
     "/api/localization/initialize:=/test_4ws/api_initialize"});
  options.append_parameter_override("use_local_initializer", true);
  // No map loader or GNSS is needed for the forwarding test.
  options.append_parameter_override("map_height_fitter.target", "vector_map");
  std::vector<double> covariance(36, 0.0);
  covariance[0] = 4.0;
  covariance[35] = 1.0;
  options.append_parameter_override("initial_pose_particle_covariance", covariance);
  auto adaptor = std::make_shared<InitialPoseAdaptor>(options);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(harness);
  executor.add_node(adaptor->get_node_base_interface());

  Pose pose;
  pose.header.frame_id = "map";
  pose.header.stamp = harness->now();
  pose.pose.pose.position.x = 12.0;
  pose.pose.pose.position.y = -4.0;
  pose.pose.pose.orientation.w = 1.0;
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (!received && std::chrono::steady_clock::now() < deadline) {
    publisher->publish(pose);
    executor.spin_some();
    std::this_thread::sleep_for(50ms);
  }
  ASSERT_NE(received, nullptr);
  EXPECT_EQ(received->method, Initialize::Request::AUTO);
  ASSERT_EQ(received->pose_with_covariance.size(), 1U);
  const auto & forwarded = received->pose_with_covariance.front();
  EXPECT_EQ(forwarded.header, pose.header);
  EXPECT_EQ(forwarded.pose.pose, pose.pose.pose);
  EXPECT_DOUBLE_EQ(forwarded.pose.covariance[0], 4.0);
  EXPECT_DOUBLE_EQ(forwarded.pose.covariance[35], 1.0);
}
}  // namespace autoware::adapi_adaptors
