// Copyright 2022 TIER IV, Inc.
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

#include "initial_pose_adaptor.hpp"

#include "parameter_helper.hpp"

#include <exception>
#include <memory>
#include <string>
#include <vector>

namespace autoware::adapi_adaptors
{
namespace
{
template <class ClientT>
void send_initial_pose(
  const rclcpp::Logger & logger, ClientT & client, typename ClientT::SharedRequest request)
{
  using Spec = typename ClientT::SpecType;
  if (!client.service_is_ready()) {
    RCLCPP_ERROR(
      logger, "%s is unavailable. Wait for localization and set the pose again.", Spec::name);
    return;
  }
  RCLCPP_INFO(logger, "Requesting RViz pose initialization via %s", Spec::name);
  const auto on_response = [logger](typename ClientT::SharedFuture future) {
    try {
      const auto & response = future.get();
      const auto & status = response->status;
      if (!status.success) {
        RCLCPP_ERROR(
          logger, "%s rejected RViz initial pose (code %d): %s", Spec::name,
          static_cast<int>(status.code), status.message.c_str());
        return;
      }
      RCLCPP_INFO(logger, "%s accepted RViz initial pose", Spec::name);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger, "%s request failed: %s", Spec::name, error.what());
    }
  };
  try {
    client.async_send_request(request, on_response);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(logger, "Could not send request to %s: %s", Spec::name, error.what());
  }
}
}  // namespace

std::array<double, 36> get_covariance_parameter(
  autoware::agnocast_wrapper::Node * node, const std::string & name)
{
  return vector_to_array<double, 36>(node->declare_parameter<std::vector<double>>(name));
}

InitialPoseAdaptor::InitialPoseAdaptor(const rclcpp::NodeOptions & options)
: autoware::agnocast_wrapper::Node("autoware_initial_pose_adaptor", options), fitter_(this)
{
  rviz_particle_covariance_ = get_covariance_parameter(this, "initial_pose_particle_covariance");
  sub_initial_pose_ = create_subscription<PoseWithCovarianceStamped>(
    "~/initialpose", rclcpp::QoS(1),
    std::bind(&InitialPoseAdaptor::on_initial_pose, this, std::placeholders::_1));

  if (declare_parameter<bool>("use_local_initializer", false)) {
    cli_local_initialize_ = adaptor_.create_client<LocalInitialize>();
  } else {
    cli_initialize_ = adaptor_.create_client<Initialize>();
  }
}

void InitialPoseAdaptor::on_initial_pose(const PoseWithCovarianceStamped::ConstSharedPtr msg)
{
  PoseWithCovarianceStamped pose = *msg;
  const auto fitted = fitter_.fit(pose.pose.pose.position, pose.header.frame_id);
  if (fitted) {
    pose.pose.pose.position = fitted.value();
  }
  pose.pose.covariance = rviz_particle_covariance_;

  if (cli_local_initialize_) {
    const auto req = std::make_shared<LocalInitialize::Service::Request>();
    req->method = LocalInitialize::Service::Request::AUTO;
    req->pose_with_covariance.push_back(pose);
    send_initial_pose(get_logger(), *cli_local_initialize_, req);
    return;
  }

  const auto req = std::make_shared<Initialize::Service::Request>();
  req->pose.push_back(pose);
  send_initial_pose(get_logger(), *cli_initialize_, req);
}

}  // namespace autoware::adapi_adaptors

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(autoware::adapi_adaptors::InitialPoseAdaptor)
