#pragma once
#include "fleet_bridge/maps.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/typesupport_helpers.hpp>
#include <rosidl_typesupport_introspection_cpp/message_introspection.hpp>
namespace fleet {
class Decoder {
public:
  explicit Decoder(const std::string &type);
  Json decode(const rclcpp::SerializedMessage &);
private:
  std::shared_ptr<rcpputils::SharedLibrary> intro_lib_, wire_lib_;
  const rosidl_typesupport_introspection_cpp::MessageMembers *members_;
  rclcpp::SerializationBase codec_;
};
}
