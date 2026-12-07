#include "fleet_bridge/inspect.hpp"
#include <codecvt>
#include <cmath>
#include <locale>
#include <new>
#include <rosidl_typesupport_introspection_cpp/field_types.hpp>
namespace fleet {
namespace ri=rosidl_typesupport_introspection_cpp;
namespace {
Json object(const ri::MessageMembers &,const void *,size_t &);
template<class T> const T &as(const void *p) { return *static_cast<const T *>(p); }
Json number(double d) {
  if (std::isfinite(d)) return d;
  return std::isnan(d) ? "NaN" : d>0 ? "+Inf" : "-Inf";
}
Json value(const ri::MessageMember &m,const void *p,size_t &budget) {
  if (!budget--) throw std::runtime_error("字段数量超过单条消息预算");
  switch (m.type_id_) {
    case ri::ROS_TYPE_FLOAT: return number(as<float>(p));
    case ri::ROS_TYPE_DOUBLE: return number(as<double>(p));
    case ri::ROS_TYPE_LONG_DOUBLE: return number(static_cast<double>(as<long double>(p)));
    case ri::ROS_TYPE_CHAR: case ri::ROS_TYPE_OCTET: case ri::ROS_TYPE_UINT8: return as<uint8_t>(p);
    case ri::ROS_TYPE_WCHAR: case ri::ROS_TYPE_UINT16: return as<uint16_t>(p);
    case ri::ROS_TYPE_INT8: return as<int8_t>(p);
    case ri::ROS_TYPE_BOOLEAN: return as<bool>(p);
    case ri::ROS_TYPE_INT16: return as<int16_t>(p);
    case ri::ROS_TYPE_UINT32: return as<uint32_t>(p);
    case ri::ROS_TYPE_INT32: return as<int32_t>(p);
    case ri::ROS_TYPE_UINT64: { auto v=as<uint64_t>(p); return v>9007199254740991ull ? Json(std::to_string(v)) : Json(v); }
    case ri::ROS_TYPE_INT64: { auto v=as<int64_t>(p); return (v< -9007199254740991ll || v>9007199254740991ll) ? Json(std::to_string(v)) : Json(v); }
    case ri::ROS_TYPE_STRING: return as<std::string>(p);
    case ri::ROS_TYPE_WSTRING:
      return std::wstring_convert<std::codecvt_utf8_utf16<char16_t>,char16_t>{}.to_bytes(as<std::u16string>(p));
    case ri::ROS_TYPE_MESSAGE:
      return object(*static_cast<const ri::MessageMembers *>(m.members_->data),p,budget);
    default: throw std::runtime_error("未知 ROS 字段类型");
  }
}
Json object(const ri::MessageMembers &members,const void *p,size_t &budget) {
  Json result=Json::object();
  for (uint32_t n=0;n<members.member_count_;++n) {
    const auto &m=members.members_[n];
    auto field=static_cast<const uint8_t *>(p)+m.offset_;
    if (!m.is_array_) { result[m.name_]=value(m,field,budget); continue; }
    auto count=m.size_function ? m.size_function(field) : m.array_size_;
    if (count>budget) throw std::runtime_error("数组超过单条消息预算");
    Json items=Json::array();
    for (size_t i=0;i<count;++i) {
      if (m.type_id_==ri::ROS_TYPE_BOOLEAN && m.fetch_function) {
        bool v=false; m.fetch_function(field,i,&v); items.push_back(v); --budget;
      } else {
        if (!m.get_const_function) throw std::runtime_error("ROS 类型缺少数组反射");
        items.push_back(value(m,m.get_const_function(field,i),budget));
      }
    }
    result[m.name_]=std::move(items);
  }
  return result;
}
}
Decoder::Decoder(const std::string &type)
: intro_lib_(rclcpp::get_typesupport_library(type,"rosidl_typesupport_introspection_cpp")),
  wire_lib_(rclcpp::get_typesupport_library(type,"rosidl_typesupport_cpp")),
  members_(static_cast<const ri::MessageMembers *>(
    rclcpp::get_typesupport_handle(type,"rosidl_typesupport_introspection_cpp",*intro_lib_)->data)),
  codec_(rclcpp::get_typesupport_handle(type,"rosidl_typesupport_cpp",*wire_lib_)) {}
Json Decoder::decode(const rclcpp::SerializedMessage &packet) {
  if (packet.size()>(2u<<20)) throw std::runtime_error("ROS 样本超过 2 MiB");
  auto ptr=::operator new(members_->size_of_);
  members_->init_function(ptr,rosidl_runtime_cpp::MessageInitialization::ALL);
  auto cleanup=[this](void *p){members_->fini_function(p); ::operator delete(p);};
  std::unique_ptr<void,decltype(cleanup)> owner(ptr,cleanup);
  codec_.deserialize_message(&packet,ptr);
  size_t budget=250000;
  return object(*members_,ptr,budget);
}
}
