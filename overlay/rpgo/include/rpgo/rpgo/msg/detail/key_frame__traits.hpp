// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from rpgo:msg/KeyFrame.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "rpgo/msg/key_frame.hpp"


#ifndef RPGO__MSG__DETAIL__KEY_FRAME__TRAITS_HPP_
#define RPGO__MSG__DETAIL__KEY_FRAME__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "rpgo/msg/detail/key_frame__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"
// Member 'odom_pose'
#include "geometry_msgs/msg/detail/pose__traits.hpp"
// Member 'cloud'
#include "sensor_msgs/msg/detail/point_cloud2__traits.hpp"

namespace rpgo
{

namespace msg
{

inline void to_flow_style_yaml(
  const KeyFrame & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: id
  {
    out << "id: ";
    rosidl_generator_traits::value_to_yaml(msg.id, out);
    out << ", ";
  }

  // member: odom_pose
  {
    out << "odom_pose: ";
    to_flow_style_yaml(msg.odom_pose, out);
    out << ", ";
  }

  // member: cloud
  {
    out << "cloud: ";
    to_flow_style_yaml(msg.cloud, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const KeyFrame & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: header
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "header:\n";
    to_block_style_yaml(msg.header, out, indentation + 2);
  }

  // member: id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "id: ";
    rosidl_generator_traits::value_to_yaml(msg.id, out);
    out << "\n";
  }

  // member: odom_pose
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "odom_pose:\n";
    to_block_style_yaml(msg.odom_pose, out, indentation + 2);
  }

  // member: cloud
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "cloud:\n";
    to_block_style_yaml(msg.cloud, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const KeyFrame & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace rpgo

namespace rosidl_generator_traits
{

[[deprecated("use rpgo::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const rpgo::msg::KeyFrame & msg,
  std::ostream & out, size_t indentation = 0)
{
  rpgo::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use rpgo::msg::to_yaml() instead")]]
inline std::string to_yaml(const rpgo::msg::KeyFrame & msg)
{
  return rpgo::msg::to_yaml(msg);
}

template<>
inline const char * data_type<rpgo::msg::KeyFrame>()
{
  return "rpgo::msg::KeyFrame";
}

template<>
inline const char * name<rpgo::msg::KeyFrame>()
{
  return "rpgo/msg/KeyFrame";
}

template<>
struct has_fixed_size<rpgo::msg::KeyFrame>
  : std::integral_constant<bool, has_fixed_size<geometry_msgs::msg::Pose>::value && has_fixed_size<sensor_msgs::msg::PointCloud2>::value && has_fixed_size<std_msgs::msg::Header>::value> {};

template<>
struct has_bounded_size<rpgo::msg::KeyFrame>
  : std::integral_constant<bool, has_bounded_size<geometry_msgs::msg::Pose>::value && has_bounded_size<sensor_msgs::msg::PointCloud2>::value && has_bounded_size<std_msgs::msg::Header>::value> {};

template<>
struct is_message<rpgo::msg::KeyFrame>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // RPGO__MSG__DETAIL__KEY_FRAME__TRAITS_HPP_
