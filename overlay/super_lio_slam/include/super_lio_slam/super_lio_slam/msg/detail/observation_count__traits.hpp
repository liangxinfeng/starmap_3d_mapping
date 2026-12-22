// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from super_lio_slam:msg/ObservationCount.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "super_lio_slam/msg/observation_count.hpp"


#ifndef SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__TRAITS_HPP_
#define SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "super_lio_slam/msg/detail/observation_count__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace super_lio_slam
{

namespace msg
{

inline void to_flow_style_yaml(
  const ObservationCount & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: scan_id
  {
    out << "scan_id: ";
    rosidl_generator_traits::value_to_yaml(msg.scan_id, out);
    out << ", ";
  }

  // member: iteration
  {
    out << "iteration: ";
    rosidl_generator_traits::value_to_yaml(msg.iteration, out);
    out << ", ";
  }

  // member: input_points
  {
    out << "input_points: ";
    rosidl_generator_traits::value_to_yaml(msg.input_points, out);
    out << ", ";
  }

  // member: observation_count
  {
    out << "observation_count: ";
    rosidl_generator_traits::value_to_yaml(msg.observation_count, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const ObservationCount & msg,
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

  // member: scan_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "scan_id: ";
    rosidl_generator_traits::value_to_yaml(msg.scan_id, out);
    out << "\n";
  }

  // member: iteration
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "iteration: ";
    rosidl_generator_traits::value_to_yaml(msg.iteration, out);
    out << "\n";
  }

  // member: input_points
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "input_points: ";
    rosidl_generator_traits::value_to_yaml(msg.input_points, out);
    out << "\n";
  }

  // member: observation_count
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "observation_count: ";
    rosidl_generator_traits::value_to_yaml(msg.observation_count, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const ObservationCount & msg, bool use_flow_style = false)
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

}  // namespace super_lio_slam

namespace rosidl_generator_traits
{

[[deprecated("use super_lio_slam::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const super_lio_slam::msg::ObservationCount & msg,
  std::ostream & out, size_t indentation = 0)
{
  super_lio_slam::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use super_lio_slam::msg::to_yaml() instead")]]
inline std::string to_yaml(const super_lio_slam::msg::ObservationCount & msg)
{
  return super_lio_slam::msg::to_yaml(msg);
}

template<>
inline const char * data_type<super_lio_slam::msg::ObservationCount>()
{
  return "super_lio_slam::msg::ObservationCount";
}

template<>
inline const char * name<super_lio_slam::msg::ObservationCount>()
{
  return "super_lio_slam/msg/ObservationCount";
}

template<>
struct has_fixed_size<super_lio_slam::msg::ObservationCount>
  : std::integral_constant<bool, has_fixed_size<std_msgs::msg::Header>::value> {};

template<>
struct has_bounded_size<super_lio_slam::msg::ObservationCount>
  : std::integral_constant<bool, has_bounded_size<std_msgs::msg::Header>::value> {};

template<>
struct is_message<super_lio_slam::msg::ObservationCount>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__TRAITS_HPP_
