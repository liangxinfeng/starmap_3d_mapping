// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from super_lio_slam:msg/ObservationCount.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "super_lio_slam/msg/observation_count.hpp"


#ifndef SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__BUILDER_HPP_
#define SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "super_lio_slam/msg/detail/observation_count__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace super_lio_slam
{

namespace msg
{

namespace builder
{

class Init_ObservationCount_observation_count
{
public:
  explicit Init_ObservationCount_observation_count(::super_lio_slam::msg::ObservationCount & msg)
  : msg_(msg)
  {}
  ::super_lio_slam::msg::ObservationCount observation_count(::super_lio_slam::msg::ObservationCount::_observation_count_type arg)
  {
    msg_.observation_count = std::move(arg);
    return std::move(msg_);
  }

private:
  ::super_lio_slam::msg::ObservationCount msg_;
};

class Init_ObservationCount_input_points
{
public:
  explicit Init_ObservationCount_input_points(::super_lio_slam::msg::ObservationCount & msg)
  : msg_(msg)
  {}
  Init_ObservationCount_observation_count input_points(::super_lio_slam::msg::ObservationCount::_input_points_type arg)
  {
    msg_.input_points = std::move(arg);
    return Init_ObservationCount_observation_count(msg_);
  }

private:
  ::super_lio_slam::msg::ObservationCount msg_;
};

class Init_ObservationCount_iteration
{
public:
  explicit Init_ObservationCount_iteration(::super_lio_slam::msg::ObservationCount & msg)
  : msg_(msg)
  {}
  Init_ObservationCount_input_points iteration(::super_lio_slam::msg::ObservationCount::_iteration_type arg)
  {
    msg_.iteration = std::move(arg);
    return Init_ObservationCount_input_points(msg_);
  }

private:
  ::super_lio_slam::msg::ObservationCount msg_;
};

class Init_ObservationCount_scan_id
{
public:
  explicit Init_ObservationCount_scan_id(::super_lio_slam::msg::ObservationCount & msg)
  : msg_(msg)
  {}
  Init_ObservationCount_iteration scan_id(::super_lio_slam::msg::ObservationCount::_scan_id_type arg)
  {
    msg_.scan_id = std::move(arg);
    return Init_ObservationCount_iteration(msg_);
  }

private:
  ::super_lio_slam::msg::ObservationCount msg_;
};

class Init_ObservationCount_header
{
public:
  Init_ObservationCount_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ObservationCount_scan_id header(::super_lio_slam::msg::ObservationCount::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_ObservationCount_scan_id(msg_);
  }

private:
  ::super_lio_slam::msg::ObservationCount msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::super_lio_slam::msg::ObservationCount>()
{
  return super_lio_slam::msg::builder::Init_ObservationCount_header();
}

}  // namespace super_lio_slam

#endif  // SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__BUILDER_HPP_
