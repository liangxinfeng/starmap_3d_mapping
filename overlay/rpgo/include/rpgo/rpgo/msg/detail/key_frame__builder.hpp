// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from rpgo:msg/KeyFrame.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "rpgo/msg/key_frame.hpp"


#ifndef RPGO__MSG__DETAIL__KEY_FRAME__BUILDER_HPP_
#define RPGO__MSG__DETAIL__KEY_FRAME__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "rpgo/msg/detail/key_frame__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace rpgo
{

namespace msg
{

namespace builder
{

class Init_KeyFrame_cloud
{
public:
  explicit Init_KeyFrame_cloud(::rpgo::msg::KeyFrame & msg)
  : msg_(msg)
  {}
  ::rpgo::msg::KeyFrame cloud(::rpgo::msg::KeyFrame::_cloud_type arg)
  {
    msg_.cloud = std::move(arg);
    return std::move(msg_);
  }

private:
  ::rpgo::msg::KeyFrame msg_;
};

class Init_KeyFrame_odom_pose
{
public:
  explicit Init_KeyFrame_odom_pose(::rpgo::msg::KeyFrame & msg)
  : msg_(msg)
  {}
  Init_KeyFrame_cloud odom_pose(::rpgo::msg::KeyFrame::_odom_pose_type arg)
  {
    msg_.odom_pose = std::move(arg);
    return Init_KeyFrame_cloud(msg_);
  }

private:
  ::rpgo::msg::KeyFrame msg_;
};

class Init_KeyFrame_id
{
public:
  explicit Init_KeyFrame_id(::rpgo::msg::KeyFrame & msg)
  : msg_(msg)
  {}
  Init_KeyFrame_odom_pose id(::rpgo::msg::KeyFrame::_id_type arg)
  {
    msg_.id = std::move(arg);
    return Init_KeyFrame_odom_pose(msg_);
  }

private:
  ::rpgo::msg::KeyFrame msg_;
};

class Init_KeyFrame_header
{
public:
  Init_KeyFrame_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_KeyFrame_id header(::rpgo::msg::KeyFrame::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_KeyFrame_id(msg_);
  }

private:
  ::rpgo::msg::KeyFrame msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::rpgo::msg::KeyFrame>()
{
  return rpgo::msg::builder::Init_KeyFrame_header();
}

}  // namespace rpgo

#endif  // RPGO__MSG__DETAIL__KEY_FRAME__BUILDER_HPP_
