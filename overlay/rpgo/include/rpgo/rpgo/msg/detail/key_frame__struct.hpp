// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from rpgo:msg/KeyFrame.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "rpgo/msg/key_frame.hpp"


#ifndef RPGO__MSG__DETAIL__KEY_FRAME__STRUCT_HPP_
#define RPGO__MSG__DETAIL__KEY_FRAME__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"
// Member 'odom_pose'
#include "geometry_msgs/msg/detail/pose__struct.hpp"
// Member 'cloud'
#include "sensor_msgs/msg/detail/point_cloud2__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__rpgo__msg__KeyFrame __attribute__((deprecated))
#else
# define DEPRECATED__rpgo__msg__KeyFrame __declspec(deprecated)
#endif

namespace rpgo
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct KeyFrame_
{
  using Type = KeyFrame_<ContainerAllocator>;

  explicit KeyFrame_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init),
    odom_pose(_init),
    cloud(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->id = 0ull;
    }
  }

  explicit KeyFrame_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    odom_pose(_alloc, _init),
    cloud(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->id = 0ull;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _id_type =
    uint64_t;
  _id_type id;
  using _odom_pose_type =
    geometry_msgs::msg::Pose_<ContainerAllocator>;
  _odom_pose_type odom_pose;
  using _cloud_type =
    sensor_msgs::msg::PointCloud2_<ContainerAllocator>;
  _cloud_type cloud;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__id(
    const uint64_t & _arg)
  {
    this->id = _arg;
    return *this;
  }
  Type & set__odom_pose(
    const geometry_msgs::msg::Pose_<ContainerAllocator> & _arg)
  {
    this->odom_pose = _arg;
    return *this;
  }
  Type & set__cloud(
    const sensor_msgs::msg::PointCloud2_<ContainerAllocator> & _arg)
  {
    this->cloud = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    rpgo::msg::KeyFrame_<ContainerAllocator> *;
  using ConstRawPtr =
    const rpgo::msg::KeyFrame_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<rpgo::msg::KeyFrame_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<rpgo::msg::KeyFrame_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      rpgo::msg::KeyFrame_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<rpgo::msg::KeyFrame_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      rpgo::msg::KeyFrame_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<rpgo::msg::KeyFrame_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<rpgo::msg::KeyFrame_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<rpgo::msg::KeyFrame_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__rpgo__msg__KeyFrame
    std::shared_ptr<rpgo::msg::KeyFrame_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__rpgo__msg__KeyFrame
    std::shared_ptr<rpgo::msg::KeyFrame_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const KeyFrame_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->id != other.id) {
      return false;
    }
    if (this->odom_pose != other.odom_pose) {
      return false;
    }
    if (this->cloud != other.cloud) {
      return false;
    }
    return true;
  }
  bool operator!=(const KeyFrame_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct KeyFrame_

// alias to use template instance with default allocator
using KeyFrame =
  rpgo::msg::KeyFrame_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace rpgo

#endif  // RPGO__MSG__DETAIL__KEY_FRAME__STRUCT_HPP_
