// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from super_lio_slam:msg/ObservationCount.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "super_lio_slam/msg/observation_count.hpp"


#ifndef SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__STRUCT_HPP_
#define SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__STRUCT_HPP_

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

#ifndef _WIN32
# define DEPRECATED__super_lio_slam__msg__ObservationCount __attribute__((deprecated))
#else
# define DEPRECATED__super_lio_slam__msg__ObservationCount __declspec(deprecated)
#endif

namespace super_lio_slam
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ObservationCount_
{
  using Type = ObservationCount_<ContainerAllocator>;

  explicit ObservationCount_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->scan_id = 0ull;
      this->iteration = 0ul;
      this->input_points = 0ull;
      this->observation_count = 0ull;
    }
  }

  explicit ObservationCount_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->scan_id = 0ull;
      this->iteration = 0ul;
      this->input_points = 0ull;
      this->observation_count = 0ull;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _scan_id_type =
    uint64_t;
  _scan_id_type scan_id;
  using _iteration_type =
    uint32_t;
  _iteration_type iteration;
  using _input_points_type =
    uint64_t;
  _input_points_type input_points;
  using _observation_count_type =
    uint64_t;
  _observation_count_type observation_count;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__scan_id(
    const uint64_t & _arg)
  {
    this->scan_id = _arg;
    return *this;
  }
  Type & set__iteration(
    const uint32_t & _arg)
  {
    this->iteration = _arg;
    return *this;
  }
  Type & set__input_points(
    const uint64_t & _arg)
  {
    this->input_points = _arg;
    return *this;
  }
  Type & set__observation_count(
    const uint64_t & _arg)
  {
    this->observation_count = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    super_lio_slam::msg::ObservationCount_<ContainerAllocator> *;
  using ConstRawPtr =
    const super_lio_slam::msg::ObservationCount_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<super_lio_slam::msg::ObservationCount_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<super_lio_slam::msg::ObservationCount_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      super_lio_slam::msg::ObservationCount_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<super_lio_slam::msg::ObservationCount_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      super_lio_slam::msg::ObservationCount_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<super_lio_slam::msg::ObservationCount_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<super_lio_slam::msg::ObservationCount_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<super_lio_slam::msg::ObservationCount_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__super_lio_slam__msg__ObservationCount
    std::shared_ptr<super_lio_slam::msg::ObservationCount_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__super_lio_slam__msg__ObservationCount
    std::shared_ptr<super_lio_slam::msg::ObservationCount_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ObservationCount_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->scan_id != other.scan_id) {
      return false;
    }
    if (this->iteration != other.iteration) {
      return false;
    }
    if (this->input_points != other.input_points) {
      return false;
    }
    if (this->observation_count != other.observation_count) {
      return false;
    }
    return true;
  }
  bool operator!=(const ObservationCount_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ObservationCount_

// alias to use template instance with default allocator
using ObservationCount =
  super_lio_slam::msg::ObservationCount_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace super_lio_slam

#endif  // SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__STRUCT_HPP_
