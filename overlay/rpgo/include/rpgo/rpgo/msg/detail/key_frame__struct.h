// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from rpgo:msg/KeyFrame.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "rpgo/msg/key_frame.h"


#ifndef RPGO__MSG__DETAIL__KEY_FRAME__STRUCT_H_
#define RPGO__MSG__DETAIL__KEY_FRAME__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'odom_pose'
#include "geometry_msgs/msg/detail/pose__struct.h"
// Member 'cloud'
#include "sensor_msgs/msg/detail/point_cloud2__struct.h"

/// Struct defined in msg/KeyFrame in the package rpgo.
typedef struct rpgo__msg__KeyFrame
{
  std_msgs__msg__Header header;
  uint64_t id;
  geometry_msgs__msg__Pose odom_pose;
  sensor_msgs__msg__PointCloud2 cloud;
} rpgo__msg__KeyFrame;

// Struct for a sequence of rpgo__msg__KeyFrame.
typedef struct rpgo__msg__KeyFrame__Sequence
{
  rpgo__msg__KeyFrame * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} rpgo__msg__KeyFrame__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // RPGO__MSG__DETAIL__KEY_FRAME__STRUCT_H_
