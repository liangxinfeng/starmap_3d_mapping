// generated from rosidl_typesupport_fastrtps_c/resource/idl__rosidl_typesupport_fastrtps_c.h.em
// with input from super_lio_slam:msg/ObservationCount.idl
// generated code does not contain a copyright notice
#ifndef SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
#define SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_


#include <stddef.h>
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_interface/macros.h"
#include "super_lio_slam/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "super_lio_slam/msg/detail/observation_count__struct.h"
#include "fastcdr/Cdr.h"

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_super_lio_slam
bool cdr_serialize_super_lio_slam__msg__ObservationCount(
  const super_lio_slam__msg__ObservationCount * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_super_lio_slam
bool cdr_deserialize_super_lio_slam__msg__ObservationCount(
  eprosima::fastcdr::Cdr &,
  super_lio_slam__msg__ObservationCount * ros_message);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_super_lio_slam
size_t get_serialized_size_super_lio_slam__msg__ObservationCount(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_super_lio_slam
size_t max_serialized_size_super_lio_slam__msg__ObservationCount(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_super_lio_slam
bool cdr_serialize_key_super_lio_slam__msg__ObservationCount(
  const super_lio_slam__msg__ObservationCount * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_super_lio_slam
size_t get_serialized_size_key_super_lio_slam__msg__ObservationCount(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_super_lio_slam
size_t max_serialized_size_key_super_lio_slam__msg__ObservationCount(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_super_lio_slam
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, super_lio_slam, msg, ObservationCount)();

#ifdef __cplusplus
}
#endif

#endif  // SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
