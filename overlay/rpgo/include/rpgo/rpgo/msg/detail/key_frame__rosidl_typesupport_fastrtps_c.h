// generated from rosidl_typesupport_fastrtps_c/resource/idl__rosidl_typesupport_fastrtps_c.h.em
// with input from rpgo:msg/KeyFrame.idl
// generated code does not contain a copyright notice
#ifndef RPGO__MSG__DETAIL__KEY_FRAME__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
#define RPGO__MSG__DETAIL__KEY_FRAME__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_


#include <stddef.h>
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_interface/macros.h"
#include "rpgo/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "rpgo/msg/detail/key_frame__struct.h"
#include "fastcdr/Cdr.h"

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_rpgo
bool cdr_serialize_rpgo__msg__KeyFrame(
  const rpgo__msg__KeyFrame * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_rpgo
bool cdr_deserialize_rpgo__msg__KeyFrame(
  eprosima::fastcdr::Cdr &,
  rpgo__msg__KeyFrame * ros_message);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_rpgo
size_t get_serialized_size_rpgo__msg__KeyFrame(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_rpgo
size_t max_serialized_size_rpgo__msg__KeyFrame(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_rpgo
bool cdr_serialize_key_rpgo__msg__KeyFrame(
  const rpgo__msg__KeyFrame * ros_message,
  eprosima::fastcdr::Cdr & cdr);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_rpgo
size_t get_serialized_size_key_rpgo__msg__KeyFrame(
  const void * untyped_ros_message,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_rpgo
size_t max_serialized_size_key_rpgo__msg__KeyFrame(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_rpgo
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, rpgo, msg, KeyFrame)();

#ifdef __cplusplus
}
#endif

#endif  // RPGO__MSG__DETAIL__KEY_FRAME__ROSIDL_TYPESUPPORT_FASTRTPS_C_H_
