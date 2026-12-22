// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from super_lio_slam:msg/ObservationCount.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "super_lio_slam/msg/observation_count.h"


#ifndef SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__STRUCT_H_
#define SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__STRUCT_H_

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

/// Struct defined in msg/ObservationCount in the package super_lio_slam.
/**
  * One sample per ESKF increment computation, after assembling the measurement.
  * The header stamp is the scan end time; frame_id is the frontend world frame.
 */
typedef struct super_lio_slam__msg__ObservationCount
{
  std_msgs__msg__Header header;
  /// Monotonic within this frontend instance, starting at 1. Empty scans may leave gaps.
  uint64_t scan_id;
  /// One-based iteration within this scan; early convergence reduces the sample count.
  uint32_t iteration;
  /// Number of downsampled scan points supplied to Observe().
  uint64_t input_points;
  /// Scalar point-to-plane residuals actually accumulated into H^T V^-1 H and H^T V^-1 r.
  /// This excludes the IMU prior, rejected points and merely successful KNN queries.
  uint64_t observation_count;
} super_lio_slam__msg__ObservationCount;

// Struct for a sequence of super_lio_slam__msg__ObservationCount.
typedef struct super_lio_slam__msg__ObservationCount__Sequence
{
  super_lio_slam__msg__ObservationCount * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} super_lio_slam__msg__ObservationCount__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // SUPER_LIO_SLAM__MSG__DETAIL__OBSERVATION_COUNT__STRUCT_H_
