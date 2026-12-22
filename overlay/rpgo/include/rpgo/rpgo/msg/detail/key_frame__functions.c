// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from rpgo:msg/KeyFrame.idl
// generated code does not contain a copyright notice
#include "rpgo/msg/detail/key_frame__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `odom_pose`
#include "geometry_msgs/msg/detail/pose__functions.h"
// Member `cloud`
#include "sensor_msgs/msg/detail/point_cloud2__functions.h"

bool
rpgo__msg__KeyFrame__init(rpgo__msg__KeyFrame * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    rpgo__msg__KeyFrame__fini(msg);
    return false;
  }
  // id
  // odom_pose
  if (!geometry_msgs__msg__Pose__init(&msg->odom_pose)) {
    rpgo__msg__KeyFrame__fini(msg);
    return false;
  }
  // cloud
  if (!sensor_msgs__msg__PointCloud2__init(&msg->cloud)) {
    rpgo__msg__KeyFrame__fini(msg);
    return false;
  }
  return true;
}

void
rpgo__msg__KeyFrame__fini(rpgo__msg__KeyFrame * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // id
  // odom_pose
  geometry_msgs__msg__Pose__fini(&msg->odom_pose);
  // cloud
  sensor_msgs__msg__PointCloud2__fini(&msg->cloud);
}

bool
rpgo__msg__KeyFrame__are_equal(const rpgo__msg__KeyFrame * lhs, const rpgo__msg__KeyFrame * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__are_equal(
      &(lhs->header), &(rhs->header)))
  {
    return false;
  }
  // id
  if (lhs->id != rhs->id) {
    return false;
  }
  // odom_pose
  if (!geometry_msgs__msg__Pose__are_equal(
      &(lhs->odom_pose), &(rhs->odom_pose)))
  {
    return false;
  }
  // cloud
  if (!sensor_msgs__msg__PointCloud2__are_equal(
      &(lhs->cloud), &(rhs->cloud)))
  {
    return false;
  }
  return true;
}

bool
rpgo__msg__KeyFrame__copy(
  const rpgo__msg__KeyFrame * input,
  rpgo__msg__KeyFrame * output)
{
  if (!input || !output) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__copy(
      &(input->header), &(output->header)))
  {
    return false;
  }
  // id
  output->id = input->id;
  // odom_pose
  if (!geometry_msgs__msg__Pose__copy(
      &(input->odom_pose), &(output->odom_pose)))
  {
    return false;
  }
  // cloud
  if (!sensor_msgs__msg__PointCloud2__copy(
      &(input->cloud), &(output->cloud)))
  {
    return false;
  }
  return true;
}

rpgo__msg__KeyFrame *
rpgo__msg__KeyFrame__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  rpgo__msg__KeyFrame * msg = (rpgo__msg__KeyFrame *)allocator.allocate(sizeof(rpgo__msg__KeyFrame), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(rpgo__msg__KeyFrame));
  bool success = rpgo__msg__KeyFrame__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
rpgo__msg__KeyFrame__destroy(rpgo__msg__KeyFrame * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    rpgo__msg__KeyFrame__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
rpgo__msg__KeyFrame__Sequence__init(rpgo__msg__KeyFrame__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  rpgo__msg__KeyFrame * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(rpgo__msg__KeyFrame)) {
      return false;
    }
    data = (rpgo__msg__KeyFrame *)allocator.zero_allocate(size, sizeof(rpgo__msg__KeyFrame), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = rpgo__msg__KeyFrame__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        rpgo__msg__KeyFrame__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
rpgo__msg__KeyFrame__Sequence__fini(rpgo__msg__KeyFrame__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      rpgo__msg__KeyFrame__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

rpgo__msg__KeyFrame__Sequence *
rpgo__msg__KeyFrame__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  rpgo__msg__KeyFrame__Sequence * array = (rpgo__msg__KeyFrame__Sequence *)allocator.allocate(sizeof(rpgo__msg__KeyFrame__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = rpgo__msg__KeyFrame__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
rpgo__msg__KeyFrame__Sequence__destroy(rpgo__msg__KeyFrame__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    rpgo__msg__KeyFrame__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
rpgo__msg__KeyFrame__Sequence__are_equal(const rpgo__msg__KeyFrame__Sequence * lhs, const rpgo__msg__KeyFrame__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!rpgo__msg__KeyFrame__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
rpgo__msg__KeyFrame__Sequence__copy(
  const rpgo__msg__KeyFrame__Sequence * input,
  rpgo__msg__KeyFrame__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(rpgo__msg__KeyFrame)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(rpgo__msg__KeyFrame);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    rpgo__msg__KeyFrame * data =
      (rpgo__msg__KeyFrame *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!rpgo__msg__KeyFrame__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          rpgo__msg__KeyFrame__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!rpgo__msg__KeyFrame__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
