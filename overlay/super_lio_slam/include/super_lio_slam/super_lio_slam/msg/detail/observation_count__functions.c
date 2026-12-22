// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from super_lio_slam:msg/ObservationCount.idl
// generated code does not contain a copyright notice
#include "super_lio_slam/msg/detail/observation_count__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"

bool
super_lio_slam__msg__ObservationCount__init(super_lio_slam__msg__ObservationCount * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    super_lio_slam__msg__ObservationCount__fini(msg);
    return false;
  }
  // scan_id
  // iteration
  // input_points
  // observation_count
  return true;
}

void
super_lio_slam__msg__ObservationCount__fini(super_lio_slam__msg__ObservationCount * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // scan_id
  // iteration
  // input_points
  // observation_count
}

bool
super_lio_slam__msg__ObservationCount__are_equal(const super_lio_slam__msg__ObservationCount * lhs, const super_lio_slam__msg__ObservationCount * rhs)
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
  // scan_id
  if (lhs->scan_id != rhs->scan_id) {
    return false;
  }
  // iteration
  if (lhs->iteration != rhs->iteration) {
    return false;
  }
  // input_points
  if (lhs->input_points != rhs->input_points) {
    return false;
  }
  // observation_count
  if (lhs->observation_count != rhs->observation_count) {
    return false;
  }
  return true;
}

bool
super_lio_slam__msg__ObservationCount__copy(
  const super_lio_slam__msg__ObservationCount * input,
  super_lio_slam__msg__ObservationCount * output)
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
  // scan_id
  output->scan_id = input->scan_id;
  // iteration
  output->iteration = input->iteration;
  // input_points
  output->input_points = input->input_points;
  // observation_count
  output->observation_count = input->observation_count;
  return true;
}

super_lio_slam__msg__ObservationCount *
super_lio_slam__msg__ObservationCount__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  super_lio_slam__msg__ObservationCount * msg = (super_lio_slam__msg__ObservationCount *)allocator.allocate(sizeof(super_lio_slam__msg__ObservationCount), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(super_lio_slam__msg__ObservationCount));
  bool success = super_lio_slam__msg__ObservationCount__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
super_lio_slam__msg__ObservationCount__destroy(super_lio_slam__msg__ObservationCount * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    super_lio_slam__msg__ObservationCount__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
super_lio_slam__msg__ObservationCount__Sequence__init(super_lio_slam__msg__ObservationCount__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  super_lio_slam__msg__ObservationCount * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(super_lio_slam__msg__ObservationCount)) {
      return false;
    }
    data = (super_lio_slam__msg__ObservationCount *)allocator.zero_allocate(size, sizeof(super_lio_slam__msg__ObservationCount), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = super_lio_slam__msg__ObservationCount__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        super_lio_slam__msg__ObservationCount__fini(&data[i - 1]);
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
super_lio_slam__msg__ObservationCount__Sequence__fini(super_lio_slam__msg__ObservationCount__Sequence * array)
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
      super_lio_slam__msg__ObservationCount__fini(&array->data[i]);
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

super_lio_slam__msg__ObservationCount__Sequence *
super_lio_slam__msg__ObservationCount__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  super_lio_slam__msg__ObservationCount__Sequence * array = (super_lio_slam__msg__ObservationCount__Sequence *)allocator.allocate(sizeof(super_lio_slam__msg__ObservationCount__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = super_lio_slam__msg__ObservationCount__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
super_lio_slam__msg__ObservationCount__Sequence__destroy(super_lio_slam__msg__ObservationCount__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    super_lio_slam__msg__ObservationCount__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
super_lio_slam__msg__ObservationCount__Sequence__are_equal(const super_lio_slam__msg__ObservationCount__Sequence * lhs, const super_lio_slam__msg__ObservationCount__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!super_lio_slam__msg__ObservationCount__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
super_lio_slam__msg__ObservationCount__Sequence__copy(
  const super_lio_slam__msg__ObservationCount__Sequence * input,
  super_lio_slam__msg__ObservationCount__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(super_lio_slam__msg__ObservationCount)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(super_lio_slam__msg__ObservationCount);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    super_lio_slam__msg__ObservationCount * data =
      (super_lio_slam__msg__ObservationCount *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!super_lio_slam__msg__ObservationCount__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          super_lio_slam__msg__ObservationCount__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!super_lio_slam__msg__ObservationCount__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
