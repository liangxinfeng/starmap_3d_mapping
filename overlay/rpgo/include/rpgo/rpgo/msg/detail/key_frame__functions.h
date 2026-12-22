// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from rpgo:msg/KeyFrame.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "rpgo/msg/key_frame.h"


#ifndef RPGO__MSG__DETAIL__KEY_FRAME__FUNCTIONS_H_
#define RPGO__MSG__DETAIL__KEY_FRAME__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/action_type_support_struct.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/service_type_support_struct.h"
#include "rosidl_runtime_c/type_description/type_description__struct.h"
#include "rosidl_runtime_c/type_description/type_source__struct.h"
#include "rosidl_runtime_c/type_hash.h"
#include "rosidl_runtime_c/visibility_control.h"
#include "rpgo/msg/rosidl_generator_c__visibility_control.h"

#include "rpgo/msg/detail/key_frame__struct.h"

/// Initialize msg/KeyFrame message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * rpgo__msg__KeyFrame
 * )) before or use
 * rpgo__msg__KeyFrame__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
bool
rpgo__msg__KeyFrame__init(rpgo__msg__KeyFrame * msg);

/// Finalize msg/KeyFrame message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
void
rpgo__msg__KeyFrame__fini(rpgo__msg__KeyFrame * msg);

/// Create msg/KeyFrame message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * rpgo__msg__KeyFrame__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
rpgo__msg__KeyFrame *
rpgo__msg__KeyFrame__create(void);

/// Destroy msg/KeyFrame message.
/**
 * It calls
 * rpgo__msg__KeyFrame__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
void
rpgo__msg__KeyFrame__destroy(rpgo__msg__KeyFrame * msg);

/// Check for msg/KeyFrame message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
bool
rpgo__msg__KeyFrame__are_equal(const rpgo__msg__KeyFrame * lhs, const rpgo__msg__KeyFrame * rhs);

/// Copy a msg/KeyFrame message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
bool
rpgo__msg__KeyFrame__copy(
  const rpgo__msg__KeyFrame * input,
  rpgo__msg__KeyFrame * output);

/// Retrieve pointer to the hash of the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_rpgo
const rosidl_type_hash_t *
rpgo__msg__KeyFrame__get_type_hash(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_rpgo
const rosidl_runtime_c__type_description__TypeDescription *
rpgo__msg__KeyFrame__get_type_description(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the single raw source text that defined this type.
ROSIDL_GENERATOR_C_PUBLIC_rpgo
const rosidl_runtime_c__type_description__TypeSource *
rpgo__msg__KeyFrame__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the recursive raw sources that defined the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_rpgo
const rosidl_runtime_c__type_description__TypeSource__Sequence *
rpgo__msg__KeyFrame__get_type_description_sources(
  const rosidl_message_type_support_t * type_support);

/// Initialize array of msg/KeyFrame messages.
/**
 * It allocates the memory for the number of elements and calls
 * rpgo__msg__KeyFrame__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
bool
rpgo__msg__KeyFrame__Sequence__init(rpgo__msg__KeyFrame__Sequence * array, size_t size);

/// Finalize array of msg/KeyFrame messages.
/**
 * It calls
 * rpgo__msg__KeyFrame__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
void
rpgo__msg__KeyFrame__Sequence__fini(rpgo__msg__KeyFrame__Sequence * array);

/// Create array of msg/KeyFrame messages.
/**
 * It allocates the memory for the array and calls
 * rpgo__msg__KeyFrame__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
rpgo__msg__KeyFrame__Sequence *
rpgo__msg__KeyFrame__Sequence__create(size_t size);

/// Destroy array of msg/KeyFrame messages.
/**
 * It calls
 * rpgo__msg__KeyFrame__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
void
rpgo__msg__KeyFrame__Sequence__destroy(rpgo__msg__KeyFrame__Sequence * array);

/// Check for msg/KeyFrame message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
bool
rpgo__msg__KeyFrame__Sequence__are_equal(const rpgo__msg__KeyFrame__Sequence * lhs, const rpgo__msg__KeyFrame__Sequence * rhs);

/// Copy an array of msg/KeyFrame messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_rpgo
bool
rpgo__msg__KeyFrame__Sequence__copy(
  const rpgo__msg__KeyFrame__Sequence * input,
  rpgo__msg__KeyFrame__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // RPGO__MSG__DETAIL__KEY_FRAME__FUNCTIONS_H_
