// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from h7_interfaces:msg/LaserRange.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "h7_interfaces/msg/laser_range.h"


#ifndef H7_INTERFACES__MSG__DETAIL__LASER_RANGE__STRUCT_H_
#define H7_INTERFACES__MSG__DETAIL__LASER_RANGE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

/// Constant 'FRONT'.
enum
{
  h7_interfaces__msg__LaserRange__FRONT = 0
};

/// Constant 'BACK'.
enum
{
  h7_interfaces__msg__LaserRange__BACK = 1
};

/// Constant 'LEFT'.
enum
{
  h7_interfaces__msg__LaserRange__LEFT = 2
};

/// Constant 'RIGHT'.
enum
{
  h7_interfaces__msg__LaserRange__RIGHT = 3
};

/// Struct defined in msg/LaserRange in the package h7_interfaces.
typedef struct h7_interfaces__msg__LaserRange
{
  uint32_t stamp_ms;
  uint8_t online_mask;
  uint8_t updated_mask;
  uint8_t fault_mask;
  uint8_t active_count;
  uint32_t distance_mm[4];
} h7_interfaces__msg__LaserRange;

// Struct for a sequence of h7_interfaces__msg__LaserRange.
typedef struct h7_interfaces__msg__LaserRange__Sequence
{
  h7_interfaces__msg__LaserRange * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} h7_interfaces__msg__LaserRange__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // H7_INTERFACES__MSG__DETAIL__LASER_RANGE__STRUCT_H_
