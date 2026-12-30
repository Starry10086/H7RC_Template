// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from h7_interfaces:msg/MotorState.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "h7_interfaces/msg/motor_state.h"


#ifndef H7_INTERFACES__MSG__DETAIL__MOTOR_STATE__STRUCT_H_
#define H7_INTERFACES__MSG__DETAIL__MOTOR_STATE__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

/// Constant 'LEFT_FRONT'.
enum
{
  h7_interfaces__msg__MotorState__LEFT_FRONT = 0
};

/// Constant 'RIGHT_FRONT'.
enum
{
  h7_interfaces__msg__MotorState__RIGHT_FRONT = 1
};

/// Constant 'RIGHT_BACK'.
enum
{
  h7_interfaces__msg__MotorState__RIGHT_BACK = 2
};

/// Constant 'LEFT_BACK'.
enum
{
  h7_interfaces__msg__MotorState__LEFT_BACK = 3
};

/// Constant 'JOINT_1'.
enum
{
  h7_interfaces__msg__MotorState__JOINT_1 = 4
};

/// Constant 'JOINT_2'.
enum
{
  h7_interfaces__msg__MotorState__JOINT_2 = 5
};

/// Constant 'JOINT_3'.
enum
{
  h7_interfaces__msg__MotorState__JOINT_3 = 6
};

/// Struct defined in msg/MotorState in the package h7_interfaces.
typedef struct h7_interfaces__msg__MotorState
{
  uint32_t stamp_ms;
  uint8_t online_mask;
  uint8_t fault_mask;
  uint8_t reserved[2];
  float pos[7];
  float vel[7];
  float torque[7];
} h7_interfaces__msg__MotorState;

// Struct for a sequence of h7_interfaces__msg__MotorState.
typedef struct h7_interfaces__msg__MotorState__Sequence
{
  h7_interfaces__msg__MotorState * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} h7_interfaces__msg__MotorState__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // H7_INTERFACES__MSG__DETAIL__MOTOR_STATE__STRUCT_H_
