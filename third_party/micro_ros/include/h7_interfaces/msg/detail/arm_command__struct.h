// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from h7_interfaces:msg/ArmCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "h7_interfaces/msg/arm_command.h"


#ifndef H7_INTERFACES__MSG__DETAIL__ARM_COMMAND__STRUCT_H_
#define H7_INTERFACES__MSG__DETAIL__ARM_COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

/// Struct defined in msg/ArmCommand in the package h7_interfaces.
/**
  * bit0: 更新j1, bit1: 更新j2, bit2: 更新j3
 */
typedef struct h7_interfaces__msg__ArmCommand
{
  uint8_t joint_mask;
  uint8_t reserved[3];
  float j1_torque;
  float j2_pos;
  float j2_vel;
  float j2_kp;
  float j2_kd;
  float j2_torque;
  float j3_pos;
  float j3_vel;
  float j3_kp;
  float j3_kd;
  float j3_torque;
} h7_interfaces__msg__ArmCommand;

// Struct for a sequence of h7_interfaces__msg__ArmCommand.
typedef struct h7_interfaces__msg__ArmCommand__Sequence
{
  h7_interfaces__msg__ArmCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} h7_interfaces__msg__ArmCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // H7_INTERFACES__MSG__DETAIL__ARM_COMMAND__STRUCT_H_
