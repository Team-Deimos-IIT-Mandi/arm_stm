#ifndef ARM_PROTOCOL_H
#define ARM_PROTOCOL_H
/* Single source of truth for the RPi5 <-> STM32 arm wire protocol.
 * Compiles as C11 and C++. A byte-identical copy MUST live at
 * stm32_patch/Stmside/Core/Inc/arm_protocol.h (CMake compare_files guard).
 *
 * v2: added joint index 6 (gripper). BREAKING FRAME SIZE CHANGE from v1 --
 * the ROS2 side and the STM32 side must be rebuilt and deployed together. */
#include <stdint.h>
#include <stddef.h>

#define ARM_PROTOCOL_VERSION 2u

/* Command headers occupy hdr[0]; hdr[1] is always 'T'. */
#define ARM_CMD_SETPOINT 'S'  /* motor_cmd = milli-degrees per joint (gripper = raw steps) */
#define ARM_CMD_PWM      'P'  /* motor_cmd = signed PWM (-255..255) per joint        */
#define ARM_CMD_GAINS    'K'  /* [0]=joint idx, [1]=Kp*1000, [2]=Ki*1000, [3]=Kd*1000 */
#define ARM_CMD_DEBUG    'D'  /* request raw-sensor feedback mode                    */
#define ARM_CMD_RESET    'R'

#define ARM_FLAGS_ESTOP         (1u << 0)  /* CMD */
#define ARM_FLAGS_PITCH_FROZEN  (1u << 0)  /* FB  */
#define ARM_FLAGS_Z_COLLISION   (1u << 1)  /* FB  */
#define ARM_FLAGS_GRIPPER_OPEN_LOOP (1u << 2)  /* FB - always set: motor_pos[ARM_GRIPPER_IDX]
                                                 * is a commanded-target echo, not a measurement.
                                                 * No sensor exists on that joint. */

#define ARM_MOTOR_FAULT_SENTINEL 999999

/* Index into motor_cmd[]/motor_pos[]/motor_vel[] for the CAN-driven gripper.
 * Deliberately NOT one of RobotConfig.h's JOINT_* (0-5) -- those index the
 * closed-loop encoder+PWM joints[]/enc_joints[] arrays and stay untouched.
 * The gripper is open-loop (no PID, no encoder) and lives in its own path. */
#define ARM_GRIPPER_IDX 6

typedef struct __attribute__((packed)) {
  char     hdr[2];        /* hdr[0]=ARM_CMD_*, hdr[1]='T'         */
  int32_t  motor_cmd[7];  /* M1,M2,M3,Pitch,Roll,Z,Gripper        */
  uint8_t  flags;         /* bit0 = ESTOP                        */
  uint8_t  version;       /* == ARM_PROTOCOL_VERSION             */
  uint16_t crc;           /* CRC-16/CCITT-FALSE over bytes 0..31 */
  char     footer;        /* '\n'                                */
} ArmCmdFrame;

typedef struct __attribute__((packed)) {
  char     hdr[2];        /* 'F','B'                                        */
  int32_t  motor_pos[7];  /* milli-deg (999999 = fault); gripper = raw steps, commanded-echo */
  int32_t  motor_vel[7];  /* milli-deg/s; gripper always 0 (no sensor)      */
  uint8_t  flags;         /* bit0=pitch_frozen, bit1=z_collision, bit2=gripper_open_loop */
  uint8_t  version;       /* == ARM_PROTOCOL_VERSION             */
  uint16_t crc;           /* CRC-16/CCITT-FALSE over bytes 0..59 */
} ArmFeedbackFrame;

#define ARM_CMD_CRC_LEN 32   /* offsetof(ArmCmdFrame, crc)      */
#define ARM_FB_CRC_LEN  60   /* offsetof(ArmFeedbackFrame, crc) */

#if defined(__cplusplus)
#define ARM_STATIC_ASSERT(c, m) static_assert(c, m)
#else
#define ARM_STATIC_ASSERT(c, m) _Static_assert(c, m)
#endif
ARM_STATIC_ASSERT(sizeof(ArmCmdFrame) == 35, "ArmCmdFrame must be 35 bytes");
ARM_STATIC_ASSERT(sizeof(ArmFeedbackFrame) == 62, "ArmFeedbackFrame must be 62 bytes");

/* CRC-16/CCITT-FALSE. Single shared impl so ROS2 and firmware cannot diverge.
 * check("123456789") == 0x29B1. */
static inline uint16_t arm_crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                           : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

#endif /* ARM_PROTOCOL_H */
