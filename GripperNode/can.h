#ifndef CAN_H
#define CAN_H

#include <stdint.h>

// Shared CAN protocol between the gripper node (ESP32-S3) and the STM32
// arm controller. No platform-specific includes on purpose — drop this
// file into both projects as-is.
//
// v2: MotionCommand now carries ABSOLUTE step targets (not deltas).
//     Added ID_POSITION_FB for closed-loop position acknowledgment.

namespace CanProtocol {

    // --- 11-bit standard identifiers ---
    constexpr uint32_t ID_ESTOP_SET   = 0x01;  // DLC ignored, any frame triggers e-stop
    constexpr uint32_t ID_ESTOP_CLEAR = 0x02;  // DLC ignored, any frame clears e-stop
    constexpr uint32_t ID_MOTION_CMD  = 0x123; // DLC 4, absolute step targets (STM32 → ESP32)
    constexpr uint32_t ID_POSITION_FB = 0x124; // DLC 4, actual step positions  (ESP32 → STM32)

    constexpr uint8_t MOTION_CMD_DLC  = 4;
    constexpr uint8_t POSITION_FB_DLC = 4;

    // Wire layout (little-endian): [m1_lo, m1_hi, m2_lo, m2_hi]
    // For ID_MOTION_CMD:  m1/m2 = absolute step targets for each jaw stepper
    // For ID_POSITION_FB: m1/m2 = actual current step positions of each jaw
    struct MotionCommand {
        int16_t m1;
        int16_t m2;
    };

    // Position feedback uses the same wire layout as MotionCommand
    using PositionFeedback = MotionCommand;

    inline void pack(const MotionCommand& cmd, uint8_t* data) {
        data[0] = static_cast<uint8_t>(cmd.m1 & 0xFF);
        data[1] = static_cast<uint8_t>((cmd.m1 >> 8) & 0xFF);
        data[2] = static_cast<uint8_t>(cmd.m2 & 0xFF);
        data[3] = static_cast<uint8_t>((cmd.m2 >> 8) & 0xFF);
    }

    inline MotionCommand unpack(const uint8_t* data) {
        MotionCommand cmd;
        cmd.m1 = static_cast<int16_t>(static_cast<uint16_t>(data[0]) |
                                       (static_cast<uint16_t>(data[1]) << 8));
        cmd.m2 = static_cast<int16_t>(static_cast<uint16_t>(data[2]) |
                                       (static_cast<uint16_t>(data[3]) << 8));
        return cmd;
    }

} // namespace CanProtocol

#endif // CAN_H
