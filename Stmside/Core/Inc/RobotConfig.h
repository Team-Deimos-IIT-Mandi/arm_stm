#ifndef ROBOTCONFIG_H
#define ROBOTCONFIG_H

// =============================================================================
//  ROBOT ARM CONFIGURATION - 6 ENCODERS PRODUCTION RELEASE
// =============================================================================

#define ENC_RESOLUTION_STEPS 4096.0f
#define ENC_HALF_SCALE (ENC_RESOLUTION_STEPS / 2.0f) // 2048.0f
#define DEG_PER_REV 360.0f
#define ENC_RESOLUTION_STEPS_INT 4096
#define ENC_HALF_SCALE_INT 2048
// Joint Index Mapping
constexpr int JOINT_M1 = 0;
constexpr int JOINT_M2 = 1;
constexpr int JOINT_M3 = 2;
constexpr int JOINT_PITCH = 3;
constexpr int JOINT_ROLL = 4;
constexpr int JOINT_Z = 5;

typedef enum
{
    J_DISABLED,
    J_ENC_CONT,
    J_ENC_WRAP,
    J_ENC_LINEAR
} JointKind;

// Configuration parameters for each physical joint
// 1. kind: sensor behavior type (J_DISABLED, J_ENC_CONT [multi-turn], J_ENC_WRAP [wrap-around], J_ENC_LINEAR)
// 2. allowed: whether this joint is enabled in the control loop
// 3. home_offset: raw encoder count representing 0 degrees
// 4. mux_channel: physical TCA9548A multiplexer channel number
// 5. output_sign: directional scaling (+1 or -1) for reported/commanded output angles
// 6. motor_sign: polarity multiplier (+1 or -1) for PWM drive direction
// 7. sensor_sign: encoder count direction multiplier (+1 or -1)
// 8. deg_min: minimum physical travel limit in output-shaft degrees
// 9. deg_max: maximum physical travel limit in output-shaft degrees
// 10. gear_ratio: mechanical reduction ratio from motor/encoder to output link
typedef struct
{
    JointKind kind;
    bool allowed;
    int home_offset;
    int mux_channel;
    int output_sign;        // sign of the REPORTED/COMMANDED output angle
    int motor_sign;         // PWM drive polarity
    int sensor_sign;        // encoder count direction
    float deg_min, deg_max; // output-shaft travel limits, degrees
    float gear_ratio;
    int raw_min; // For linear mapping: raw count at deg_min
    int raw_max; // For linear mapping: raw count at deg_max
} JointCfg;

constexpr JointCfg joints[6] = {
    /* 0 M1/J2  */ {J_ENC_LINEAR, true, 1000, 0, 1, 1, -1, -31.0f, 31.0f, 1.0f, 2320, 1690},  // M1 closed loop encoder(Home offset not used here)
    /* 1 M2/J3  */ {J_ENC_LINEAR, true, 1000, 1, 1, -1, +1, -23.0f, 23.0f, 1.0f, 1510, 2020}, // M2 closed loop encoder(Home offset not used here)
    /* 2 M3/J4  */ {J_ENC_LINEAR, true, 110, 2, +1, -1, +1, -180.0f, 180.0f, 2.0f, 0, 0},
    /* 3 Pitch  */ {J_ENC_LINEAR, true, 1596, 3, 1, 1, -1, -80.0f, 80.0f, 1.0f, 0, 0},
    /* 4 Roll   */ {J_ENC_WRAP, true, 733, 4, 1, -1, -1, -180.0f, 180.0f, 1.0f, 0, 0},
    /* 5 Z/J1   */ {J_ENC_LINEAR, true, 710, 5, +1, 1, 1, -120.0f, 120.0f, 1.0f, 0, 0},
};

static_assert(sizeof(joints) / sizeof(joints[0]) == 6, "joints[] must have 6 slots");

// =============================================================================
//  PITCH SPECIFIC PARAMETERS
// =============================================================================
// Physically unreachable raw encoder deadzone (range where arm cannot travel)
// Raw travel path is raw 472 (home) -> 0 -> 4095 -> 2753 (max extension)
constexpr int PITCH_RAW_DEADZONE_START = 472; // True home boundary
constexpr int PITCH_RAW_DEADZONE_END = 2753;  // Max extension boundary

// Pitch Zero-Crossing configuration:
// - Set to true if the physical travel path crosses the 0/4095 boundary (Case A: 472 -> 0 -> 2753).
//   In this case, the unreachable deadzone is between the limits (START < raw < END).
// - Set to false if the physical travel path is continuous inside the limits (Case B: e.g. 500 -> 2800).
//   In this case, the unreachable deadzone wraps through 0 (raw < START || raw > END).
constexpr bool PITCH_VALID_CROSSES_ZERO = true;

constexpr int PITCH_TOTAL_TRAVEL_STEPS = 1815; // Total steps from home to max extension
constexpr float PITCH_RANGE_DEG = 160.0f;      // Total travel range in degrees
constexpr float ROLL_RANGE_DEG = DEG_PER_REV;

// Pitch physical home (0 degrees on slider) in corrected steps
// Centered in the middle of ROM (between physical limits 1157 and 2972)
constexpr int PITCH_HOME_STEPS = 2064;

// Pitch freeze tolerance (~5 degrees)
constexpr int PITCH_FREEZE_TOLERANCE = 57;

// Z-Axis docking limits and parameters
constexpr float ZA_NORMAL_LIMIT_DEG = 60.0f;
constexpr float ZA_DOCKING_SCALE = 0.25f;
constexpr float ZA_PID_OUTPUT_MAX = 127.0f;

// I2C Multiplexer Wiring (Legacy placeholder, no longer used)

// =============================================================================
//  CONTROLLER MODE SELECTOR
// =============================================================================
// Per-joint controller type. Compile-time for now; runtime-switchable later.
typedef enum
{
    CTRL_PID = 0,
    CTRL_ADRC = 1
} CtrlMode;
constexpr CtrlMode JOINT_CTRL_MODE[6] = {
    CTRL_PID,  // 0: M1
    CTRL_PID,  // 1: M2
    CTRL_ADRC, // 2: M3     ← ADRC applied
    CTRL_ADRC, // 3: Pitch
    CTRL_ADRC, // 4: Roll
    CTRL_PID   // 5: Z-Axis
};

// =============================================================================
//  PID TUNING
// =============================================================================
// Joint index mapping: { 0:M1, 1:M2, 2:M3, 3:Pitch, 4:Roll, 5:Z-Axis }
constexpr float Kp_enc[6] = {4.0f, 4.0f, 1.2f, 1.538f, 1.250f, 1.0f};
constexpr float Ki_enc[6] = {2.0f, 2.0f, 1.8f, 0.02f, 0.02f, 2.0f};
constexpr float Kd_enc[6] = {0.05f, 0.05f, 0.08f, 0.05f, 0.05f, 0.35f};
constexpr float Deadzone_enc[6] = {1.0f, 1.0f, 10.0f, 1.0f, 0.2f, 2.0f}; // Target deadband in degrees

// =============================================================================
//  ADRC TUNING (only used for joints where JOINT_CTRL_MODE == CTRL_ADRC)
// =============================================================================
// b0: approximate plant input gain (from step-response fitting)
// wo: observer bandwidth (ESO speed; rule of thumb: 3–5× wc)
// wc: controller bandwidth (closed-loop speed)
// Starting values — to be refined by offline model fit from step response data
constexpr float ADRC_b0[6] = {0.0f, 0.0f, 10.0f, 7.5f, 7.1f, 0.0f};
constexpr float ADRC_wo[6] = {0.0f, 0.0f, 8.0f, 8.0f, 8.0f, 0.0f};
constexpr float ADRC_wc[6] = {0.0f, 0.0f, 2.5f, 2.5f, 2.5f, 0.0f};

// PID Constraints / Physical Protection
constexpr float PID_OUTPUT_MAX = 255.0f;
constexpr float INTEGRAL_MAX = 100.0f;
constexpr float ERROR_DEADZONE = 1.0f;
constexpr int MAX_SENSOR_FAILS = 10;
constexpr float MAX_SLEW_RATE = 40.0f;

// Direction Signs (+1 or -1)
constexpr int WRIST_MOTOR_A_SIGN = -1;
constexpr int WRIST_MOTOR_B_SIGN = -1;
// PID dead band
constexpr float PID_DEADBAND = 10.0f;
// Multi-turn wrap tracking constraints (Steps)
constexpr float M3_CONT_LIMIT = 8192.0f;
constexpr float M3_CONT_SOFT_ZONE = 400.0f;

constexpr float ZA_CONT_LIMIT = 8192.0f;
constexpr float ZA_CONT_SOFT_ZONE = 400.0f;

// =============================================================================
//  TRAPEZOIDAL MOTION PROFILE
// =============================================================================
constexpr float ZA_PROF_MAX_VEL = 25.0f;
constexpr float ZA_PROF_MAX_ACCEL = 0.5f;

constexpr float M3_PROF_MAX_VEL = 150.0f;
constexpr float M3_PROF_MAX_ACCEL = 8.0f;

// =============================================================================
//  COMPILE-TIME LIMIT CALCULATIONS
// =============================================================================
constexpr int calculatePosMin(int idx)
{
    if (idx == JOINT_M1 || idx == JOINT_M2)
    {
        return joints[idx].raw_min < joints[idx].raw_max ? joints[idx].raw_min : joints[idx].raw_max;
    }
    else if (idx == JOINT_PITCH)
    {
        // Home steps minus half of total travel steps, plus freeze tolerance buffer (e.g. 2064 - 907 + 57 = 1214)
        return PITCH_HOME_STEPS - (PITCH_TOTAL_TRAVEL_STEPS / 2) + PITCH_FREEZE_TOLERANCE;
    }
    else
    {
        return 0; // M3, Roll, Z use raw [0, 4096] single-turn boundaries
    }
}

constexpr int calculatePosMax(int idx)
{
    if (idx == JOINT_M1 || idx == JOINT_M2)
    {
        return joints[idx].raw_min > joints[idx].raw_max ? joints[idx].raw_min : joints[idx].raw_max;
    }
    else if (idx == JOINT_PITCH)
    {
        // Home steps plus half of total travel steps, minus freeze tolerance buffer (e.g. 2064 + 907 - 57 = 2914)
        return PITCH_HOME_STEPS + (PITCH_TOTAL_TRAVEL_STEPS / 2) - PITCH_FREEZE_TOLERANCE;
    }
    else
    {
        return ENC_RESOLUTION_STEPS_INT; // M3, Roll, Z use raw [0, 4096] single-turn boundaries
    }
}

// Hard Encoder Limits (corrected encoder steps computed at compile-time)
constexpr int POS_MIN[6] = {
    calculatePosMin(0), calculatePosMin(1), calculatePosMin(2),
    calculatePosMin(3), calculatePosMin(4), calculatePosMin(5)};

constexpr int POS_MAX[6] = {
    calculatePosMax(0), calculatePosMax(1), calculatePosMax(2),
    calculatePosMax(3), calculatePosMax(4), calculatePosMax(5)};

#endif // ROBOTCONFIG_H
