//set led is for comms 12 and 14 



//Includes
#include "RobotCore.h"
#include "cmsis_os2.h"
#include "main.h"
#include <string.h>
#include <stdlib.h>
#include "RobotConfig.h"
#include "can.h"   // shared STM32<->ESP32-S3 gripper CAN protocol

extern UART_HandleTypeDef huart4;
extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern CAN_HandleTypeDef hcan1;

// =============================================================================
//  UART DMA CACHE & PACKETS
// =============================================================================
#define RX_BUF_SIZE 128
uint8_t rx_buffer[RX_BUF_SIZE];
#define USB_RX_BUF_SIZE 512
uint8_t usb_rx_buffer[USB_RX_BUF_SIZE];
volatile uint32_t usb_rx_head = 0;
uint32_t usb_rx_tail = 0;

extern "C" uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len);

void RobotCore_USB_Receive_Callback(uint8_t* buf, uint32_t len) {
    for (uint32_t i = 0; i < len; i++) {
        usb_rx_buffer[usb_rx_head] = buf[i];
        usb_rx_head = (usb_rx_head + 1) % USB_RX_BUF_SIZE;
    }
}
uint32_t rx_tail = 0;

ArmCmdFrame       current_cmd;
ArmFeedbackFrame  current_fb;

uint32_t last_valid_cmd_time = 0;
bool comms_ok = false;
#define COMMS_TIMEOUT_MS 2000
volatile bool system_initialized = false;

// =============================================================================
//  GRIPPER (CAN, absolute positioning with position feedback)
//  Kept deliberately outside joints[]/enc_joints[]/joint_states[6]: those
//  arrays and every loop over them (i<6) are built around encoder+PWM
//  joints and stay untouched. The gripper is index ARM_GRIPPER_IDX (6) in
//  the wire-protocol arrays only.
// =============================================================================
int32_t gripper_last_sent = 0;   // last absolute step target sent over CAN
int32_t gripper_actual_m1 = 0;   // actual position received from ESP32 feedback
int32_t gripper_actual_m2 = 0;   // actual position received from ESP32 feedback
bool    gripper_fb_received = false; // true once we've gotten at least one CAN feedback
bool    gripper_estop = false;


typedef struct {
    TIM_HandleTypeDef* htim;
    uint32_t channel;
    GPIO_TypeDef* dirPort;
    uint16_t dirPin;
} I2CJoint;

I2CJoint enc_joints[6] = {
    {NULL, 0, NULL, 0}, // M1
    {NULL, 0, NULL, 0}, // M2
    {NULL, 0, NULL, 0}, // M3
    {NULL, 0, NULL, 0}, // Pitch
    {NULL, 0, NULL, 0}, // Roll
    {NULL, 0, NULL, 0}  // Z
};

float wrapError(float error);
float wrapValue(float val);
float applyDeadzone(float error, float deadzone);
// =============================================================================
// PID Controller
// =============================================================================
class PIDController {
public:
    PIDController() = default;

    void init(float kp, float ki, float kd, float max_out, float integral_max, float deadzone) {
        kp_ = kp;
        ki_ = ki;
        kd_ = kd;
        max_output_ = max_out;
        integral_max_ = integral_max;
        deadzone_ = deadzone;
        integral_ = 0.0f;
        prev_pos_ = 0.0f;
        output_ = 0.0f;
    }

    void setGains(float kp, float ki, float kd) {
        kp_ = kp;
        ki_ = ki;
        kd_ = kd;
    }

    float update(float cmd, float pos, float dt, bool sensor_ok, bool is_wrap) {
        float error = cmd - pos;
        if (is_wrap) {
            error = wrapError(error);
        }
        float error_dz = applyDeadzone(error, deadzone_);
        float p_term = kp_ * error_dz;

        // Anti-windup
        if (fabsf(output_) < max_output_) {
            integral_ += error_dz * dt;
            if (integral_ > integral_max_) integral_ = integral_max_;
            if (integral_ < -integral_max_) integral_ = -integral_max_;
        }

        if (fabsf(error_dz) < 0.1f) {
            integral_ = 0.0f;
        }

        float d_term = 0.0f;
        if (sensor_ok) {
            float pos_diff = pos - prev_pos_;
            if (is_wrap) {
                pos_diff = wrapError(pos_diff);
            }
            d_term = kd_ * (pos_diff / dt);
            prev_pos_ = pos;
        }

        output_ = p_term + (ki_ * integral_) - d_term;
        if (output_ > max_output_) output_ = max_output_;
        if (output_ < -max_output_) output_ = -max_output_;

        return output_;
    }

    void resetIntegral() {
        integral_ = 0.0f;
    }

    float getIntegral() const { return integral_; }
    float getOutput() const { return output_; }
    void setOutput(float out) { output_ = out; }
    void setPrevPos(float pos) { prev_pos_ = pos; }

private:
    float kp_ = 0.0f;
    float ki_ = 0.0f;
    float kd_ = 0.0f;
    float max_output_ = 0.0f;
    float integral_max_ = 0.0f;
    float deadzone_ = 0.0f;
    float integral_ = 0.0f;
    float prev_pos_ = 0.0f;
    float output_ = 0.0f;
};
// =============================================================================
// JOINT STATE
// =============================================================================
typedef struct {
    int   index;
    bool  enabled;
    float target_pos;      // Holds linear/wrap target, or continuous target for M3/Z
    float commanded_pos;   // Holds linear/wrap commanded, or continuous cmd for M3/Z
    float current_pos;     // Holds linear/wrap current, or continuous pos for M3/Z
    float fb_prev_pos;     // Previous measured position for feedback velocity
    int   sensor_fail_count;
    bool  sensor_read_ok;
    int   wrap_count;
    int   prev_raw;
    float profile_vel;
    PIDController pid;

    void updatePID(float dt);
} JointState;

JointState joint_states[6] = {
    {JOINT_M1,    false, 0.0f, 0.0f, 0.0f, 0.0f, 0, false, 0, 0, 0.0f, {}},
    {JOINT_M2,    false, 0.0f, 0.0f, 0.0f, 0.0f, 0, false, 0, 0, 0.0f, {}},
    {JOINT_M3,    false, 0.0f, 0.0f, 0.0f, 0.0f, 0, false, 0, 0, 0.0f, {}},
    {JOINT_PITCH, false, 0.0f, 0.0f, 0.0f, 0.0f, 0, false, 0, 0, 0.0f, {}},
    {JOINT_ROLL,  false, 0.0f, 0.0f, 0.0f, 0.0f, 0, false, 0, 0, 0.0f, {}},
    {JOINT_Z,     false, 0.0f, 0.0f, 0.0f, 0.0f, 0, false, 0, 0, 0.0f, {}}
};

struct ProfileParams {
    float max_vel;
    float max_accel;
    float pos_limit;
};

struct SoftLimitParams {
    float limit;
    float soft_zone;
    float docking_threshold_steps; // 0 = no docking scale
    float docking_scale;
};

const ProfileParams M3_PROFILE = { M3_PROF_MAX_VEL, M3_PROF_MAX_ACCEL, M3_CONT_LIMIT };
const ProfileParams ZA_PROFILE = { ZA_PROF_MAX_VEL, ZA_PROF_MAX_ACCEL, ZA_CONT_LIMIT };

const SoftLimitParams M3_LIMITS = {
    M3_CONT_LIMIT,
    M3_CONT_SOFT_ZONE,
    0.0f,
    0.0f
};

const SoftLimitParams ZA_LIMITS = {
    ZA_CONT_LIMIT,
    ZA_CONT_SOFT_ZONE,
    (ZA_NORMAL_LIMIT_DEG * joints[JOINT_Z].gear_ratio / DEG_PER_REV) * ENC_RESOLUTION_STEPS,
    ZA_DOCKING_SCALE
};

float updateTrapezoidalProfile(JointState* js, const ProfileParams* p) {
    float err = js->target_pos - js->commanded_pos;
    float desired_vel = (err > 0) ? p->max_vel : (err < 0) ? -p->max_vel : 0.0f;
    float brake_dist = (js->profile_vel * js->profile_vel) / (2.0f * p->max_accel);
    if (fabsf(err) < brake_dist + 1.0f) {
        desired_vel = copysignf(p->max_vel * (fabsf(err) / (brake_dist + 1.0f)), err);
    }
    float dv = desired_vel - js->profile_vel;
    dv = fmaxf(-p->max_accel, fminf(p->max_accel, dv));
    js->profile_vel += dv;
    if (fabsf(err) < 0.5f) {
        js->profile_vel = 0.0f;
        js->commanded_pos = js->target_pos;
    } else {
        js->commanded_pos += js->profile_vel;
    }
    js->commanded_pos = fmaxf(-p->pos_limit, fminf(p->pos_limit, js->commanded_pos));
    if (fabsf(js->commanded_pos) >= p->pos_limit) js->profile_vel = 0.0f;
    return js->commanded_pos;
}

float updateSlewProfile(JointState* js, float max_slew, float pos_min, float pos_max, bool is_wrap) {
    if (js->enabled) {
        float e = js->target_pos - js->commanded_pos;
        if (is_wrap) {
            e = wrapError(e);
        }
        if (fabsf(e) > max_slew) {
            js->commanded_pos += (e > 0) ? max_slew : -max_slew;
            if (is_wrap) {
                js->commanded_pos = wrapValue(js->commanded_pos);
            }
        } else {
            js->commanded_pos = js->target_pos;
        }
        if (!is_wrap) {
            if (js->commanded_pos < pos_min) js->commanded_pos = pos_min;
            if (js->commanded_pos > pos_max) js->commanded_pos = pos_max;
        }
    } else {
        js->commanded_pos = js->current_pos;
    }
    return js->commanded_pos;
}

float applySoftLimits(float pos, float output, const SoftLimitParams* p, bool* integral_reset) {
    if (pos >= p->limit && output > 0)  { output = 0.0f; *integral_reset = true; }
    if (pos <= -p->limit && output < 0) { output = 0.0f; *integral_reset = true; }
    if (pos > (p->limit - p->soft_zone) && pos < p->limit && output > 0)
        output *= (p->limit - pos) / p->soft_zone;
    if (pos < (-p->limit + p->soft_zone) && pos > -p->limit && output < 0)
        output *= (pos + p->limit) / p->soft_zone;
    if (p->docking_threshold_steps > 0 && fabsf(pos) > p->docking_threshold_steps)
        output *= p->docking_scale;
    return output;
}

void JointState::updatePID(float dt) {
    if (!enabled) {
        pid.resetIntegral();
        pid.setOutput(0.0f);
        return;
    }

    bool is_wrap = (index == JOINT_ROLL);

    float output = pid.update(commanded_pos, current_pos, dt, sensor_read_ok, is_wrap);

    // Joint-specific custom overrides
    if (index == JOINT_M3) {
        bool reset_int = false;
        output = applySoftLimits(current_pos, output, &M3_LIMITS, &reset_int);
        if (reset_int) pid.resetIntegral();
        pid.setOutput(output);
    }
    else if (index == JOINT_Z) {
        bool reset_int = false;
        output = applySoftLimits(current_pos, output, &ZA_LIMITS, &reset_int);
        if (reset_int) pid.resetIntegral();
        pid.setOutput(output);
    }
}

int debug_raw_encoders[6] = {0};
bool pitch_frozen = false;

// =============================================================================
//  HELPER MATH
// =============================================================================
float wrapValue(float val) {
    while (val < 0) val += ENC_RESOLUTION_STEPS;
    while (val >= ENC_RESOLUTION_STEPS) val -= ENC_RESOLUTION_STEPS;
    return val;
}
float wrapError(float error) {
    if (error > ENC_HALF_SCALE) error -= ENC_RESOLUTION_STEPS;
    if (error < -ENC_HALF_SCALE) error += ENC_RESOLUTION_STEPS;
    return error;
}
float applyDeadzone(float error, float deadzone) {
    if (fabsf(error) < deadzone) return 0.0f;
    return (error > 0) ? (error - deadzone) : (error + deadzone);
}
float motorDegToSteps(float motor_deg) { return (motor_deg / DEG_PER_REV) * ENC_RESOLUTION_STEPS; }
float outputToMotorDeg(float output_deg)   { return output_deg * joints[JOINT_M3].gear_ratio; }
float zaOutputToMotorDeg(float output_deg) { return output_deg * joints[JOINT_Z].gear_ratio; }
float pitchDegToSteps(float deg) {
    float steps = (float)PITCH_HOME_STEPS - (deg / PITCH_RANGE_DEG) * (float)(POS_MAX[JOINT_PITCH] - POS_MIN[JOINT_PITCH]);
    if (steps < POS_MIN[JOINT_PITCH]) steps = POS_MIN[JOINT_PITCH];
    if (steps > POS_MAX[JOINT_PITCH]) steps = POS_MAX[JOINT_PITCH];
    return steps;
}
float rollDegToSteps(float deg)    { return (deg / ROLL_RANGE_DEG) * ENC_RESOLUTION_STEPS; }
float m3OutputDegToContSteps(float output_deg) {
    output_deg = (output_deg > joints[JOINT_M3].deg_max) ? joints[JOINT_M3].deg_max : (output_deg < -joints[JOINT_M3].deg_max) ? -joints[JOINT_M3].deg_max : output_deg;
    return motorDegToSteps(outputToMotorDeg(output_deg));
}
float zaOutputDegToContSteps(float output_deg) {
    output_deg = (output_deg > joints[JOINT_Z].deg_max) ? joints[JOINT_Z].deg_max : (output_deg < -joints[JOINT_Z].deg_max) ? -joints[JOINT_Z].deg_max : output_deg;
    return motorDegToSteps(zaOutputToMotorDeg(output_deg));
}
float stepsToMotorDeg(float steps) { return (steps / ENC_RESOLUTION_STEPS) * DEG_PER_REV; }
float motorDegToOutput(float motor_deg)   { return motor_deg / joints[JOINT_M3].gear_ratio; }
float zaMotorDegToOutput(float motor_deg) { return motor_deg / joints[JOINT_Z].gear_ratio; }
float stepsToPitchDeg(float steps) {
    return ((float)PITCH_HOME_STEPS - steps) / (float)(POS_MAX[JOINT_PITCH] - POS_MIN[JOINT_PITCH]) * PITCH_RANGE_DEG;
}
float stepsToRollDeg(float steps) { return (steps / ENC_RESOLUTION_STEPS) * ROLL_RANGE_DEG; }
float stepsToM3OutputDeg(float steps) {
    return motorDegToOutput(stepsToMotorDeg(steps));
}
float stepsToZaOutputDeg(float steps) {
    return zaMotorDegToOutput(stepsToMotorDeg(steps));
}
float stepsToLinearDeg(int idx, float steps) {
    if (idx == JOINT_M1 || idx == JOINT_M2) {
        float raw_min = (float)joints[idx].raw_min;
        float raw_max = (float)joints[idx].raw_max;
        float deg_min = joints[idx].deg_min;
        float deg_max = joints[idx].deg_max;
        if (fabsf(raw_max - raw_min) < 1e-4f) return deg_min;
        return deg_min + (steps - raw_min) / (raw_max - raw_min) * (deg_max - deg_min);
    }
    return (steps - joints[idx].home_offset) / ENC_RESOLUTION_STEPS * DEG_PER_REV;
}
float stepsToLinearDegDelta(int idx, float delta_steps) {
    if (idx == JOINT_M1 || idx == JOINT_M2) {
        float raw_min = (float)joints[idx].raw_min;
        float raw_max = (float)joints[idx].raw_max;
        float deg_min = joints[idx].deg_min;
        float deg_max = joints[idx].deg_max;
        if (fabsf(raw_max - raw_min) < 1e-4f) return 0.0f;
        return delta_steps / (raw_max - raw_min) * (deg_max - deg_min);
    }
    return stepsToMotorDeg(delta_steps);
}
float linearDegToSteps(int idx, float deg) {
    float raw_min = (float)joints[idx].raw_min;
    float raw_max = (float)joints[idx].raw_max;
    float deg_min = joints[idx].deg_min;
    float deg_max = joints[idx].deg_max;
    if (fabsf(deg_max - deg_min) < 1e-4f) return raw_min;
    return raw_min + (deg - deg_min) / (deg_max - deg_min) * (raw_max - raw_min);
}

// =============================================================================
//  HARDWARE I/O WRAPPERS
// =============================================================================
void DriveMotor(TIM_HandleTypeDef* htim, uint32_t channel, GPIO_TypeDef* dirPort, uint16_t dirPin, int pwm_signed) {
    int speed = abs(pwm_signed);
    if (speed > 255) speed = 255;
    
    if (speed < PID_DEADBAND) speed = 0;
    HAL_GPIO_WritePin(dirPort, dirPin, (pwm_signed >= 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(htim, channel, speed);
}

static inline void driveJointOrStop(int idx, float raw_output, float sign) {
    int pwm = joint_states[idx].enabled ? (int)(raw_output * sign) : 0;
    DriveMotor(enc_joints[idx].htim, enc_joints[idx].channel,
               enc_joints[idx].dirPort, enc_joints[idx].dirPin, pwm);
}

// =============================================================================
//  GRIPPER CAN TX
// =============================================================================
static bool CAN_SendFrame(uint32_t std_id, const uint8_t* data, uint8_t dlc) {
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0) {
        // All 3 mailboxes full -- drop rather than block. A stale gripper
        // command is recoverable next tick; stalling this task is not.
        return false;
    }
    CAN_TxHeaderTypeDef tx_header = {0};
    tx_header.StdId = std_id;
    tx_header.IDE   = CAN_ID_STD;
    tx_header.RTR   = CAN_RTR_DATA;
    tx_header.DLC   = dlc;
    uint32_t mailbox;
    return HAL_CAN_AddTxMessage(&hcan1, &tx_header, (uint8_t*)data, &mailbox) == HAL_OK;
}

// Sends an absolute step target for both gripper steppers. jaw_target is
// mirrored onto stepper2 per GRIPPER_JAW_B_SIGN (see RobotConfig.h).
static bool Gripper_SendMotion(int16_t jaw_target) {
    CanProtocol::MotionCommand cmd{ jaw_target, (int16_t)(jaw_target * GRIPPER_JAW_B_SIGN) };
    uint8_t data[4];
    CanProtocol::pack(cmd, data);
    return CAN_SendFrame(CanProtocol::ID_MOTION_CMD, data, CanProtocol::MOTION_CMD_DLC);
}

static bool Gripper_SendEstop(bool set) {
    return CAN_SendFrame(set ? CanProtocol::ID_ESTOP_SET : CanProtocol::ID_ESTOP_CLEAR, nullptr, 0);
}

void RecoverI2C(void) {
    HAL_I2C_DeInit(&hi2c1);

    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    for (int i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 200; d++);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        for (volatile int d = 0; d < 200; d++);
    }

    HAL_I2C_Init(&hi2c1);
}

void tcaSelect(uint8_t channel) {
    if (channel > 7) return;
    uint8_t data = 1 << channel;
    if (HAL_I2C_Master_Transmit(&hi2c1, 0x70 << 1, &data, 1, 10) != HAL_OK) {
        RecoverI2C();
        HAL_I2C_Master_Transmit(&hi2c1, 0x70 << 1, &data, 1, 10);
    }
}

int readEncoderRaw(int joint) {
    tcaSelect(joints[joint].mux_channel);
    uint8_t buf[2] = {0};
    if (HAL_I2C_Mem_Read(&hi2c1, 0x36 << 1, 0x0C, I2C_MEMADD_SIZE_8BIT, buf, 2, 10) == HAL_OK) {
        return (buf[0] << 8) | buf[1];
    }
    RecoverI2C();
    tcaSelect(joints[joint].mux_channel);
    if (HAL_I2C_Mem_Read(&hi2c1, 0x36 << 1, 0x0C, I2C_MEMADD_SIZE_8BIT, buf, 2, 10) == HAL_OK) {
        return (buf[0] << 8) | buf[1];
    }
    return -1;
}

int readEncoder(int joint) {
    int raw = readEncoderRaw(joint);
    debug_raw_encoders[joint] = raw;
    if (raw == -1) return -1;
    if (joint == JOINT_M1 || joint == JOINT_M2) {
        return raw;
    }
    int corrected;
    if (joints[joint].sensor_sign == -1) {
        corrected = joints[joint].home_offset - raw;
    } else {
        corrected = raw - joints[joint].home_offset;
    }
    while (corrected < 0)    corrected += ENC_RESOLUTION_STEPS_INT;
    while (corrected >= ENC_RESOLUTION_STEPS_INT) corrected -= ENC_RESOLUTION_STEPS_INT;
    return corrected;
}

void setLed(bool connected) {
    if (connected) {
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_SET);
    }
}

// =============================================================================
//  SYSTEM INITIALIZATION
// =============================================================================
void RobotCore_Init(void) {
    // Initialize enc_joints (aggregate initialization)
    enc_joints[JOINT_M1]    = (I2CJoint){&htim1, TIM_CHANNEL_1, GPIOE, GPIO_PIN_7};  // M1
    enc_joints[JOINT_M2]    = (I2CJoint){&htim1, TIM_CHANNEL_2, GPIOE, GPIO_PIN_8};  // M2
    enc_joints[JOINT_M3]    = (I2CJoint){&htim1, TIM_CHANNEL_3, GPIOE, GPIO_PIN_10}; // M3
    enc_joints[JOINT_PITCH] = (I2CJoint){&htim1, TIM_CHANNEL_4, GPIOE, GPIO_PIN_12}; // Pitch
    enc_joints[JOINT_ROLL]  = (I2CJoint){&htim2, TIM_CHANNEL_2, GPIOE, GPIO_PIN_15}; // Roll
    enc_joints[JOINT_Z]     = (I2CJoint){&htim2, TIM_CHANNEL_3, GPIOD, GPIO_PIN_0};  // Z

    // Start PWM Timers for all 6 channels
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);

    for (int i = 0; i < 6; i++) {
        float max_out = (i == JOINT_Z) ? ZA_PID_OUTPUT_MAX : PID_OUTPUT_MAX;
        joint_states[i].pid.init(Kp_enc[i], Ki_enc[i], Kd_enc[i], max_out, INTEGRAL_MAX, ERROR_DEADZONE);
    }

    HAL_UART_Receive_DMA(&huart4, rx_buffer, RX_BUF_SIZE);

    // CAN1 -> gripper node. We only transmit (the gripper never talks back),
    // but bxCAN still needs a filter configured and activated before
    // HAL_CAN_AddTxMessage will work. Filter bank 0 with a zero mask means
    // "accept everything" into FIFO0 -- harmless since we never read it.
    CAN_FilterTypeDef can_filter = {0};
    can_filter.FilterBank = 0;
    can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter.FilterIdHigh = 0x0000;
    can_filter.FilterIdLow = 0x0000;
    can_filter.FilterMaskIdHigh = 0x0000;
    can_filter.FilterMaskIdLow = 0x0000;
    can_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    can_filter.FilterActivation = ENABLE;
    HAL_CAN_ConfigFilter(&hcan1, &can_filter);
    HAL_CAN_Start(&hcan1);

    current_fb.hdr[0] = 'F'; current_fb.hdr[1] = 'B';
    memset(current_fb.motor_vel, 0, sizeof(current_fb.motor_vel));
    current_fb.flags = 0;
    current_fb.version = ARM_PROTOCOL_VERSION;
    current_fb.crc = 0;
    system_initialized = true;
}

void emergencyStopAll(void) {
    comms_ok       = false;
    for (int i = 0; i < 6; i++) {
        joint_states[i].enabled = false;
        DriveMotor(enc_joints[i].htim, enc_joints[i].channel, enc_joints[i].dirPort, enc_joints[i].dirPin, 0);
        joint_states[i].pid.resetIntegral();
    }
    gripper_estop = true;
    Gripper_SendEstop(true);
}

// =============================================================================
bool parseCommandPacket(uint8_t* buf, uint32_t buf_size, uint32_t* tail, uint32_t head) {
    bool found = false;
    while (*tail != head) {
        if (buf[*tail] == 'S' || buf[*tail] == 'K' || buf[*tail] == 'R' || buf[*tail] == 'D' || buf[*tail] == 'P') {
            uint32_t bytes_available = (head >= *tail) ? (head - *tail) : (buf_size - *tail + head);
            if (bytes_available >= sizeof(ArmCmdFrame)) {
                uint8_t pkt[sizeof(ArmCmdFrame)];
                for (size_t i = 0; i < sizeof(ArmCmdFrame); i++) {
                    pkt[i] = buf[(*tail + i) % buf_size];
                }
                ArmCmdFrame* cmd = (ArmCmdFrame*)pkt;
                if (cmd->hdr[1] == 'T' && cmd->footer == '\n' &&
                    cmd->version == ARM_PROTOCOL_VERSION) {
                    uint16_t expected = arm_crc16_ccitt(pkt, ARM_CMD_CRC_LEN);
                    if (expected != cmd->crc) {
                        *tail = (*tail + 1) % buf_size;
                        continue;
                    }
                    memcpy(&current_cmd, cmd, sizeof(ArmCmdFrame));
                    last_valid_cmd_time = osKernelGetTickCount();
                    found = true;
                    *tail = (*tail + sizeof(ArmCmdFrame)) % buf_size;
                    continue;
                }
            } else {
                break;
            }
        }
        *tail = (*tail + 1) % buf_size;
    }
    return found;
}
//RTOS Task for ROS communication
void RobotCore_ROSTask(void) {
    if (!system_initialized) {
        return;
    }
    uint32_t uart_head = RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart4.hdmarx);
    bool uart_pkt = parseCommandPacket(rx_buffer, RX_BUF_SIZE, &rx_tail, uart_head);

    uint32_t cur_usb_head = usb_rx_head;
    bool usb_pkt = parseCommandPacket(usb_rx_buffer, USB_RX_BUF_SIZE, &usb_rx_tail, cur_usb_head);

    if (uart_pkt || usb_pkt) {
        if (!comms_ok) {
            comms_ok = true;
            setLed(true);

            pitch_frozen = false;
            joint_states[JOINT_M3].profile_vel = 0.0f;
            joint_states[JOINT_Z].profile_vel = 0.0f;

            if (gripper_estop) {
                gripper_estop = false;
                Gripper_SendEstop(false);
            }

            for (int i=0; i<6; i++) {
                if (!joints[i].allowed) continue;
                int val = readEncoder(i);
                if (val != -1) {
                    joint_states[i].enabled = true;
                    joint_states[i].current_pos = val;
                    joint_states[i].commanded_pos = val;
                    joint_states[i].fb_prev_pos = val;
                    joint_states[i].target_pos = val;
                    joint_states[i].pid.setPrevPos(val);
                    joint_states[i].pid.resetIntegral();
                    
                    if (i == JOINT_M3) { // M3
                        int v2 = readEncoder(JOINT_M3);
                        if(v2 != -1) {
                            joint_states[JOINT_M3].prev_raw = v2;
                            if (v2 > ENC_HALF_SCALE_INT) { joint_states[JOINT_M3].wrap_count = -1; } else { joint_states[JOINT_M3].wrap_count = 0; }
                            joint_states[JOINT_M3].current_pos = (float)(joint_states[JOINT_M3].wrap_count * ENC_RESOLUTION_STEPS_INT) + (float)v2;
                        }
                        joint_states[JOINT_M3].commanded_pos = joint_states[JOINT_M3].current_pos;
                        joint_states[JOINT_M3].fb_prev_pos = joint_states[JOINT_M3].current_pos;
                        joint_states[JOINT_M3].target_pos = joint_states[JOINT_M3].current_pos;
                        joint_states[JOINT_M3].pid.setPrevPos(joint_states[JOINT_M3].current_pos);
                        joint_states[JOINT_M3].pid.resetIntegral();
                    }
                    if (i == JOINT_Z) { // Z
                        int v5 = readEncoder(JOINT_Z);
                        if(v5 != -1) {
                            joint_states[JOINT_Z].prev_raw = v5;
                            if (v5 > ENC_HALF_SCALE_INT) { joint_states[JOINT_Z].wrap_count = -1; } else { joint_states[JOINT_Z].wrap_count = 0; }
                            joint_states[JOINT_Z].current_pos = (float)(joint_states[JOINT_Z].wrap_count * ENC_RESOLUTION_STEPS_INT) + (float)v5;
                        }
                        joint_states[JOINT_Z].commanded_pos = joint_states[JOINT_Z].current_pos;
                        joint_states[JOINT_Z].fb_prev_pos = joint_states[JOINT_Z].current_pos;
                        joint_states[JOINT_Z].target_pos = joint_states[JOINT_Z].current_pos;
                        joint_states[JOINT_Z].pid.setPrevPos(joint_states[JOINT_Z].current_pos);
                        joint_states[JOINT_Z].pid.resetIntegral();
                    }
                }
            }
        }

        if (current_cmd.hdr[0] == 'S') {
            // M1/Link-1
            float m1_deg = joints[JOINT_M1].output_sign * ((float)current_cmd.motor_cmd[JOINT_M1] / 1000.0f);
            float t1 = linearDegToSteps(JOINT_M1, m1_deg);
            float min_limit1 = fminf((float)joints[JOINT_M1].raw_min, (float)joints[JOINT_M1].raw_max);
            float max_limit1 = fmaxf((float)joints[JOINT_M1].raw_min, (float)joints[JOINT_M1].raw_max);
            joint_states[JOINT_M1].target_pos = fmaxf(min_limit1, fminf(max_limit1, t1));

            // M2/Link-2
            float m2_deg = joints[JOINT_M2].output_sign * ((float)current_cmd.motor_cmd[JOINT_M2] / 1000.0f);
            float t2 = linearDegToSteps(JOINT_M2, m2_deg);
            float min_limit2 = fminf((float)joints[JOINT_M2].raw_min, (float)joints[JOINT_M2].raw_max);
            float max_limit2 = fmaxf((float)joints[JOINT_M2].raw_min, (float)joints[JOINT_M2].raw_max);
            joint_states[JOINT_M2].target_pos = fmaxf(min_limit2, fminf(max_limit2, t2));

            joint_states[JOINT_M3].target_pos = m3OutputDegToContSteps((float)current_cmd.motor_cmd[JOINT_M3]/1000.0f);
            joint_states[JOINT_PITCH].target_pos = pitchDegToSteps(joints[JOINT_PITCH].output_sign * (float)current_cmd.motor_cmd[JOINT_PITCH]/1000.0f);
            if (joint_states[JOINT_PITCH].target_pos < POS_MIN[JOINT_PITCH]) joint_states[JOINT_PITCH].target_pos = POS_MIN[JOINT_PITCH];
            if (joint_states[JOINT_PITCH].target_pos > POS_MAX[JOINT_PITCH]) joint_states[JOINT_PITCH].target_pos = POS_MAX[JOINT_PITCH];
            joint_states[JOINT_ROLL].target_pos = wrapValue(rollDegToSteps((float)current_cmd.motor_cmd[JOINT_ROLL]/1000.0f));
            joint_states[JOINT_Z].target_pos = zaOutputDegToContSteps((float)current_cmd.motor_cmd[JOINT_Z]/1000.0f);

            // Gripper: absolute step target over CAN. The ESP32 uses
            // moveTo() so re-sending the same target is a harmless no-op.
            // Dropped frames are self-correcting on the next tick.
            if (!gripper_estop) {
                int32_t new_target = current_cmd.motor_cmd[ARM_GRIPPER_IDX];
                if (new_target > 32767) new_target = 32767;
                if (new_target < -32768) new_target = -32768;
                gripper_last_sent = new_target;
                Gripper_SendMotion((int16_t)new_target);
            }
        } else if (current_cmd.hdr[0] == 'R') {
            pitch_frozen = false;
            if (gripper_estop) {
                gripper_estop = false;
                Gripper_SendEstop(false);
            }
        } else if (current_cmd.hdr[0] == 'K') {
            int target_var = current_cmd.motor_cmd[0];
            float p = (float)current_cmd.motor_cmd[1] / 1000.0f;
            float ki_val = (float)current_cmd.motor_cmd[2] / 1000.0f;
            float d = (float)current_cmd.motor_cmd[3] / 1000.0f;
            
            // target_var direct maps to encoder joints 0-5
            if (target_var >= 0 && target_var < 6) {
                joint_states[target_var].pid.setGains(p, ki_val, d);
            }
        }
    }

    if (comms_ok && (osKernelGetTickCount() - last_valid_cmd_time > COMMS_TIMEOUT_MS)) {
        emergencyStopAll();
        setLed(false);
    }
}

// =============================================================================
//  50Hz PID CONTROL LOOP (HIGH PRIORITY TASK)
// =============================================================================
void RobotCore_PIDTask(void) {
    if (!system_initialized) {
        return;
    }
    const float dt = 0.02f;

    // 1. Read Encoders (unified loop)
    for (int i = 0; i < 6; i++) {
        if (!joints[i].allowed) {
            continue;
        }
        int raw = readEncoder(i);
        if (raw == -1) {
            if (joint_states[i].enabled && current_cmd.hdr[0] != 'D') {
                if (++joint_states[i].sensor_fail_count > MAX_SENSOR_FAILS) emergencyStopAll();
            }
            continue;
        }
        joint_states[i].sensor_fail_count = 0;
        joint_states[i].sensor_read_ok = true;

        if (!joint_states[i].enabled) {
            // Dynamically enable the joint once we get a valid sensor read
            joint_states[i].enabled = true;
            joint_states[i].current_pos = raw;
            joint_states[i].commanded_pos = raw;
            joint_states[i].fb_prev_pos = raw;
            joint_states[i].target_pos = raw;
            joint_states[i].pid.setPrevPos(raw);
            joint_states[i].pid.resetIntegral();
            
            if (joints[i].kind == J_ENC_CONT) {
                joint_states[i].prev_raw = raw;
                if (raw > ENC_HALF_SCALE_INT) { joint_states[i].wrap_count = -1; } else { joint_states[i].wrap_count = 0; }
                joint_states[i].current_pos = (float)(joint_states[i].wrap_count * ENC_RESOLUTION_STEPS_INT) + (float)raw;
                joint_states[i].commanded_pos = joint_states[i].current_pos;
                joint_states[i].fb_prev_pos = joint_states[i].current_pos;
                joint_states[i].target_pos = joint_states[i].current_pos;
                joint_states[i].pid.setPrevPos(joint_states[i].current_pos);
            }
        }

        if (joints[i].kind == J_ENC_CONT) {
            int delta = raw - joint_states[i].prev_raw;
            if (delta > ENC_HALF_SCALE_INT) joint_states[i].wrap_count--;
            else if (delta < -ENC_HALF_SCALE_INT) joint_states[i].wrap_count++;
            joint_states[i].prev_raw = raw;
            joint_states[i].current_pos = (float)(joint_states[i].wrap_count * ENC_RESOLUTION_STEPS_INT) + (float)raw;
        } else {
            joint_states[i].current_pos = raw;
        }
    }

    // 2. Trajectories & Profiles
    updateSlewProfile(&joint_states[JOINT_M1], MAX_SLEW_RATE, POS_MIN[JOINT_M1], POS_MAX[JOINT_M1], false);
    updateSlewProfile(&joint_states[JOINT_M2], MAX_SLEW_RATE, POS_MIN[JOINT_M2], POS_MAX[JOINT_M2], false);

    if (joint_states[JOINT_M3].enabled) {
        updateTrapezoidalProfile(&joint_states[JOINT_M3], &M3_PROFILE);
    } else {
        joint_states[JOINT_M3].commanded_pos = joint_states[JOINT_M3].current_pos;
        joint_states[JOINT_M3].profile_vel = 0.0f;
    }

    updateSlewProfile(&joint_states[JOINT_PITCH], MAX_SLEW_RATE, POS_MIN[JOINT_PITCH], POS_MAX[JOINT_PITCH], false);
    updateSlewProfile(&joint_states[JOINT_ROLL], MAX_SLEW_RATE, 0.0f, 0.0f, true);

    if (joint_states[JOINT_Z].enabled) {
        updateTrapezoidalProfile(&joint_states[JOINT_Z], &ZA_PROFILE);
    } else {
        joint_states[JOINT_Z].commanded_pos = joint_states[JOINT_Z].current_pos;
        joint_states[JOINT_Z].profile_vel = 0.0f;
    }

    // 3. Compute PIDs
    for (int i = 0; i < 6; i++) {
        joint_states[i].updatePID(dt);
    }

    // 4. Drive Motors
    if (current_cmd.hdr[0] == 'P') {
        // Direct open-loop PWM override for diagnostics (bypasses PID constraints)
        DriveMotor(enc_joints[JOINT_M1].htim, enc_joints[JOINT_M1].channel, enc_joints[JOINT_M1].dirPort, enc_joints[JOINT_M1].dirPin, current_cmd.motor_cmd[JOINT_M1]);
        DriveMotor(enc_joints[JOINT_M2].htim, enc_joints[JOINT_M2].channel, enc_joints[JOINT_M2].dirPort, enc_joints[JOINT_M2].dirPin, current_cmd.motor_cmd[JOINT_M2]);
        DriveMotor(enc_joints[JOINT_M3].htim, enc_joints[JOINT_M3].channel, enc_joints[JOINT_M3].dirPort, enc_joints[JOINT_M3].dirPin, current_cmd.motor_cmd[JOINT_M3]);
        DriveMotor(enc_joints[JOINT_PITCH].htim, enc_joints[JOINT_PITCH].channel, enc_joints[JOINT_PITCH].dirPort, enc_joints[JOINT_PITCH].dirPin, (int)(current_cmd.motor_cmd[JOINT_PITCH] * WRIST_MOTOR_A_SIGN));
        DriveMotor(enc_joints[JOINT_ROLL].htim, enc_joints[JOINT_ROLL].channel, enc_joints[JOINT_ROLL].dirPort, enc_joints[JOINT_ROLL].dirPin, (int)(current_cmd.motor_cmd[JOINT_ROLL] * WRIST_MOTOR_B_SIGN));
        DriveMotor(enc_joints[JOINT_Z].htim, enc_joints[JOINT_Z].channel, enc_joints[JOINT_Z].dirPort, enc_joints[JOINT_Z].dirPin, current_cmd.motor_cmd[JOINT_Z]);
    } else {
        // Simple direct motors
        driveJointOrStop(JOINT_M1, joint_states[JOINT_M1].pid.getOutput(), joints[JOINT_M1].motor_sign);
        driveJointOrStop(JOINT_M2, joint_states[JOINT_M2].pid.getOutput(), joints[JOINT_M2].motor_sign);
        driveJointOrStop(JOINT_M3, joint_states[JOINT_M3].pid.getOutput(), joints[JOINT_M3].motor_sign);
        driveJointOrStop(JOINT_Z, joint_states[JOINT_Z].pid.getOutput(), joints[JOINT_Z].motor_sign);
        // Wrist Coupling (Pitch/Roll)
        bool pitch_active = joint_states[JOINT_PITCH].enabled && joint_states[JOINT_PITCH].sensor_read_ok;
        bool roll_active  = joint_states[JOINT_ROLL].enabled && joint_states[JOINT_ROLL].sensor_read_ok;
        if (pitch_active || roll_active) {
            float pitch_cmd = pitch_active ? (joint_states[JOINT_PITCH].pid.getOutput() * joints[JOINT_PITCH].motor_sign) : 0.0f;

            if (pitch_active) {
                int pitch_raw = debug_raw_encoders[JOINT_PITCH];
                bool is_in_deadzone = false;
                if (PITCH_VALID_CROSSES_ZERO) {
                    // Case A: Deadzone is between the limits
                    is_in_deadzone = (pitch_raw > PITCH_RAW_DEADZONE_START && pitch_raw < PITCH_RAW_DEADZONE_END);
                } else {
                    // Case B: Deadzone wraps through 0/4095 (unreachable outside limits)
                    is_in_deadzone = (pitch_raw < PITCH_RAW_DEADZONE_START || pitch_raw > PITCH_RAW_DEADZONE_END);
                }
                if (is_in_deadzone) {
                    pitch_cmd = 0;
                }
            }

            if (pitch_active && !pitch_frozen) {
                if (joint_states[JOINT_PITCH].current_pos < (POS_MIN[JOINT_PITCH] - PITCH_FREEZE_TOLERANCE) ||
                    joint_states[JOINT_PITCH].current_pos > (POS_MAX[JOINT_PITCH] + PITCH_FREEZE_TOLERANCE)) {
                    pitch_frozen = true;
                    pitch_cmd = 0;
                }
            }
            if (pitch_frozen) pitch_cmd = 0;
            float roll_cmd  = roll_active  ? (joint_states[JOINT_ROLL].pid.getOutput() * joints[JOINT_ROLL].motor_sign) : 0.0f;
            float mA = +roll_cmd + pitch_cmd;
            float mB = roll_cmd - pitch_cmd;
            float max_val = fmaxf(fabsf(mA), fabsf(mB));
            if (max_val > 255.0f) { float s = 255.0f / max_val; mA *= s; mB *= s; }
            DriveMotor(enc_joints[JOINT_PITCH].htim, enc_joints[JOINT_PITCH].channel, enc_joints[JOINT_PITCH].dirPort, enc_joints[JOINT_PITCH].dirPin, (int)(mA * WRIST_MOTOR_A_SIGN));
            DriveMotor(enc_joints[JOINT_ROLL].htim, enc_joints[JOINT_ROLL].channel, enc_joints[JOINT_ROLL].dirPort, enc_joints[JOINT_ROLL].dirPin, (int)(mB * WRIST_MOTOR_B_SIGN));
        } else {
            DriveMotor(enc_joints[JOINT_PITCH].htim, enc_joints[JOINT_PITCH].channel, enc_joints[JOINT_PITCH].dirPort, enc_joints[JOINT_PITCH].dirPin, 0);
            DriveMotor(enc_joints[JOINT_ROLL].htim, enc_joints[JOINT_ROLL].channel, enc_joints[JOINT_ROLL].dirPort, enc_joints[JOINT_ROLL].dirPin, 0);
        }
    }


    // 4b. Poll CAN RX for gripper position feedback (ESP32 → STM32)
    while (HAL_CAN_GetRxFifoFillLevel(&hcan1, CAN_RX_FIFO0) > 0) {
        CAN_RxHeaderTypeDef rx_header;
        uint8_t rx_data[8];
        if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
            if (rx_header.StdId == CanProtocol::ID_POSITION_FB &&
                rx_header.DLC == CanProtocol::POSITION_FB_DLC) {
                CanProtocol::PositionFeedback fb = CanProtocol::unpack(rx_data);
                gripper_actual_m1 = fb.m1;
                gripper_actual_m2 = fb.m2;
                gripper_fb_received = true;
            }
        }
    }

    // 5. Transmit Feedback
    if (current_cmd.hdr[0] == 'D' || current_cmd.hdr[0] == 'P') {
        current_fb.motor_pos[JOINT_M1] = (int32_t)debug_raw_encoders[JOINT_M1];
        current_fb.motor_pos[JOINT_M2] = (int32_t)debug_raw_encoders[JOINT_M2];
        current_fb.motor_pos[JOINT_M3] = (int32_t)debug_raw_encoders[JOINT_M3];
        current_fb.motor_pos[JOINT_PITCH] = (int32_t)debug_raw_encoders[JOINT_PITCH];
        current_fb.motor_pos[JOINT_ROLL] = (int32_t)debug_raw_encoders[JOINT_ROLL];
        current_fb.motor_pos[JOINT_Z] = (int32_t)debug_raw_encoders[JOINT_Z];
        current_fb.motor_pos[ARM_GRIPPER_IDX] = gripper_fb_received ? gripper_actual_m1 : gripper_last_sent;
        // In debug/PWM mode, velocities are zero
        memset(current_fb.motor_vel, 0, sizeof(current_fb.motor_vel));
    } else {
        current_fb.motor_pos[JOINT_M1] = (int32_t)(joints[JOINT_M1].output_sign * stepsToLinearDeg(JOINT_M1, joint_states[JOINT_M1].current_pos) * 1000.0f);
        current_fb.motor_pos[JOINT_M2] = (int32_t)(joints[JOINT_M2].output_sign * stepsToLinearDeg(JOINT_M2, joint_states[JOINT_M2].current_pos) * 1000.0f);
        current_fb.motor_pos[JOINT_M3] = (int32_t)(stepsToM3OutputDeg(joint_states[JOINT_M3].current_pos) * 1000.0f);
        
        if (pitch_frozen) {
            current_fb.motor_pos[JOINT_PITCH] = ARM_MOTOR_FAULT_SENTINEL;
        } else {
            current_fb.motor_pos[JOINT_PITCH] = (int32_t)(joints[JOINT_PITCH].output_sign * stepsToPitchDeg(joint_states[JOINT_PITCH].current_pos) * 1000.0f);
        }
        
        current_fb.motor_pos[JOINT_ROLL] = (int32_t)(stepsToRollDeg(joint_states[JOINT_ROLL].current_pos) * 1000.0f);
        current_fb.motor_pos[JOINT_Z] = (int32_t)(stepsToZaOutputDeg(joint_states[JOINT_Z].current_pos) * 1000.0f);

        const float DT = 0.02f;

        current_fb.motor_vel[JOINT_M1] = (int32_t)(joints[JOINT_M1].output_sign * (stepsToLinearDegDelta(JOINT_M1, joint_states[JOINT_M1].current_pos - joint_states[JOINT_M1].fb_prev_pos) / DT) * 1000.0f);
        joint_states[JOINT_M1].fb_prev_pos = joint_states[JOINT_M1].current_pos;
        
        current_fb.motor_vel[JOINT_M2] = (int32_t)(joints[JOINT_M2].output_sign * (stepsToLinearDegDelta(JOINT_M2, joint_states[JOINT_M2].current_pos - joint_states[JOINT_M2].fb_prev_pos) / DT) * 1000.0f);
        joint_states[JOINT_M2].fb_prev_pos = joint_states[JOINT_M2].current_pos;

        float fb_vel_m3 = stepsToM3OutputDeg(joint_states[JOINT_M3].current_pos - joint_states[JOINT_M3].fb_prev_pos) / DT;
        joint_states[JOINT_M3].fb_prev_pos = joint_states[JOINT_M3].current_pos;
        current_fb.motor_vel[JOINT_M3] = (int32_t)(fb_vel_m3 * 1000.0f);

        float fb_vel_pitch = (stepsToPitchDeg(joint_states[JOINT_PITCH].current_pos) - stepsToPitchDeg(joint_states[JOINT_PITCH].fb_prev_pos)) / DT;
        joint_states[JOINT_PITCH].fb_prev_pos = joint_states[JOINT_PITCH].current_pos;
        current_fb.motor_vel[JOINT_PITCH] = (int32_t)(joints[JOINT_PITCH].output_sign * fb_vel_pitch * 1000.0f);

        float fb_vel_roll = stepsToRollDeg(wrapError(joint_states[JOINT_ROLL].current_pos - joint_states[JOINT_ROLL].fb_prev_pos)) / DT;
        joint_states[JOINT_ROLL].fb_prev_pos = joint_states[JOINT_ROLL].current_pos;
        current_fb.motor_vel[JOINT_ROLL] = (int32_t)(fb_vel_roll * 1000.0f);

        float fb_vel_z = stepsToZaOutputDeg(joint_states[JOINT_Z].current_pos - joint_states[JOINT_Z].fb_prev_pos) / DT;
        joint_states[JOINT_Z].fb_prev_pos = joint_states[JOINT_Z].current_pos;
        current_fb.motor_vel[JOINT_Z] = (int32_t)(fb_vel_z * 1000.0f);

        // Gripper: report actual position from CAN feedback if available,
        // otherwise fall back to commanded-target echo.
        current_fb.motor_pos[ARM_GRIPPER_IDX] = gripper_fb_received ? gripper_actual_m1 : gripper_last_sent;
        current_fb.motor_vel[ARM_GRIPPER_IDX] = 0;
    }

    current_fb.flags = 0;
    if (pitch_frozen) current_fb.flags |= ARM_FLAGS_PITCH_FROZEN;
    // Only set open-loop flag if we haven't received real feedback yet
    if (!gripper_fb_received) current_fb.flags |= ARM_FLAGS_GRIPPER_OPEN_LOOP;
    current_fb.version = ARM_PROTOCOL_VERSION;
    current_fb.crc = arm_crc16_ccitt((const uint8_t*)&current_fb, ARM_FB_CRC_LEN);

    HAL_UART_Transmit(&huart4, (uint8_t*)&current_fb, sizeof(ArmFeedbackFrame), 10);
    CDC_Transmit_FS((uint8_t*)&current_fb, sizeof(ArmFeedbackFrame));
}
