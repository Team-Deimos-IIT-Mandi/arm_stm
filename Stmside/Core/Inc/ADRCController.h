#ifndef ADRCCONTROLLER_H
#define ADRCCONTROLLER_H

// =============================================================================
//  ADRC (Active Disturbance Rejection Control) — 1st-order plant, 2nd-order ESO
//
//  A high-friction, geared DC motor acts as a 1st-order plant (PWM controls
//  velocity, not acceleration). A 1st-order ADRC is much smoother as it doesn't
//  differentiate noise to find acceleration.
//
//  Parameters:
//    b0  — approximate input gain (velocity per PWM)
//    wo  — observer bandwidth
//    wc  — controller bandwidth
//
//  ESO states:
//    z1  — estimated position
//    z2  — estimated total disturbance (including unmodeled velocity dynamics)
// =============================================================================

#include <math.h>

// Forward declarations
float wrapError(float error);
float wrapValue(float val);
float applyDeadzone(float error, float deadzone);

class ADRCController {
public:
    ADRCController() = default;

    void init(float b0, float wo, float wc, float max_out, float deadzone) {
        b0_         = b0;
        wo_         = wo;
        wc_         = wc;
        max_output_ = max_out;
        deadzone_   = deadzone;
        z1_ = 0.0f;
        z2_ = 0.0f;
        output_ = 0.0f;
        prev_output_ = 0.0f;
        initialized_ = false;
    }

    float update(float cmd, float pos, float dt, bool sensor_ok, bool is_wrap) {
        if (!sensor_ok) {
            return output_;
        }

        if (!initialized_) {
            z1_ = pos;
            z2_ = 0.0f;
            initialized_ = true;
        }

        // --- Extended State Observer (2nd order) ---
        float e_obs = z1_ - pos;
        if (is_wrap) {
            e_obs = wrapError(e_obs);
        }

        // ESO gains (Gao's 2nd-order parameterization): L = [2*wo, wo^2]
        float L1 = 2.0f * wo_;
        float L2 = wo_ * wo_;

        // ESO state derivatives (1st order plant: y_dot = b0*u + f)
        float z1_dot = z2_ - L1 * e_obs + b0_ * prev_output_;
        float z2_dot = -L2 * e_obs;

        // Euler integration
        z1_ += z1_dot * dt;
        z2_ += z2_dot * dt;

        if (is_wrap) {
            z1_ = wrapValue(z1_);
        }

        // --- Control Law (P on estimated state + disturbance cancellation) ---
        float error = cmd - z1_;
        if (is_wrap) {
            error = wrapError(error);
        }

        float error_dz = applyDeadzone(error, deadzone_);

        // u0 = wc * error  (P controller on position)
        float u0 = wc_ * error_dz;

        // Cancel estimated disturbance and scale by plant gain
        output_ = (u0 - z2_) / b0_;

        // Clamp output
        if (output_ > max_output_)  output_ = max_output_;
        if (output_ < -max_output_) output_ = -max_output_;

        prev_output_ = output_;
        return output_;
    }

    void resetState() {
        z1_ = 0.0f;
        z2_ = 0.0f;
        output_ = 0.0f;
        prev_output_ = 0.0f;
        initialized_ = false;
    }

    float getOutput() const { return output_; }
    float getDisturbanceEstimate() const { return z2_; }

    void setOutput(float out) {
        output_ = out;
        prev_output_ = out;
    }

    void setPrevPos(float pos) {
        z1_ = pos;
        z2_ = 0.0f;
        initialized_ = true;
    }

    float getZ1() const { return z1_; }
    float getZ2() const { return z2_; }
    float getZ3() const { return 0.0f; } // Maintained for compat

private:
    float b0_ = 0.0f;
    float wo_ = 0.0f;
    float wc_ = 0.0f;

    float z1_ = 0.0f; // Position estimate
    float z2_ = 0.0f; // Disturbance estimate

    float max_output_ = 0.0f;
    float deadzone_   = 0.0f;

    float output_      = 0.0f;
    float prev_output_ = 0.0f;
    bool initialized_ = false;
};

#endif // ADRCCONTROLLER_H
