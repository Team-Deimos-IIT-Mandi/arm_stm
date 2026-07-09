#ifndef ROBOTCORE_H
#define ROBOTCORE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <math.h>
#include "main.h"
#include "arm_protocol.h"

// =============================================================================
//  ROS UART — WIRE PROTOCOL
//  The frame structs (ArmCmdFrame / ArmFeedbackFrame), the version byte, the
//  flag bits, the fault sentinel and the CRC live ONLY in arm_protocol.h — the
//  single source of truth shared byte-for-byte with the ROS2 side. Never
//  redefine them here.
// =============================================================================

// =============================================================================
//  EMA FILTER (Exponential Moving Average)  — C struct version
//  alpha: 0.0 = maximum smoothing (infinite lag), 1.0 = no smoothing
//  At 50Hz, alpha=0.2 gives ~90ms settling time — fast enough for motor
//  control, slow enough to crush ADC noise by ~5x.
// =============================================================================
typedef struct {
    float alpha;
    float estimate;
    bool  initialized;
} EMAFilter;

static inline void EMAFilter_Init(EMAFilter* f, float a) {
    f->alpha = a;
    f->estimate = 0.0f;
    f->initialized = false;
}

static inline float EMAFilter_Update(EMAFilter* f, float mea) {
    if (!f->initialized) { f->estimate = mea; f->initialized = true; }
    f->estimate = f->alpha * mea + (1.0f - f->alpha) * f->estimate;
    return f->estimate;
}

static inline void EMAFilter_Set(EMAFilter* f, float est) {
    f->estimate = est;
    f->initialized = true;
}

static inline float EMAFilter_Get(const EMAFilter* f) {
    return f->estimate;
}

// =============================================================================
//  C-BRIDGES (callable from main.c / FreeRTOS tasks / USB Callback)
// =============================================================================
#ifdef __cplusplus
extern "C" {
#endif

void RobotCore_Init(void);
void RobotCore_ROSTask(void);
void RobotCore_PIDTask(void);
void RobotCore_USB_Receive_Callback(uint8_t* buf, uint32_t len);

#ifdef __cplusplus
}
#endif

#endif // ROBOTCORE_H