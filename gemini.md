# STM32 Robot Arm Configuration & Calibration Guide

This document describes the current architecture of the **6 I2C Encoder Framework** in the STM32 robot arm firmware, details the parameters, and provides documentation for the Python host scripts and the flash helper.

---

## 1. System Architecture

The robot arm uses a unified **6 I2C Encoder Framework**. All 6 joints are driven by motors and read sequentially via **AS5600 magnetic encoders (0-4095)** routed through a **TCA9548A I2C multiplexer** in the high-priority 50Hz FreeRTOS PID control loop (`RobotCore_PIDTask`).

### TCA9548A Multiplexer Routing
```cpp
static const int MUX_CHANNELS[6] = {3, 4, 5, 0, 1, 2}; 
// [0]=M1 (Ch3), [1]=M2 (Ch4), [2]=M3 (Ch5), [3]=Pitch (Ch0), [4]=Roll (Ch1), [5]=Z-Axis (Ch2)
```

### Z-Axis Configuration (Direct Drive J1)
* **Hardware Connection**: The Z-axis encoder is directly attached to the motor shaft.
* **Gear Ratio**: Hardcoded to `1.0f` (1:1).
* **Firmware Trapezoidal Profiling**: Profile limits (`ZA_PROFILE`) are processed natively in the C++ firmware at 50Hz to ensure perfectly smooth, jitter-free movements, bypassing USB latency.
* **Speed Scaling**: A dynamic speed scale factor (`z_speed_scaler`) is saved in firmware. On startup, Z-axis speed defaults to **30%** of max. The scale factor can be adjusted from $5\%$ to $100\%$ dynamically at runtime using the host GUI sliders via a `KT` packet with index `10`.

---

## 2. File Structure

```
arm_stm-all-magnetics/
├── Stmside/
│   ├── Core/
│   │   ├── Inc/
│   │   │   ├── RobotConfig.h        ← All tunable constants, joint limits, and offsets
│   │   │   └── RobotCore.h          ← Packet definitions, structures
│   │   └── Src/
│   │       └── RobotCore.cpp        ← Core control logic, PID calculations, encoder reader
│   ├── test_usb_arm.py              ← HOST: Manual control sliders, live plotting, and PID tuner
│   ├── teach_repeatability_test.py  ← HOST: Teach-and-playback repeatability test with CSV logs
│   ├── repeatability_test.py        ← HOST: Random repeatability test with automated plotting
│   ├── logs.csv                     ← Telemetry: Real-time 20Hz log of command, feedback, and error
│   └── wiring.md                    ← Hardware wiring diagram
├── flash_firmware.sh                ← Helper script to compile, convert, and flash to STM32
└── gemini.md                        ← This file (current configuration state)
```

---

## 3. Current Configuration Parameters

Tunable parameters are defined in [`Stmside/Core/Inc/RobotConfig.h`](file:///home/lazarus/Documents/arm_stm-all-magnetics/Stmside/Core/Inc/RobotConfig.h).

### Joint Configuration & Home Offsets
```cpp
constexpr JointCfg joints[6] = {
  /* 0 M1/J2  */ { J_ENC_LINEAR, true,  1000, 0,  1,  1, -1,  -40.0f,  40.0f, 1.0f,   2115, 1635 },
  /* 1 M2/J3  */ { J_ENC_LINEAR, true,  1000, 1,  1,  -1, +1,    -23.0f,  23.0f, 1.0f,  1510, 2020 },
  /* 2 M3/J4  */ { J_ENC_CONT,   true, 2660, 2, +1, -1, +1, -180.0f, 180.0f, 2.0f,     0,    0 }, // Offset 2660 corrects the 32° drift
  /* 3 Pitch  */ { J_ENC_LINEAR, true, 1596, 3,  1, -1, -1,  -80.0f,  80.0f, 1.0f,     0,    0 },
  /* 4 Roll   */ { J_ENC_WRAP,   true,  733, 4,  1,  1, +1,    -180.0f, 180.0f, 1.0f,     0,    0 },
  /* 5 Z/J1   */ { J_ENC_LINEAR, true,  710, 5, +1,  1,  1, -120.0f, 120.0f, 1.0f,     0,    0 }
};
```

### PID Controller Defaults
The arm defaults to the following gains on startup. These gains can be overridden live by the host GUI by pressing "Push PID":

| Joint | Kp | Ki | Kd |
|---|---|---|---|
| **0: M1** | `4.0f` | `2.0f` | `0.05f` |
| **1: M2** | `4.0f` | `2.0f` | `0.05f` |
| **2: M3** | `1.2f` | `1.8f` | `0.08f` |
| **3: Pitch** | `2.0f` | `0.02f` | `0.05f` |
| **4: Roll** | `2.0f` | `0.02f` | `0.05f` |
| **5: Z-Axis** | `1.0f` | `0.05f` | `0.1f` |

*Note: The PID controller utilizes a **Low-Pass Filter (Exponential Moving Average, $\alpha=0.20$)** on the Derivative ($D$) term to block high-frequency encoder noise. This suppresses vibration and allows for higher $K_d$ gains if needed.*

### Trapezoidal Motion Profile (Z-Axis)
* **`ZA_PROF_MAX_VEL`**: `25.0f` steps/cycle ($\approx 110^\circ/\text{s}$)
* **`ZA_PROF_MAX_ACCEL`**: `0.5f` steps/cycle² ($\approx 110^\circ/\text{s}^2$)
* *At startup, the profile velocity and acceleration are scaled by 30% (`z_speed_scaler = 0.30f`).*

---

## 4. Host Software & Workflows

### Flash Helper Script
To build the project and flash it to the board, run:
```bash
./flash_firmware.sh
```
This script handles the Makefile compilation, converts the compiled ELF executable to binary, and flashes the STM32 via `st-flash`.

### Host Script 1: Manual Control & Tuning (`test_usb_arm.py`)
Run the interactive manual testing GUI:
```bash
python Stmside/test_usb_arm.py
```
* **Sliders**: Manually command joints.
* **PID Tuning**: Modify PID coefficients for any joint and click "Push PID" to override STM32 registers live.
* **Z Speed Scale Slider**: Adjust Z-axis travel speed between 5% and 100% (defaults to 30%).

### Host Script 2: Repeatability playback (`teach_repeatability_test.py`)
Run the teach-and-playback repeatability tool:
```bash
python Stmside/teach_repeatability_test.py
```
* **How to run**:
  1. Use entry boxes or sliders to move the end-effector to a desired position.
  2. Click **Record Position** to save the joint angles.
  3. Click **Start Playback Test**. A dialog box will ask you to input the number of cycles ($N$).
  4. The arm will automatically move back and forth between "Home" ($0^\circ$) and your "Recorded Position" $N$ times, pausing for the settling time ($8.0\text{s}$) at each end.
* **Real-time Telemetry (`logs.csv`)**: Logs timestamp, command setpoints, feedback positions, and tracking errors for all joints at 20Hz. The file is continuously flushed so it can be inspected live.
