# STM32 Robot Arm Controller — Developer Guide & Registry

Welcome to the documentation for the STM32 Robot Arm controller. This guide outlines the system architecture, file registry, building and flashing procedures, hardware wiring, communication protocol, and diagnostic/testing tools.

---

## 1. Project Overview

The project consists of FreeRTOS-based firmware running on the **STM32F407G-DISC1** board. It controls a robotic arm with 6 degrees of freedom (6 DOF) using I2C magnetic encoders (AS5600 via a TCA9548A multiplexer) for all joints, plus a CAN-controlled 2-jaw gripper.

A host PC (or single-board computer) communicates with the STM32 via USB Virtual COM (CDC) or UART at 115200 baud, sending target setpoints and receiving real-time telemetry.

```mermaid
graph TD
    subgraph Host PC [Host PC (Python)]
        GUI[test_usb_arm.py GUI]
        DIAG[verify_motor_directions.py]
    end
    subgraph MCU [STM32F407G-DISC1]
        RTOS[FreeRTOS Core]
        ROS[ROSTask Comm Parser]
        PID[PIDTask 50Hz Control Loop]
        MIX[Wrist Differential Mixer]
        CAN[CAN Driver]
    end
    subgraph Actuators & Sensors [Actuators & Sensors]
        AS5600[M1, M2, M3, Pitch, Roll, Z AS5600 Encoders]
        GRIP[CAN Gripper Node]
    end
    
    GUI <== USB CDC / UART 115200 ==> ROS
    ROS ==> PID
    PID ==> MIX
    MIX ==> AS5600
    PID ==> CAN
    CAN <== CAN Bus ==> GRIP
```

---

## 2. File Registry & Workspace Directory Structure

Below is the directory map of the active workspace located at `E:/arm/stm32_new/stm32_all_magnetic`.

### Firmware Files (STM32 Side)
* **`Stmside/`**: The core microcontroller source and IDE metadata.
  * [Stmside/armmm.ioc](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/armmm.ioc): STM32CubeMX hardware configuration project file.
  * [Stmside/Core/Inc/RobotConfig.h](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/Core/Inc/RobotConfig.h): Central header containing all physical limits, gear ratios, PID coefficients, calibration lookup tables, and safety parameters.
  * [Stmside/Core/Inc/RobotCore.h](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/Core/Inc/RobotCore.h): Declarations for communication packet structures, pot motor controllers, Kalman filters, and FreeRTOS task bridges.
  * [Stmside/Core/Src/RobotCore.cpp](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/Core/Src/RobotCore.cpp): Implementation of the main control loops, PID computation, trajectory slew limits, stall detection, I2C multiplexer control, and wrist differential mixing.
  * [Stmside/Core/Src/main.c](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/Core/Src/main.c): Main runtime entry point, MCU clock configuration, and FreeRTOS task creation.
  * [Stmside/Core/Inc/arm_protocol.h](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/Core/Inc/arm_protocol.h): Unified communication protocol packet fields and metadata definition.
  * [Stmside/STM32F407VGTX_FLASH.ld](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/STM32F407VGTX_FLASH.ld): Linker script mapping application code segments directly into MCU FLASH storage.
  * [Stmside/CODE_DOCUMENTATION.md](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/CODE_DOCUMENTATION.md): Extensive developer overview of the firmware internals.
  * [Stmside/wiring.md](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/wiring.md): Reference guide of physical pin mappings on the STM32 board.

### Host-Side Control & Diagnostic Scripts
* **`Stmside/` Scripts**: Python and MATLAB scripts used for configuration, verification, and UI.
  * [Stmside/test_usb_arm.py](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/test_usb_arm.py): Main Tkinter GUI application. It features target sliders, visual telemetry, and integrates live Matplotlib plotting for tracking and tuning joint responses.
  * [Stmside/verify_motor_directions.py](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/verify_motor_directions.py): Diagnostic utility that disables PID torque (zeros gains) and reads raw encoder values as motors are moved manually to confirm configuration directions.
  * [Stmside/wrist_diagnose.py](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/wrist_diagnose.py): Diagnostic suite for running step response and frequency response sweep on the wrist differential joints to aid in system identification.
  * [Stmside/test_wrist_safe.py](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/test_wrist_safe.py): Validation script to test the wrist joint's differential tracking within a safe software-clamped zone.
  * [Stmside/test_roll_no_gui.py](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/test_roll_no_gui.py): Command-line test for roll axis functionality without loading Tkinter UI elements.
  * [Stmside/tune_pid_interactive.m](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/tune_pid_interactive.m) & [Stmside/tune_z_pid.m](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/tune_z_pid.m): MATLAB PID tuning tools to process collected telemetry and optimize control loops.

### Specifications & Design Documents
* **`specs/`**: Folder containing project specifications.
  * [specs/live_telemetry_graph.md](file:///E:/arm/stm32_new/stm32_all_magnetic/specs/live_telemetry_graph.md): Detailed specification document for the telemetry graphics module and step response testing parameters.

---

## 3. How to Build and Flash the Firmware

The microcontroller firmware is written in C/C++ and targeting the STM32F407VGT6 microcontroller. 

### Method A: Flashing via STM32CubeIDE (Recommended UI method)
1. **Install STM32CubeIDE**: Make sure you have the official [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html) installed.
2. **Import the Project**:
   * Open STM32CubeIDE.
   * Go to `File -> Import...`.
   * Choose `General -> Existing Projects into Workspace` and click `Next`.
   * Set the root directory to `E:/arm/stm32_new/stm32_all_magnetic/Stmside` and click `Finish`.
3. **Build**:
   * Right-click the project name `armmm` in the Project Explorer.
   * Select `Build Project` (or select the project and click the Hammer icon in the top toolbar).
   * Verify that compilation completes with no errors and generates the output file `Stmside/Debug/armmm.elf`.
4. **Flash**:
   * Connect your STM32F407G-DISC1 board to your PC via a USB cable connected to the **Mini-B USB port** (labeled "ST-LINK").
   * Right-click the project in the IDE, choose `Run As -> STM32 Cortex-M C/C++ Application` (or click the green Play icon).
   * The IDE will configure the debugger, upload the executable to flash, reset the controller, and begin execution.

### Method B: Flashing via Command Line (CLI method)
If you prefer standard terminal workflows or are automating deployment:

#### Prerequisite Toolchains:
* **GNU Arm Embedded Toolchain** (`arm-none-eabi-gcc` compiler)
* **Make** tool (utility to build via Makefile)
* **STM32CubeProgrammer CLI** or **OpenOCD**

#### Command Suite:
1. **Navigate and Compile**:
   ```bash
   cd E:/arm/stm32_new/stm32_all_magnetic/Stmside/Debug
   make -j4
   ```
2. **Upload using STM32CubeProgrammer CLI**:
   ```bash
   STM32_Programmer_CLI -c port=SWD -w armmm.elf -rst
   ```
3. **Upload using OpenOCD**:
   ```bash
   openocd -f board/stm32f4discovery.cfg -c "program armmm.elf verify reset exit"
   ```

---

## 4. Hardware Wiring Summary

For a full reference, refer to the wiring layout defined in [Stmside/wiring.md](file:///E:/arm/stm32_new/stm32_all_magnetic/Stmside/wiring.md).

### Motor PWM and Direction Control
All motors are speed-controlled via Hardware PWM timers and direction-controlled using GPIO write pins.

| Joint / Motor | PWM Pin | Timer Channel | Direction (DIR) Pin |
|---|---|---|---|
| **Motor 1 (M1 - Shoulder)** | PE9 | TIM1_CH1 | PE7 |
| **Motor 2 (M2 - Elbow)** | PE11 | TIM1_CH2 | PE8 |
| **Motor 3 (M3 - Wrist Yaw)** | PE13 | TIM1_CH3 | PE10 |
| **Pitch (Wrist Pitch)** | PE14 | TIM1_CH4 | PE12 |
| **Roll (Wrist Roll)** | PA1 | TIM2_CH2 | PE15 |
| **Z-Axis (Vertical Lift)** | PA2 | TIM2_CH3 | PD0 |

### Sensor & Interface Feedback
* **Digital AS5600 Magnetic Encoders (M1, M2, M3, Pitch, Roll, Z)**:
  * Communication: I2C1 Bus on pins **PB6 (SCL)** and **PB9 (SDA)**.
  * Routing: Multiplexed using a TCA9548A I2C switch.
    * MUX Channel 0: Motor 1 (M1) Encoder
    * MUX Channel 1: Motor 2 (M2) Encoder
    * MUX Channel 2: Motor 3 (M3) Encoder
    * MUX Channel 3: Pitch Encoder
    * MUX Channel 4: Roll Encoder
    * MUX Channel 5: Z-Axis Encoder
* **CAN Bus Interface (ESP32-S3 Gripper Node)**:
  * Communication: Pins **PB8 (CAN RX)** and **PD1 (CAN TX)** to CAN transceiver.
  * Baud Rate: 500 kbit/s.

### Host Interface Connectors
* **Virtual COM Port (USB CDC)**: Accessible via the **Micro-B USB port** (labeled "USB User" on the board). Used for sending commands and plotting telemetry.
* **ROSSerial/UART Interface**: Access pins **PC10 (TX)** and **PC11 (RX)** configuration on UART4. Runs at **115200 baud**.

---

## 5. Serial Communication Protocol (v2)

The PC and STM32 exchange data frames at a rate of 20–50Hz using little-endian binary formats. Every command packet must be exactly **35 bytes**, and every feedback packet is **62 bytes**, verified using **CRC-16/CCITT-FALSE**.

### Command Packet (Host to MCU, 35 bytes)
```
| Header (2 bytes) | 7 × Target Values (28 bytes) | Flags (1 byte) | Protocol Version (1 byte) | CRC-16 (2 bytes) | Footer '\n' (1 byte) |
```
* **Target Values Array (motor_cmd[7])**: `[M1, M2, M3, Pitch, Roll, Z, Gripper]` (positions 0-5 in millidegrees, gripper in absolute steps).
* **Headers**:
  * `ST`: Set Target positions (target array holds degrees × 1000).
  * `DT`: Debug/Calibration request (requests raw sensor values back).
  * `PT`: PWM Direct drive (target array contains raw PWM values from -255 to +255).
  * `KT`: Write PID Tuning gains (target holds `[JointIndex, Kp*1000, Ki*1000, Kd*1000, 0, 0, 0]`).
  * `RT`: Read Targets (captures current resting physical state of the robot to prevent startup jumps).

### Feedback Packet (MCU to Host, 62 bytes)
```
| Header "FB" (2 bytes) | 7 × Actual Positions (28 bytes) | 7 × Actual Velocities (28 bytes) | Error Flags (1 byte) | Version (1 byte) | CRC-16 (2 bytes) |
```
* **Positions Array (motor_pos[7])**: Positions 0-5 in millidegrees, gripper in actual steps from CAN position feedback.
* **Velocities Array (motor_vel[7])**: Velocities 0-5 in millidegrees/sec, gripper is always 0.
* **Error Flags**:
  * Bit 0: Pitch error (joint movement failure).
  * Bit 1: Z-axis error (limit collision detected).
  * Bit 2: Gripper open loop (set when no CAN position feedback from the gripper is received).

---

## 6. How to Run Diagnostics and Control Tools

### Step 1: Physical Setup
1. Mount the STM32 board.
2. Connect the **ST-LINK USB port** (Mini-B) to power up the MCU logic.
3. Connect the **User USB port** (Micro-B) to compile commands from your PC application.
4. Hook up the external high-power supply (e.g., 12V/24V) to power the DC motors.

### Step 2: Set Up Python Environment
Ensure Python 3.x is installed on the host computer. Navigate to the project folder and install dependencies:
```bash
cd E:/arm/stm32_new/stm32_all_magnetic/Stmside
pip install pyserial matplotlib colorama
```

### Step 3: Run Utilities
* **Verify Motor Directions**: Run `verify_motor_directions.py` to test physical feedback alignment. Gently turn joints manually to ensure raw coordinates count upwards in expected directions.
  ```bash
  python verify_motor_directions.py COM15
  ```
* **Launch Control GUI**: Open `test_usb_arm.py` to start monitoring and driving the arm with real-time sliders and graphs.
  ```bash
  python test_usb_arm.py
  ```
* **System Identification & Tuning**: Execute `wrist_diagnose.py` to capture frequency and step responses of the mechanical components. Process results using `tune_pid_interactive.m` to optimize gains.
