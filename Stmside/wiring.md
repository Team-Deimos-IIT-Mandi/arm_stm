# STM32F407 Robot Arm Wiring Diagram

This document lists all the physical connections between the STM32F407G-DISC1 board and the robotic arm components.

## 1. Motor Control (PWM & Direction)

All motors use a PWM pin for speed control and a standard GPIO pin for direction.

| Joint / Motor | PWM Pin (Timer Channel) | DIR Pin |
| :--- | :--- | :--- |
| **Motor 1 (M1 - Shoulder)** | PE9 (TIM1_CH1) | PE7 |
| **Motor 2 (M2 - Elbow)** | PE11 (TIM1_CH2) | PE8 |
| **Motor 3 (M3 - Wrist Yaw)** | PE13 (TIM1_CH3) | PE10 |
| **Pitch (Wrist Pitch)** | PE14 (TIM1_CH4) | PE12 |
| **Roll (Wrist Roll)** | PA1 (TIM2_CH2) | PE15 |
| **Z-Axis (Vertical Lift)** | PA2 (TIM2_CH3) | PD0 |

---

## 2. Sensor Inputs

### I2C Encoders (M1, M2, M3, Pitch, Roll, Z Feedback)
All AS5600 encoders are connected via a single TCA9548A I2C Multiplexer.

| Bus | Pin | Function |
| :--- | :--- | :--- |
| **I2C1 SCL** | PB6 | Clock to Multiplexer |
| **I2C1 SDA** | PB9 | Data to Multiplexer |

**MUX Channels (configured in RobotConfig.h):**
* **Channel 0**: Motor 1 (M1) Encoder
* **Channel 1**: Motor 2 (M2) Encoder
* **Channel 2**: Motor 3 (M3) Encoder
* **Channel 3**: Pitch Encoder
* **Channel 4**: Roll Encoder
* **Channel 5**: Z-Axis Encoder

---

## 3. Communication & Interfaces

### CAN Bus Interface (Gripper Node)
Connect to your CAN transceiver (e.g., TJA1050 or SN65HVD230) to communicate with the ESP32-S3 Gripper Node.

| Signal | Pin | STM32 Mode |
| :--- | :--- | :--- |
| **CAN RX** | PB8 | CAN1_RX |
| **CAN TX** | PD1 | CAN1_TX |
| **GND** | GND | Common Ground |

*Baud Rate: 500 kbit/s*

### ROS Serial (UART)
Connect this to your ROS host (PC or Raspberry Pi).

| Signal | Pin | STM32 Mode |
| :--- | :--- | :--- |
| **TX** | PC10 | UART4_TX |
| **RX** | PC11 | UART4_RX |
| **GND** | GND | Common Ground |

*Baud Rate: 115200*

### Virtual COM Port (USB CDC)
* **USB User Port (Micro-B)**: Connects to PC/Host for high-speed serial telemetric communication and control via Python scripts.

---

## 4. Status Indicators (Onboard LEDs)

| LED | Pin | Meaning |
| :--- | :--- | :--- |
| **LD4 (Green)** | PD12 | System Connected (Active ROS/USB Comms) |
| **LD5 (Red)** | PD14 | System Disconnected / Watchdog Timeout |

---

## 5. Power Requirements
* **STM32 Board**: Powered via Mini-B USB (ST-LINK).
* **Motors/Servos**: External power supply (usually 12V or 24V) with common ground connected to the STM32 board.
* **Sensors & Encoders**: 3.3V power from the STM32 board.
