#include <AccelStepper.h>
#include "driver/twai.h" // CAN Driver (ESP32 Specific - STM uses its own HAL equivalent)
#include "can.h"

// --- Pin Definitions ---
#define M1_PIN1 1
#define M1_PIN3 3
#define M1_PIN2 2
#define M1_PIN4 4
#define M2_PIN1 10
#define M2_PIN3 8
#define M2_PIN2 9
#define M2_PIN4 7

// CAN Pins (Default S3 Native Pins)
#define CAN_TX_IO GPIO_NUM_6
#define CAN_RX_IO GPIO_NUM_5

// --- Objects ---
AccelStepper stepper1(AccelStepper::HALF4WIRE, M1_PIN1, M1_PIN3, M1_PIN2, M1_PIN4);
AccelStepper stepper2(AccelStepper::HALF4WIRE, M2_PIN1, M2_PIN3, M2_PIN2, M2_PIN4);

const int MAX_SPEED = 1000;
const int ACCELERATION = 500;
bool emergencyStop = false;
const int MAX_INPUT_LENGTH = 32;
char inputBuffer[MAX_INPUT_LENGTH];
int inputPos = 0;

// --- Position feedback rate ---
const unsigned long FB_INTERVAL_MS = 100; // 10 Hz position reports
unsigned long lastFbTime = 0;

// --- CAN comms watchdog ---
const unsigned long CAN_TIMEOUT_MS = 3000; // e-stop if no CAN cmd for 3s
unsigned long lastCanCmdTime = 0;
bool canTimeoutTriggered = false;

void setupCAN() {
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_IO, CAN_RX_IO, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) twai_start();
}

// --- Position Feedback over CAN (ESP32 → STM32) ---
void sendPositionFeedback() {
    CanProtocol::PositionFeedback fb;
    fb.m1 = (int16_t)stepper1.currentPosition();
    fb.m2 = (int16_t)stepper2.currentPosition();
    uint8_t data[4];
    CanProtocol::pack(fb, data);

    twai_message_t msg = {};
    msg.identifier = CanProtocol::ID_POSITION_FB;
    msg.data_length_code = CanProtocol::POSITION_FB_DLC;
    msg.flags = 0;
    memcpy(msg.data, data, 4);
    twai_transmit(&msg, 0); // non-blocking, drop if TX queue full
}

// Portable safe emergency stop
void triggerEmergencyStop() {
    emergencyStop = true;
    
    // Stop the trajectory and overwrite the target to the current position
    // This prevents sudden movement on reset
    stepper1.stop();
    stepper1.setCurrentPosition(stepper1.currentPosition());
    stepper2.stop();
    stepper2.setCurrentPosition(stepper2.currentPosition());
    
    // De-energize motor coils to allow manual backdriving and prevent overheating
    stepper1.disableOutputs();
    stepper2.disableOutputs();

    // Send final position so STM32 knows where we stopped
    sendPositionFeedback();
}

// Portable safe reset
void clearEmergencyStop() {
    emergencyStop = false;
    canTimeoutTriggered = false;
    
    // Re-enable output pins so drivers can receive steps again
    stepper1.enableOutputs();
    stepper2.enableOutputs();
}

// Absolute positioning — moveTo() is idempotent for same target
void executeCommand(int m1, int m2) {
    if (emergencyStop) return;
    stepper1.moveTo(m1);
    stepper2.moveTo(m2);
    Serial.printf("EXEC >> M1 moveTo:%d  M2 moveTo:%d\n", m1, m2);
}

void setup() {
    Serial.begin(115200);
    setupCAN();

    stepper1.setMaxSpeed(MAX_SPEED);
    stepper1.setAcceleration(ACCELERATION);
    stepper2.setMaxSpeed(MAX_SPEED);
    stepper2.setAcceleration(ACCELERATION);

    lastCanCmdTime = millis();
}

void loop() {
    // --- PORT 1: Handle Native USB Input (Non-Blocking, Safe parsing) ---
    while (Serial.available() > 0) {
        char inChar = Serial.read();

        // Process only when we hit a newline
        if (inChar == '\n') {
            if (inputPos > 0) {
                inputBuffer[inputPos] = '\0'; // Null-terminate
                
                // Trim leading spaces/tabs without dynamic allocations
                char* trimmedPtr = inputBuffer;
                while (*trimmedPtr == ' ' || *trimmedPtr == '\t') {
                    trimmedPtr++;
                }
                
                // Trim trailing spaces/tabs/carriage-returns
                int len = strlen(trimmedPtr);
                while (len > 0 && (trimmedPtr[len - 1] == ' ' || trimmedPtr[len - 1] == '\t' || trimmedPtr[len - 1] == '\r')) {
                    trimmedPtr[--len] = '\0';
                }

                if (strcmp(trimmedPtr, "k") == 0) {
                    triggerEmergencyStop();
                } 
                else if (strcmp(trimmedPtr, "x") == 0) {
                    clearEmergencyStop();
                } 
                else {
                    int m1, m2;
                    if (sscanf(trimmedPtr, "%d %d", &m1, &m2) == 2) {
                        executeCommand(m1, m2);
                    }
                }
                inputPos = 0; // Reset buffer for the next command
            }
        }
        // Accumulate input characters, bypassing carriage returns to handle CRLF endings
        else if (inChar != '\r' && inputPos < MAX_INPUT_LENGTH - 1) {
            inputBuffer[inputPos++] = inChar;
        }
    }

    // --- PORT 2: Handle CAN Bus Input (Non-Blocking, Draining RX Queue) ---
    twai_message_t message;
    
    // Drain all pending messages to avoid RX queue overflow
    while (twai_receive(&message, 0) == ESP_OK) {
        if (message.identifier == CanProtocol::ID_ESTOP_SET) {
            triggerEmergencyStop();
        } 
        else if (message.identifier == CanProtocol::ID_ESTOP_CLEAR) {
            clearEmergencyStop();
        } 
        else if (message.identifier == CanProtocol::ID_MOTION_CMD &&
                 message.data_length_code == CanProtocol::MOTION_CMD_DLC) {
            CanProtocol::MotionCommand cmd = CanProtocol::unpack(message.data);
            executeCommand(cmd.m1, cmd.m2);
            lastCanCmdTime = millis();

            // Immediate ACK: send current position right after receiving a cmd
            sendPositionFeedback();
        }
    }

    // --- CAN Comms Watchdog ---
    // If STM32 stops sending (crash, cable disconnect), safe-stop the gripper
    if (!emergencyStop && !canTimeoutTriggered && (millis() - lastCanCmdTime > CAN_TIMEOUT_MS)) {
        canTimeoutTriggered = true;
        triggerEmergencyStop();
        Serial.println("CAN TIMEOUT: No commands received, emergency stop triggered.");
    }

    // --- Motor Updates ---
    if (!emergencyStop) {
        stepper1.run();
        stepper2.run();
    }

    // --- Periodic Position Feedback (10 Hz) ---
    if (millis() - lastFbTime > FB_INTERVAL_MS) {
        sendPositionFeedback();
        lastFbTime = millis();
    }
}
