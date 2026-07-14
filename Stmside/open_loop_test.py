import serial
import struct
import time
import sys
import serial.tools.list_ports

BAUD_RATE = 115200
FB_SIZE = 54
CMD_SIZE = 31
ARM_PROTOCOL_VERSION = 1

# Joint Index Mapping
JOINT_PITCH = 3
JOINT_ROLL  = 4

def crc16_ccitt(data: bytes) -> int:
    """CRC-16/CCITT-FALSE implementation matching STM32 firmware."""
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8) & 0xFFFF
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc

def pack_pwm_command(m1, m2, m3, pitch, roll, z) -> bytes:
    """Pack an open-loop PWM command frame ('P' mode)."""
    header = b'PT'
    partial = struct.pack('<2s 6i B B', 
                          header, 
                          int(m1), int(m2), int(m3), 
                          int(pitch), int(roll), int(z), 
                          0, 
                          ARM_PROTOCOL_VERSION)
    crc = crc16_ccitt(partial)
    return struct.pack('<2s 6i B B H c', 
                       header, 
                       int(m1), int(m2), int(m3), 
                       int(pitch), int(roll), int(z), 
                       0, 
                       ARM_PROTOCOL_VERSION, 
                       crc, 
                       b'\n')

def pack_debug_command() -> bytes:
    """Pack a debug/feedback request command frame ('D' mode)."""
    header = b'DT'
    partial = struct.pack('<2s 6i B B', header, 0,0,0,0,0,0, 0, ARM_PROTOCOL_VERSION)
    crc = crc16_ccitt(partial)
    return struct.pack('<2s 6i B B H c', header, 0,0,0,0,0,0, 0, ARM_PROTOCOL_VERSION, crc, b'\n')

def get_latest_feedback_frame(ser) -> bytes:
    try:
        in_waiting = ser.in_waiting
        if in_waiting < FB_SIZE:
            return None
        data = ser.read(in_waiting)
        idx = data.rfind(b'FB')
        while idx != -1:
            if len(data) - idx >= FB_SIZE:
                return data[idx : idx + FB_SIZE]
            idx = data.rfind(b'FB', 0, idx)
    except Exception:
        pass
    return None

def read_raw_encoders(ser):
    ser.write(pack_debug_command())
    time.sleep(0.02)
    raw = get_latest_feedback_frame(ser)
    if raw is not None:
        unpacked = struct.unpack('<2s 6i 6i B B H', raw)
        if unpacked[15] == crc16_ccitt(raw[:52]):
            # Return raw values for: m1, m2, m3, pitch, roll, z
            return list(unpacked[1:7])
    return None

def read_raw_encoders_blocking(ser):
    for _ in range(30):
        val = read_raw_encoders(ser)
        if val is not None:
            return val
        time.sleep(0.03)
    raise RuntimeError("Communication Timeout: Could not read encoders. Check connection/power.")

def calculate_delta(start, end):
    diff = end - start
    # Apply raw 4096-tick wrapping
    diff = ((diff + 2048) % 4096) - 2048
    return diff

def main():
    print("="*70)
    print("      WRIST ACTUATOR & SENSOR CALIBRATION (OPEN-LOOP)")
    
    
    print("="*70)
    
    # Auto-detect STM32 Virtual Com Port
    ports = list(serial.tools.list_ports.comports())
    default_port = None
    print("\nDetected Ports:")
    for p in ports:
        print(f"  {p.device} - {p.description}")
        if "STM32" in p.description or "Virtual ComPort" in p.description or "STLink" in p.description:
            default_port = p.device
            
    if not default_port and ports:
        default_port = ports[0].device
    if not default_port:
        default_port = "COM15"
        
    port_name = input(f"\nEnter COM Port [Default: {default_port}]: ").strip()
    if not port_name:
        port_name = default_port
        
    try:
        ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
        print(f"Connected to {port_name} successfully.\n")
    except Exception as e:
        print(f"Error opening port {port_name}: {e}")
        return

    # Clear serial buffer
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    print("Checking communication with board...")
    try:
        init_enc = read_raw_encoders_blocking(ser)
        print(f"Connection OK! Initial raw counts -> Pitch: {init_enc[JOINT_PITCH]} | Roll: {init_enc[JOINT_ROLL]}\n")
    except Exception as e:
        print(e)
        ser.close()
        return

    # -------------------------------------------------------------------------
    # STEP 1: SENSOR POLARITY IDENTIFICATION
    # -------------------------------------------------------------------------
    print("-"*60)
    print("STEP 1: SENSOR DIRECTION CALIBRATION")
    print("We need to determine the count directions of the physical encoders.")
    print("-"*60)
    
    input("-> Manually tilt the wrist UP (Pitch UP) and HOLD it. Then press Enter...")
    up_enc = read_raw_encoders_blocking(ser)
    pitch_up_delta = calculate_delta(init_enc[JOINT_PITCH], up_enc[JOINT_PITCH])
    print(f"   Pitch encoder change: {pitch_up_delta} ticks")
    
    input("-> Move it back, then manually twist the wrist LEFT (Roll CCW) and HOLD. Then press Enter...")
    left_enc = read_raw_encoders_blocking(ser)
    roll_left_delta = calculate_delta(init_enc[JOINT_ROLL], left_enc[JOINT_ROLL])
    print(f"   Roll encoder change: {roll_left_delta} ticks")
    
    # Identify encoder count directions
    # Pitch standard: UP is positive
    # Roll standard: CCW (left) is positive
    pitch_sensor_sign = 1 if pitch_up_delta > 0 else -1
    roll_sensor_sign  = 1 if roll_left_delta > 0 else -1
    
    print(f"\nIdentified Sensor Directions:")
    print(f"  * Pitch Sensor Sign = {pitch_sensor_sign} ({'positive' if pitch_up_delta > 0 else 'negative'} on Pitch UP)")
    print(f"  * Roll Sensor Sign  = {roll_sensor_sign} ({'positive' if roll_left_delta > 0 else 'negative'} on Roll LEFT)")

    # -------------------------------------------------------------------------
    # STEP 2: OPEN-LOOP MOTOR PULSING
    # -------------------------------------------------------------------------
    print("\n" + "-"*60)
    print("STEP 2: OPEN-LOOP MOTOR DIRECTION AND GAIN CALIBRATION")
    print("WARNING: The wrist will briefly twitch during the pulses.")
    print("Ensure the wrist is free to move in all directions.")
    print("-"*60)
    
    input("Press Enter to pulse command channel 3 (sent to JOINT_PITCH)...")
    pre_pulse3 = read_raw_encoders_blocking(ser)
    
    # Send +80 PWM to command channel 3 for 0.4s
    pulse_t = 0.4
    start_t = time.time()
    while time.time() - start_t < pulse_t:
        ser.write(pack_pwm_command(0, 0, 0, 80, 0, 0))
        time.sleep(0.02)
    ser.write(pack_pwm_command(0, 0, 0, 0, 0, 0)) # Stop
    time.sleep(0.5)
    post_pulse3 = read_raw_encoders_blocking(ser)
    
    delta_pitch_ch3 = calculate_delta(pre_pulse3[JOINT_PITCH], post_pulse3[JOINT_PITCH])
    delta_roll_ch3  = calculate_delta(pre_pulse3[JOINT_ROLL], post_pulse3[JOINT_ROLL])
    print(f"   Channel 3 Pulse -> Pitch delta: {delta_pitch_ch3} | Roll delta: {delta_roll_ch3}")
    
    input("Press Enter to pulse command channel 4 (sent to JOINT_ROLL)...")
    pre_pulse4 = read_raw_encoders_blocking(ser)
    
    # Send +80 PWM to command channel 4 for 0.4s
    start_t = time.time()
    while time.time() - start_t < pulse_t:
        ser.write(pack_pwm_command(0, 0, 0, 0, 80, 0))
        time.sleep(0.02)
    ser.write(pack_pwm_command(0, 0, 0, 0, 0, 0)) # Stop
    time.sleep(0.5)
    post_pulse4 = read_raw_encoders_blocking(ser)
    
    delta_pitch_ch4 = calculate_delta(pre_pulse4[JOINT_PITCH], post_pulse4[JOINT_PITCH])
    delta_roll_ch4  = calculate_delta(pre_pulse4[JOINT_ROLL], post_pulse4[JOINT_ROLL])
    print(f"   Channel 4 Pulse -> Pitch delta: {delta_pitch_ch4} | Roll delta: {delta_roll_ch4}")
    
    ser.close()

    # -------------------------------------------------------------------------
    # STEP 3: MATHEMATICAL SYNTHESIS
    # -------------------------------------------------------------------------
    print("\n" + "="*60)
    print("=== CALIBRATION RESULTS & RECOMMENDED PARAMETERS ===")
    print("="*60)
    
    # Sanity checks
    if abs(delta_pitch_ch3) < 4 and abs(delta_roll_ch3) < 4:
        print("ERROR: Channel 3 did not cause significant motion. Verify power / wiring.")
        return
    if abs(delta_pitch_ch4) < 4 and abs(delta_roll_ch4) < 4:
        print("ERROR: Channel 4 did not cause significant motion. Verify power / wiring.")
        return
        
    # Scale changes by identified sensor count directions to get physical motion signs
    phys_p_ch3 = delta_pitch_ch3 * pitch_sensor_sign
    phys_r_ch3 = delta_roll_ch3  * roll_sensor_sign
    phys_p_ch4 = delta_pitch_ch4 * pitch_sensor_sign
    phys_r_ch4 = delta_roll_ch4  * roll_sensor_sign

    print(f"\nPhysical movements (sensor-corrected):")
    print(f"  * Channel 3+ -> Pitch: {'UP' if phys_p_ch3 > 0 else 'DOWN'} | Roll: {'LEFT (CCW)' if phys_r_ch3 > 0 else 'RIGHT (CW)'}")
    print(f"  * Channel 4+ -> Pitch: {'UP' if phys_p_ch4 > 0 else 'DOWN'} | Roll: {'LEFT (CCW)' if phys_r_ch4 > 0 else 'RIGHT (CW)'}")

    # Determine motor sign polarities.
    # In RobotCore.cpp, the commands applied under P-mode are:
    #   DriveMotor(..., command_pitch * WRIST_MOTOR_A_SIGN)
    #   DriveMotor(..., command_roll * WRIST_MOTOR_B_SIGN)
    #
    # With swapped pins, Channel 3 is wired to Motor B (mB) and Channel 4 is wired to Motor A (mA).
    # Since:
    #   mA = roll_cmd + pitch_cmd
    #   mB = roll_cmd - pitch_cmd
    # We want:
    # 1. Pitch UP (pitch_cmd > 0) -> mA > 0 and mB < 0.
    #    So we want Motor A to turn forward, Motor B to turn backward.
    # 2. Roll LEFT (roll_cmd > 0) -> mA > 0 and mB > 0.
    #    So we want Motor A to turn forward, Motor B to turn forward.
    #
    # Let's derive the signs to ensure a positive command results in correct joint motion direction.
    # We can determine the motor sign parameters:
    computed_pitch_motor_sign = 1 if (phys_p_ch4 - phys_p_ch3 > 0) else -1
    computed_roll_motor_sign  = 1 if (phys_r_ch4 + phys_r_ch3 > 0) else -1
    
    # Calculate Plant Gain b0 (ticks/s per PWM)
    # Velocity = delta / duration. Gain = Velocity / PWM.
    # Since PWM applied is 80:
    pwm_val = 80.0
    b0_ch3_pitch = abs(delta_pitch_ch3) / (pwm_val * pulse_t)
    b0_ch3_roll  = abs(delta_roll_ch3)  / (pwm_val * pulse_t)
    b0_ch4_pitch = abs(delta_pitch_ch4) / (pwm_val * pulse_t)
    b0_ch4_roll  = abs(delta_roll_ch4)  / (pwm_val * pulse_t)
    
    # The effective joint b0 is the combined response to differential commands:
    b0_pitch = b0_ch3_pitch + b0_ch4_pitch
    b0_roll  = b0_ch3_roll  + b0_ch4_roll
    
    print("\n--- NEW CONFIGURATION VALUES FOR RobotConfig.h ---")
    print(f"// Joint Index 3 (Pitch) Config Structure:")
    print(f"// 5. output_sign = 1")
    print(f"// 6. motor_sign  = {computed_pitch_motor_sign}")
    print(f"// 7. sensor_sign = {pitch_sensor_sign}")
    print(f"\n// Joint Index 4 (Roll) Config Structure:")
    print(f"// 5. output_sign = 1")
    print(f"// 6. motor_sign  = {computed_roll_motor_sign}")
    print(f"// 7. sensor_sign = {roll_sensor_sign}")
    
    print("\n--- NEW ADRC TUNING CONSTANTS ---")
    print(f"constexpr float ADRC_b0[6] = {{ 0.0f, 0.0f, 10.0f, {b0_pitch:.3f}f, {b0_roll:.3f}f, 0.0f }};")
    print(f"constexpr float ADRC_wo[6] = {{ 0.0f, 0.0f,  8.0f,  8.000f,  8.000f, 0.0f }};  // Observer Bandwidth")
    print(f"constexpr float ADRC_wc[6] = {{ 0.0f, 0.0f,  2.5f,  2.500f,  2.500f, 0.0f }};  // Controller Bandwidth")
    
    print("\n--- NEW PID TUNING CONSTANTS (For PID mode fallback) ---")
    # Recommended Kp based on the new b0 to match original bandwidth target
    kp_pitch = (2.5 / b0_pitch) if b0_pitch > 0.01 else 2.0
    kp_roll  = (2.5 / b0_roll) if b0_roll > 0.01 else 2.0
    print(f"constexpr float Kp_enc[6] = {{ 4.0f, 4.0f, 1.2f, {kp_pitch:.3f}f, {kp_roll:.3f}f, 1.0f }};")
    print(f"constexpr float Ki_enc[6] = {{ 2.0f, 2.0f, 1.8f, 0.020f, 0.020f, 0.05f }};")
    print(f"constexpr float Kd_enc[6] = {{ 0.05f, 0.05f, 0.08f, 0.050f, 0.050f, 0.1f }};")
    
    print("\n" + "="*60)

if __name__ == '__main__':
    main()
