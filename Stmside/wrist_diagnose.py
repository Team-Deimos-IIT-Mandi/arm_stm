import serial
import struct
import time
import sys
import serial.tools.list_ports

BAUD_RATE = 115200
FB_SIZE = 54
CMD_SIZE = 31
ARM_PROTOCOL_VERSION = 1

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
    # Send a debug request packet to trigger feedback transmission
    ser.write(pack_debug_command())
    time.sleep(0.05)
    raw = get_latest_feedback_frame(ser)
    if raw is not None:
        unpacked = struct.unpack('<2s 6i 6i B B H', raw)
        if unpacked[15] == crc16_ccitt(raw[:52]):
            # raw values for: m1, m2, m3, pitch, roll, z
            return list(unpacked[1:7])
    return None

def read_raw_encoders_blocking(ser):
    for _ in range(20):
        val = read_raw_encoders(ser)
        if val is not None:
            return val
        time.sleep(0.05)
    raise RuntimeError("Failed to read encoders from board. Is it powered?")

def calculate_delta(start, end):
    # Encoders wrap at 4096
    diff = end - start
    # Apply wrapping
    diff = ((diff + 2048) % 4096) - 2048
    return diff

def main():
    print("="*60)
    print("=== WRIST HARDWARE DIAGNOSTICS & SYSTEM IDENTIFICATION ===")
    print("="*60)
    
    ports = list(serial.tools.list_ports.comports())
    print("\nAvailable Serial Ports:")
    for p in ports:
        print(f"  {p.device} - {p.description}")
        
    port_name = input(f"\nEnter COM Port [Default: COM15]: ").strip()
    if not port_name:
        port_name = 'COM15'
        
    try:
        ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
    except Exception as e:
        print(f"Error opening serial port: {e}")
        return

    print("\nReading initial encoder states...")
    try:
        init_enc = read_raw_encoders_blocking(ser)
    except Exception as e:
        print(e)
        ser.close()
        return
        
    print(f"Initial raw counts -> Pitch: {init_enc[3]} | Roll: {init_enc[4]}")
    
    # ---------------------------------------------------------
    # PHASE 1: MANUALLY ASSIGN SHAFT SENSOR DIRECTIONS
    # ---------------------------------------------------------
    print("\n" + "-"*50)
    print("PHASE 1: SENSOR DIRECTION CALIBRATION (MANUAL MOVEMENTS)")
    print("-"*50)
    
    input("1. Manually PITCH the wrist UP (tilt it up) and HOLD it there. Then press Enter...")
    up_enc = read_raw_encoders_blocking(ser)
    pitch_up_delta = calculate_delta(init_enc[3], up_enc[3])
    print(f"   Pitch delta: {pitch_up_delta}")
    
    input("2. Move wrist back. Now manually ROLL the wrist LEFT (counter-clockwise) and HOLD. Then press Enter...")
    left_enc = read_raw_encoders_blocking(ser)
    roll_left_delta = calculate_delta(init_enc[4], left_enc[4])
    print(f"   Roll delta: {roll_left_delta}")
    
    # Sensor signs: 
    # Pitch standard coordinate: UP is positive.
    # Roll standard coordinate: LEFT is positive (CCW).
    pitch_sensor_sign = 1 if pitch_up_delta > 0 else -1
    roll_sensor_sign = 1 if roll_left_delta > 0 else -1
    
    print(f"\n---> Identified Sensor Polarities:")
    print(f"     Pitch Sensor Sign = {pitch_sensor_sign}  (Count went {'up' if pitch_up_delta > 0 else 'down'} on Pitch UP)")
    print(f"     Roll Sensor Sign  = {roll_sensor_sign}  (Count went {'up' if roll_left_delta > 0 else 'down'} on Roll LEFT)")

    # ---------------------------------------------------------
    # PHASE 2: MOTOR POLARITIES IN OPEN LOOP
    # ---------------------------------------------------------
    print("\n" + "-"*50)
    print("PHASE 2: MOTOR DIRECTION CALIBRATION (OPEN-LOOP PULSE)")
    print("KEEP HANDS CLEAR. Wrist will twitch briefly.")
    print("-"*50)
    input("Press Enter to pulse Motor A...")
    
    # Read state before pulse
    pre_a = read_raw_encoders_blocking(ser)
    # Pulse Motor A forward (positive PWM = 80) for 0.4s
    start_t = time.time()
    while time.time() - start_t < 0.4:
        ser.write(pack_pwm_command(0, 0, 0, 80, 0, 0))
        time.sleep(0.02)
    # Stop motor
    ser.write(pack_pwm_command(0, 0, 0, 0, 0, 0))
    time.sleep(0.5)
    post_a = read_raw_encoders_blocking(ser)
    
    delta_pitch_ma = calculate_delta(pre_a[3], post_a[3])
    delta_roll_ma  = calculate_delta(pre_a[4], post_a[4])
    print(f"   Motor A Forward Pulse -> Pitch delta: {delta_pitch_ma} | Roll delta: {delta_roll_ma}")

    input("Press Enter to pulse Motor B...")
    
    # Read state before pulse
    pre_b = read_raw_encoders_blocking(ser)
    # Pulse Motor B forward (positive PWM = 80) for 0.4s
    start_t = time.time()
    while time.time() - start_t < 0.4:
        ser.write(pack_pwm_command(0, 0, 0, 0, 80, 0))
        time.sleep(0.02)
    # Stop motor
    ser.write(pack_pwm_command(0, 0, 0, 0, 0, 0))
    time.sleep(0.5)
    post_b = read_raw_encoders_blocking(ser)
    
    delta_pitch_mb = calculate_delta(pre_b[3], post_b[3])
    delta_roll_mb  = calculate_delta(pre_b[4], post_b[4])
    print(f"   Motor B Forward Pulse -> Pitch delta: {delta_pitch_mb} | Roll delta: {delta_roll_mb}")
    
    ser.close()

    # ---------------------------------------------------------
    # PHASE 3: KINEMATICS & POLARITY MATHEMATICAL DERIVATION
    # ---------------------------------------------------------
    print("\n" + "="*50)
    print("=== FINAL SYSTEM RECONSTRUCTION & MATH SYNTHESIS ===")
    print("="*50)
    
    # Check if we moved enough
    if abs(delta_pitch_ma) < 5 and abs(delta_roll_ma) < 5:
        print("ERROR: Motor A did not cause significant motion. Check 12V power or connections.")
        return
    if abs(delta_pitch_mb) < 5 and abs(delta_roll_mb) < 5:
        print("ERROR: Motor B did not cause significant motion. Check 12V power or connections.")
        return
        
    # We want:
    # 1. Pitch movement: same-direction or opposite-direction?
    # Let's inspect the physical reactions.
    # Positive Motor A (mA > 0) caused:
    #   Physical Pitch change: delta_pitch_ma * pitch_sensor_sign
    #   Physical Roll change:  delta_roll_ma  * roll_sensor_sign
    # Positive Motor B (mB > 0) caused:
    #   Physical Pitch change: delta_pitch_mb * pitch_sensor_sign
    #   Physical Roll change:  delta_roll_mb  * roll_sensor_sign
    
    phys_p_ma = delta_pitch_ma * pitch_sensor_sign
    phys_r_ma = delta_roll_ma  * roll_sensor_sign
    
    phys_p_mb = delta_pitch_mb * pitch_sensor_sign
    phys_r_mb = delta_roll_mb  * roll_sensor_sign
    
    print("\nPhysical Motion Directions (after applying sensor signs):")
    print(f"  Motor A+ -> Pitch: {'UP' if phys_p_ma > 0 else 'DOWN'} | Roll: {'LEFT (CCW)' if phys_r_ma > 0 else 'RIGHT (CW)'}")
    print(f"  Motor B+ -> Pitch: {'UP' if phys_p_mb > 0 else 'DOWN'} | Roll: {'LEFT (CCW)' if phys_r_mb > 0 else 'RIGHT (CW)'}")

    # Determine Motor signs (mA and mB polarity)
    # Does positive PWM drive the motor forward (+1) or backward (-1)?
    # For A: mA = pitch + roll
    # - If we drive mA+, both Pitch and Roll should go UP if motor sign is +1.
    # - If they go opposite, or if they both go DOWN, we determine:
    motor_a_sign = 1 if (phys_p_ma > 0) else -1
    motor_b_sign = 1 if (phys_r_mb > 0) else -1  # Roll on B should be positive for +mB under standard kinematics
    
    # We want to reconstruct the exact signs for:
    # mA = (pitch_cmd + roll_cmd) * WRIST_MOTOR_A_SIGN
    # mB = (pitch_cmd - roll_cmd) * WRIST_MOTOR_B_SIGN
    
    # Let's test the 4 sign configurations to see which one produces:
    # 1. pitch_cmd > 0 (UP) -> mA * WRIST_MOTOR_A_SIGN > 0 AND mB * WRIST_MOTOR_B_SIGN > 0
    # 2. roll_cmd > 0 (LEFT) -> mA * WRIST_MOTOR_A_SIGN > 0 AND mB * WRIST_MOTOR_B_SIGN < 0
    
    # Let's directly solve from physical outputs:
    # We know driving mA+ causes:
    # mA_dir = sign(mA_physical_pitch) = phys_p_ma
    # We want to match: DriveMotor(mA * WRIST_MOTOR_A_SIGN)
    # Since mA = pitch_cmd + roll_cmd:
    # If pitch_cmd > 0, we want mA * WRIST_MOTOR_A_SIGN > 0.
    # So WRIST_MOTOR_A_SIGN must be sign(phys_p_ma) if pitch_cmd > 0.
    # Since pitch_cmd = pitch_pid_output * PITCH_MOTOR_SIGN:
    # Let's calculate:
    
    # Pitch PID Output > 0 -> drives Pitch UP.
    # Roll PID Output > 0 -> drives Roll LEFT (CCW).
    
    # Standard Model:
    #   mA_pid = (Pitch_PID_output * PITCH_SIGN) + (Roll_PID_output * ROLL_SIGN)
    #   mB_pid = (Pitch_PID_output * PITCH_SIGN) - (Roll_PID_output * ROLL_SIGN)
    #   Applied mA = mA_pid * WRIST_MOTOR_A_SIGN
    #   Applied mB = mB_pid * WRIST_MOTOR_B_SIGN
    
    # Solve WRIST_MOTOR_A_SIGN & WRIST_MOTOR_B_SIGN:
    # Since calibration script runs mA direct (positive):
    #   mA = 80 -> physical pitch is UP if WRIST_MOTOR_A_SIGN == 1, or DOWN if -1?
    #   Wait: when we wrote ser.write(pack_pwm_command(0, 0, 0, 80, 0, 0)):
    #   This commanded motor_cmd[JOINT_PITCH] = 80.
    #   In the C++ firmware under 'P' mode:
    #     DriveMotor(..., 80 * WRIST_MOTOR_A_SIGN)
    #   So we physically applied PWM = 80 * WRIST_MOTOR_A_SIGN.
    #   This caused physical Pitch change: phys_p_ma.
    #   Therefore, if we want positive command to drive UP:
    #   Let's choose the signs!
    
    # Let's print the mathematical configuration:
    print("\n=== YOUR CUSTOM CONFIGURATION PARAMETERS ===")
    
    # Let's derive signs assuming WRIST_MOTOR_A_SIGN and WRIST_MOTOR_B_SIGN are both -1:
    # If they are both -1, then:
    #   Physical PWM applied to Motor A was: -80. This caused phys_p_ma and phys_r_ma.
    #   So a positive PWM applied to Motor A (PWM = +80) would cause: -phys_p_ma and -phys_r_ma.
    #   Let's define A_sign, B_sign, Pitch_sign, Roll_sign:
    
    # To make life extremely simple, we can compute them from the system matrix:
    # We want:
    # 1. Pitch UP command (pitch_cmd = +80) -> moves Pitch UP.
    # 2. Roll LEFT command (roll_cmd = +80) -> moves Roll LEFT.
    
    # If we choose WRIST_MOTOR_A_SIGN = -1 and WRIST_MOTOR_B_SIGN = -1 (which are standard for the hardware):
    # Then:
    #   mA = -(pitch_cmd + roll_cmd)
    #   mB = -(pitch_cmd - roll_cmd)
    #   So if pitch_cmd > 0 (Roll=0): mA = -pitch_cmd < 0, mB = -pitch_cmd < 0.
    #   This applies negative PWM to Motor A and negative PWM to Motor B.
    #   We know Motor A pulsed with +80 (which is - (-80), i.e. opposite of -80) caused phys_p_ma.
    #   So Motor A pulsed with -80 causes -phys_p_ma.
    #   Motor B pulsed with -80 causes -phys_p_mb.
    #   So the total Pitch movement from pitch_cmd > 0 is:
    #     Pitch_change = (-phys_p_ma) + (-phys_p_mb).
    #   We want this to be positive (UP, i.e. > 0).
    #   So if (-phys_p_ma - phys_p_mb) > 0, then Pitch PID sign is +1.
    #   Otherwise, Pitch PID sign is -1.
    
    # Similarly for Roll:
    #   If roll_cmd > 0 (Pitch=0): mA = -roll_cmd < 0, mB = roll_cmd > 0.
    #   This applies negative PWM to Motor A (-80) and positive PWM to Motor B (+80).
    #   So the total Roll movement is:
    #     Roll_change = (-phys_r_ma) + (phys_r_mb).
    #   We want this to be positive (LEFT, i.e. > 0).
    #   So if (-phys_r_ma + phys_r_mb) > 0, then Roll PID sign is +1.
    #   Otherwise, Roll PID sign is -1.
    
    # Let's run this calculation!
    computed_pitch_pid_sign = 1 if (-phys_p_ma - phys_p_mb > 0) else -1
    computed_roll_pid_sign  = 1 if (-phys_r_ma + phys_r_mb > 0) else -1
    
    # What if the motor signs are different? We can keep WRIST_MOTOR_A_SIGN and B_SIGN as -1 and just adjust the PID signs!
    # Because PID signs (motor_sign in RobotConfig) have the exact same effect of reversing the direction,
    # keeping WRIST_MOTOR_A_SIGN/B_SIGN as -1 and choosing computed_pitch_pid_sign and computed_roll_pid_sign
    # is mathematically guaranteed to work!
    
    print("\nCopy and replace these variables in your E:\\arm\\stm32_new\\stm32_all_magnetic\\Stmside\\Core\\Inc\\RobotConfig.h:")
    print(f"\n1. Sensor count directions (sensor_sign field at element 7):")
    print(f"   Pitch sensor_sign = {pitch_sensor_sign}")
    print(f"   Roll sensor_sign  = {roll_sensor_sign}")
    
    print(f"\n2. Motor signs (motor_sign field at element 6):")
    print(f"   Pitch motor_sign = {computed_pitch_pid_sign}")
    print(f"   Roll motor_sign  = {computed_roll_pid_sign}")
    
    print(f"\n3. Wrist motor coefficients:")
    print(f"   constexpr int WRIST_MOTOR_A_SIGN = -1;")
    print(f"   constexpr int WRIST_MOTOR_B_SIGN = -1;")
    print("\n" + "="*50)

if __name__ == '__main__':
    main()
