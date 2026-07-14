import serial
import struct
import time
import os
import re
import subprocess
import serial.tools.list_ports

BAUD_RATE = 115200
FB_SIZE = 54
CMD_SIZE = 31
ARM_PROTOCOL_VERSION = 1

# Joint Index Mapping
JOINT_PITCH = 3
JOINT_ROLL = 4

def crc16_ccitt(data: bytes) -> int:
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
    ser.write(pack_debug_command())
    time.sleep(0.02)
    raw = get_latest_feedback_frame(ser)
    if raw is not None:
        unpacked = struct.unpack('<2s 6i 6i B B H', raw)
        if unpacked[15] == crc16_ccitt(raw[:52]):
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
    diff = ((diff + 2048) % 4096) - 2048
    return diff

def main():
    print("="*70)
    print("      FULLY AUTOMATED WRIST CALIBRATION & FLASH UTILITY")
    print("="*70)
    
    # Auto-detect STM32 Port
    ports = list(serial.tools.list_ports.comports())
    default_port = None
    for p in ports:
        if "STM32" in p.description or "Virtual ComPort" in p.description or "STLink" in p.description:
            default_port = p.device
            break
    if not default_port and ports:
        default_port = ports[0].device
    if not default_port:
        default_port = "COM15"
        
    print(f"Connecting to {default_port}...")
    try:
        ser = serial.Serial(default_port, BAUD_RATE, timeout=0.1)
        print("Connected successfully.\n")
    except Exception as e:
        print(f"Error opening port: {e}")
        return

    # Clear serial buffer
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    print("Checking communication with board...")
    try:
        init_enc = read_raw_encoders_blocking(ser)
        print(f"Initial raw counts -> Pitch: {init_enc[3]} | Roll: {init_enc[4]}\n")
    except Exception as e:
        print(e)
        ser.close()
        return

    pulse_pwm = 80
    pulse_t = 0.5

    # -------------------------------------------------------------------------
    # PULSE CHANNEL 3 (Pitch Command)
    # -------------------------------------------------------------------------
    print("Pulsing Channel 3 (+80 PWM)...")
    pre_pulse = read_raw_encoders_blocking(ser)
    
    start_t = time.time()
    while time.time() - start_t < pulse_t:
        ser.write(pack_pwm_command(0, 0, 0, pulse_pwm, 0, 0))
        time.sleep(0.02)
    ser.write(pack_pwm_command(0, 0, 0, 0, 0, 0)) # Stop
    time.sleep(0.5)
    
    post_pulse = read_raw_encoders_blocking(ser)
    delta_pitch_ch3 = calculate_delta(pre_pulse[3], post_pulse[3])
    delta_roll_ch3  = calculate_delta(pre_pulse[4], post_pulse[4])
    print(f"  -> Channel 3 Pulse -> Pitch delta: {delta_pitch_ch3} | Roll delta: {delta_roll_ch3}\n")

    # -------------------------------------------------------------------------
    # PULSE CHANNEL 4 (Roll Command)
    # -------------------------------------------------------------------------
    print("Pulsing Channel 4 (+80 PWM)...")
    pre_pulse = read_raw_encoders_blocking(ser)
    
    start_t = time.time()
    while time.time() - start_t < pulse_t:
        ser.write(pack_pwm_command(0, 0, 0, 0, pulse_pwm, 0))
        time.sleep(0.02)
    ser.write(pack_pwm_command(0, 0, 0, 0, 0, 0)) # Stop
    time.sleep(0.5)
    
    post_pulse = read_raw_encoders_blocking(ser)
    delta_pitch_ch4 = calculate_delta(pre_pulse[3], post_pulse[3])
    delta_roll_ch4  = calculate_delta(pre_pulse[4], post_pulse[4])
    print(f"  -> Channel 4 Pulse -> Pitch delta: {delta_pitch_ch4} | Roll delta: {delta_roll_ch4}\n")

    ser.close()

    # -------------------------------------------------------------------------
    # AUTOMATED SIGN AND GAIN DEDUCTION
    # -------------------------------------------------------------------------
    # Encoders are fixed physical units. UP is negative change, LEFT is negative change.
    pitch_sensor_sign = -1
    roll_sensor_sign = -1

    # Correct raw readings with sensor signs to get physical movement direction
    # Positive physical movement = Pitch UP or Roll LEFT
    phys_p_ch3 = delta_pitch_ch3 * pitch_sensor_sign
    phys_p_ch4 = delta_pitch_ch4 * pitch_sensor_sign
    phys_r_ch3 = delta_roll_ch3  * roll_sensor_sign
    phys_r_ch4 = delta_roll_ch4  * roll_sensor_sign

    # Solve closed-loop feedback motor signs
    # Pitch motor sign: s_p = sign(phys_p_ch4 - phys_p_ch3)
    # Roll motor sign: s_r = sign(phys_r_ch4 + phys_r_ch3)
    computed_pitch_motor_sign = 1 if (phys_p_ch3 - phys_p_ch4 > 0) else -1
    computed_roll_motor_sign  = 1 if (phys_r_ch3 + phys_r_ch4 > 0) else -1

    # Plant Gain (ticks/s per PWM)
    b0_ch3_pitch = abs(delta_pitch_ch3) / (pulse_pwm * pulse_t)
    b0_ch3_roll  = abs(delta_roll_ch3)  / (pulse_pwm * pulse_t)
    b0_ch4_pitch = abs(delta_pitch_ch4) / (pulse_pwm * pulse_t)
    b0_ch4_roll  = abs(delta_roll_ch4)  / (pulse_pwm * pulse_t)

    b0_pitch = b0_ch3_pitch + b0_ch4_pitch
    b0_roll  = b0_ch3_roll  + b0_ch4_roll

    # Scale PID gains to maintain loop bandwidth matching the new plant gain
    # original_Kp * original_b0 = target_loop_bandwidth. We keep the target bandwidth constant.
    kp_pitch = 2.5 / b0_pitch if b0_pitch > 0.1 else 1.0
    kp_roll  = 2.5 / b0_roll  if b0_roll > 0.1 else 1.0

    print("="*70)
    print("                  SOLVED CALIBRATION PARAMETERS")
    print("="*70)
    print(f"Pitch Motor Sign:   {computed_pitch_motor_sign}")
    print(f"Roll Motor Sign:    {computed_roll_motor_sign}")
    print(f"Pitch Plant Gain:   {b0_pitch:.3f}")
    print(f"Roll Plant Gain:    {b0_roll:.3f}")
    print(f"Pitch Proportional: {kp_pitch:.3f}")
    print(f"Roll Proportional:  {kp_roll:.3f}")
    print("="*70)

    # -------------------------------------------------------------------------
    # EDIT CONFIGURATION FILE (RobotConfig.h)
    # -------------------------------------------------------------------------
    config_path = r"E:\arm\arm_stm-all-magnetics\Stmside\Core\Inc\RobotConfig.h"
    print(f"Writing solved parameters to {config_path}...")
    
    with open(config_path, 'r', encoding='utf-8') as file:
        content = file.read()
 
    # 1. Update Pitch and Roll configurations in joints array
    # Replace the joints config structure for Pitch
    pitch_pattern = r"(/\*\s*3\s*Pitch\s*\*/\s*\{\s*J_ENC_LINEAR\s*,\s*true\s*,\s*\d+\s*,\s*3\s*,\s*1\s*,\s*)[+-]?\d+(\s*,\s*)[+-]?\d+"
    content = re.sub(pitch_pattern, rf"\g<1>{computed_pitch_motor_sign}\g<2>-1", content)
 
    # Replace the joints config structure for Roll
    roll_pattern = r"(/\*\s*4\s*Roll\s*\*/\s*\{\s*J_ENC_WRAP\s*,\s*true\s*,\s*\d+\s*,\s*4\s*,\s*1\s*,\s*)[+-]?\d+(\s*,\s*)[+-]?\d+"
    content = re.sub(roll_pattern, rf"\g<1>{computed_roll_motor_sign}\g<2>-1", content)
 
    # 2. Update ADRC_b0
    b0_pattern = r"constexpr\s+float\s+ADRC_b0\[6\]\s*=\s*\{[^}]+\};"
    content = re.sub(b0_pattern, f"constexpr float ADRC_b0[6] = {{0.0f, 0.0f, 10.0f, {b0_pitch:.3f}f,  {b0_roll:.3f}f, 0.0f}};", content)
 
    # 3. Update Kp_enc
    kp_pattern = r"constexpr\s+float\s+Kp_enc\[6\]\s*=\s*\{[^}]+\};"
    content = re.sub(kp_pattern, f"constexpr float Kp_enc[6] = {{4.0f,  4.0f,  1.2f,  {kp_pitch:.3f}f,  {kp_roll:.3f}f,  1.0f}};", content)
 
    # Write the updated content back to the file
    with open(config_path, 'w', encoding='utf-8') as file:
        file.write(content)

    print("Successfully updated RobotConfig.h.")

    # -------------------------------------------------------------------------
    # COMPILE & FLASH FIRMWARE
    # -------------------------------------------------------------------------
    print("\n" + "="*70)
    print("                  COMPILING AND FLASHING STM32")
    print("="*70)
    
    toolchain_path = r"C:\ST\STM32CubeIDE_2.0.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin"
    make_path = r"C:\ST\STM32CubeIDE_2.0.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.100.202601091506\tools\bin"
    programmer_path = r"C:\ST\STM32CubeIDE_2.0.0\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.win32_2.2.400.202601091506\tools\bin\STM32_Programmer_CLI.exe"
    
    build_dir = r"E:\arm\arm_stm-all-magnetics\Stmside\Debug"
    
    # Construct the environment with toolchain path included
    env = os.environ.copy()
    env["PATH"] = f"{toolchain_path};{make_path};" + env.get("PATH", "")

    # Run make clean
    print("Running make clean...")
    subprocess.run(["make", "clean"], cwd=build_dir, env=env, shell=True, check=True)

    # Run make
    print("Compiling code (make)...")
    subprocess.run(["make", "-j4", "all"], cwd=build_dir, env=env, shell=True, check=True)

    # Convert to bin
    print("Converting to binary (.bin)...")
    subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", "armmm.elf", "armmm.bin"], cwd=build_dir, env=env, shell=True, check=True)

    # Flash via SWD
    print("Flashing firmware to board via STM32_Programmer_CLI...")
    flash_cmd = [programmer_path, "-c", "port=SWD", "-w", "armmm.bin", "0x08000000", "-rst"]
    subprocess.run(flash_cmd, cwd=build_dir, check=True)

    print("\n" + "="*70)
    print("               AUTO CALIBRATION COMPLETE & SUCCESSFUL!")
    print("="*70)

if __name__ == '__main__':
    main()
