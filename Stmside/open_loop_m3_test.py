import serial
import struct
import time
import sys
import serial.tools.list_ports

BAUD_RATE = 115200
FB_SIZE = 54
CMD_SIZE = 31
ARM_PROTOCOL_VERSION = 1

# Joint Index Mapping for Motor 3
JOINT_M3 = 2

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
    print("="*60)
    print("           MOTOR 3 (M3) OPEN-LOOP DIRECTION TEST")
    print("="*60)
    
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
        print(f"Connection OK! Initial raw M3 count -> {init_enc[JOINT_M3]}\n")
    except Exception as e:
        print(e)
        ser.close()
        return

    pulse_pwm = 80
    pulse_t = 0.5

    # -------------------------------------------------------------------------
    # TEST DIRECTION 1: FORWARD (+80 PWM)
    # -------------------------------------------------------------------------
    print("-"*60)
    print(f"TEST 1: Pulse M3 FORWARD (+{pulse_pwm} PWM)")
    print("Ensure M3 has room to move. Wrist/arm may twitch.")
    print("-"*60)
    input("Press Enter to start FORWARD pulse...")
    
    pre_pulse = read_raw_encoders_blocking(ser)
    
    # Pulse Motor 3 forward
    start_t = time.time()
    while time.time() - start_t < pulse_t:
        ser.write(pack_pwm_command(0, 0, pulse_pwm, 0, 0, 0))
        time.sleep(0.02)
    ser.write(pack_pwm_command(0, 0, 0, 0, 0, 0)) # Stop
    time.sleep(0.5)
    
    post_pulse = read_raw_encoders_blocking(ser)
    delta_fwd = calculate_delta(pre_pulse[JOINT_M3], post_pulse[JOINT_M3])
    print(f"   FORWARD Pulse -> Start: {pre_pulse[JOINT_M3]} | End: {post_pulse[JOINT_M3]} | Delta: {delta_fwd} ticks")

    # -------------------------------------------------------------------------
    # TEST DIRECTION 2: BACKWARD (-80 PWM)
    # -------------------------------------------------------------------------
    print("\n" + "-"*60)
    print(f"TEST 2: Pulse M3 BACKWARD (-{pulse_pwm} PWM)")
    print("Ensure M3 has room to move. Wrist/arm may twitch.")
    print("-"*60)
    input("Press Enter to start BACKWARD pulse...")
    
    pre_pulse = read_raw_encoders_blocking(ser)
    
    # Pulse Motor 3 backward
    start_t = time.time()
    while time.time() - start_t < pulse_t:
        ser.write(pack_pwm_command(0, 0, -pulse_pwm, 0, 0, 0))
        time.sleep(0.02)
    ser.write(pack_pwm_command(0, 0, 0, 0, 0, 0)) # Stop
    time.sleep(0.5)
    
    post_pulse = read_raw_encoders_blocking(ser)
    delta_bwd = calculate_delta(pre_pulse[JOINT_M3], post_pulse[JOINT_M3])
    print(f"   BACKWARD Pulse -> Start: {pre_pulse[JOINT_M3]} | End: {post_pulse[JOINT_M3]} | Delta: {delta_bwd} ticks")

    ser.close()

    # -------------------------------------------------------------------------
    # SUMMARY OF RESULTS
    # -------------------------------------------------------------------------
    print("\n" + "="*60)
    print("                    TEST SUMMARY")
    print("="*60)
    fwd_ok = abs(delta_fwd) >= 5
    bwd_ok = abs(delta_bwd) >= 5
    
    print(f"FORWARD direction working:  {'YES' if fwd_ok else 'NO'} (delta: {delta_fwd})")
    print(f"BACKWARD direction working: {'YES' if bwd_ok else 'NO'} (delta: {delta_bwd})")
    
    if fwd_ok and bwd_ok:
        # Check if the signs are opposite as expected
        if (delta_fwd > 0 and delta_bwd < 0) or (delta_fwd < 0 and delta_bwd > 0):
            print("\nSUCCESS: Motor 3 is working in BOTH directions with opposite encoder changes!")
        else:
            print("\nWARNING: Both directions moved the encoder in the same direction. Check wiring/driver.")
    else:
        print("\nERROR: One or both directions failed to move the encoder. Check motor power/driver.")
    print("="*60)

if __name__ == '__main__':
    main()
