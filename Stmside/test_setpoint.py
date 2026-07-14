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
    crc = 0xFFFF
    for b in data:
        crc ^= (b << 8) & 0xFFFF
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc

def pack_generic_command(header: bytes, motor_cmds, flags=0) -> bytes:
    partial = struct.pack('<2s 6i B B', 
                          header, 
                          int(motor_cmds[0]), int(motor_cmds[1]), int(motor_cmds[2]), 
                          int(motor_cmds[3]), int(motor_cmds[4]), int(motor_cmds[5]), 
                          flags, 
                          ARM_PROTOCOL_VERSION)
    crc = crc16_ccitt(partial)
    return struct.pack('<2s 6i B B H c', 
                       header, 
                       int(motor_cmds[0]), int(motor_cmds[1]), int(motor_cmds[2]), 
                       int(motor_cmds[3]), int(motor_cmds[4]), int(motor_cmds[5]), 
                       flags, 
                       ARM_PROTOCOL_VERSION, 
                       crc, 
                       b'\n')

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

def main():
    print("="*60)
    print("                WRIST SETPOINT TRACKING TEST")
    print("="*60)
    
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
        
    port_name = input(f"Enter COM Port [Default: {default_port}]: ").strip()
    if not port_name:
        port_name = default_port
        
    try:
        ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
        print(f"Connected to {port_name} successfully.\n")
    except Exception as e:
        print(f"Error opening port: {e}")
        return

    # Clear buffers
    ser.reset_input_buffer()
    ser.reset_output_buffer()

    print("Checking communication and syncing with board...")
    # Send a few warmup RT frames
    synced = False
    for _ in range(20):
        ser.write(pack_generic_command(b"RT", [0]*6))
        time.sleep(0.05)
        raw = get_latest_feedback_frame(ser)
        if raw is not None:
            unpacked = struct.unpack('<2s 6i 6i B B H', raw)
            if crc16_ccitt(raw[:52]) == unpacked[15]:
                feedback = [val / 1000.0 for val in unpacked[1:7]]
                print(f"Initial Feedback -> Pitch: {feedback[3]:.1f}° | Roll: {feedback[4]:.1f}°")
                current_pitch = feedback[3]
                current_roll = feedback[4]
                synced = True
                break
                
    if not synced:
        print("Timeout: Could not sync with board.")
        ser.close()
        return

    try:
        pitch_target = float(input(f"\nEnter Pitch target angle in degrees (current: {current_pitch:.1f}): "))
        roll_target  = float(input(f"Enter Roll target angle in degrees (current: {current_roll:.1f}): "))
    except ValueError:
        print("Invalid input. Exiting.")
        ser.close()
        return

    duration = 5.0 # Test duration in seconds
    print(f"\nSending setpoint for {duration} seconds. Press Ctrl+C to stop early...\n")
    print(f"{'Time':6s} | {'Cmd Pitch':10s} | {'Fb Pitch':10s} | {'Err Pitch':10s} | {'Cmd Roll':10s} | {'Fb Roll':10s} | {'Err Roll':10s}")
    print("-" * 84)

    start_time = time.time()
    t_last = start_time
    
    # Target command array in milli-degrees
    # motor_cmd indices: [0:m1, 1:m2, 2:m3, 3:pitch, 4:roll, 5:z]
    cmd_array = [0, 0, 0, int(pitch_target * 1000), int(roll_target * 1000), 0]

    try:
        while time.time() - start_time < duration:
            t_now = time.time()
            if t_now - t_last >= 0.05: # 20Hz command loop
                t_last = t_now
                # Send 'ST' (setpoint tracking) command
                ser.write(pack_generic_command(b"ST", cmd_array))
                
                # Read feedback
                raw = get_latest_feedback_frame(ser)
                if raw is not None:
                    unpacked = struct.unpack('<2s 6i 6i B B H', raw)
                    if crc16_ccitt(raw[:52]) == unpacked[15]:
                        feedback = [val / 1000.0 for val in unpacked[1:7]]
                        t_elapsed = t_now - start_time
                        fb_pitch = feedback[3]
                        fb_roll = feedback[4]
                        
                        # Correct wrapping errors for Roll
                        err_roll = roll_target - fb_roll
                        err_roll = ((err_roll + 180.0) % 360.0) - 180.0
                        
                        err_pitch = pitch_target - fb_pitch
                        
                        print(f"{t_elapsed:5.2f}s | {pitch_target:9.1f}° | {fb_pitch:9.1f}° | {err_pitch:9.1f}° | {roll_target:9.1f}° | {fb_roll:9.1f}° | {err_roll:9.1f}°")
            time.sleep(0.01)
            
    except KeyboardInterrupt:
        print("\nTest stopped by user.")
    
    # Send a final command to hold current position
    ser.write(pack_generic_command(b"RT", [0]*6))
    ser.close()
    print("="*60)
    print("                           DONE")
    print("="*60)

if __name__ == '__main__':
    main()
