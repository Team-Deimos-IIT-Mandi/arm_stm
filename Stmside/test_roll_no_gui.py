import serial
import struct
import time
import sys

BAUD_RATE = 115200
FB_SIZE = 54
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
    port_name = 'COM15'
    try:
        ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
        print(f"Connected to {port_name}")
    except Exception as e:
        print(f"Error: {e}")
        return

    # Sync
    print("Syncing...")
    initial_sync_done = False
    targets = [0.0]*6
    feedback = [0.0]*6
    
    for _ in range(20):
        sync_cmd = pack_generic_command(b'RT', [0]*6)
        ser.write(sync_cmd)
        time.sleep(0.05)
        raw = get_latest_feedback_frame(ser)
        if raw is not None:
            unpacked = struct.unpack('<2s 6i 6i B B H', raw)
            if crc16_ccitt(raw[:52]) == unpacked[15]:
                feedback = [val / 1000.0 for val in unpacked[1:7]]
                targets = list(feedback)
                initial_sync_done = True
                print("Synced! Current position:", feedback)
                break
                
    if not initial_sync_done:
        print("Failed to sync.")
        ser.close()
        return

    print("Starting Roll motion test...")
    start_time = time.time()
    
    # We will command Roll to go +30 degrees from current position
    start_roll = targets[4]
    target_roll = start_roll + 30.0
    if target_roll >= 360.0:
        target_roll -= 360.0
        
    print(f"Moving Roll from {start_roll:.2f} to {target_roll:.2f} (Pitch target: {targets[3]:.2f})")
    
    last_print = 0
    try:
        while time.time() - start_time < 5.0:
            # Interpolate Roll target over 2 seconds
            elapsed = time.time() - start_time
            if elapsed < 2.0:
                targets[4] = start_roll + (target_roll - start_roll) * (elapsed / 2.0)
            else:
                targets[4] = target_roll
                
            cmd = pack_generic_command(b'ST', [val * 1000 for val in targets])
            ser.write(cmd)
            time.sleep(0.05)
            
            raw = get_latest_feedback_frame(ser)
            if raw is not None:
                unpacked = struct.unpack('<2s 6i 6i B B H', raw)
                if crc16_ccitt(raw[:52]) == unpacked[15]:
                    feedback = [val / 1000.0 for val in unpacked[1:7]]
                    flags = unpacked[13]
                    
            if time.time() - last_print > 0.2:
                last_print = time.time()
                print(f"Time: {elapsed:.2f}s | Pitch Target: {targets[3]:.1f} Feedback: {feedback[3]:.1f} | Roll Target: {targets[4]:.1f} Feedback: {feedback[4]:.1f} | Flags: {flags}")
                
    except KeyboardInterrupt:
        pass
    finally:
        # Hold current position
        hold_cmd = pack_generic_command(b'ST', [val * 1000 for val in feedback])
        ser.write(hold_cmd)
        ser.close()
        print("Done.")

if __name__ == '__main__':
    main()
