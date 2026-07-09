import serial
import struct
import time
import sys
import threading
import msvcrt
import serial.tools.list_ports

# Protocol settings
BAUD_RATE = 115200
FB_SIZE = 54
CMD_SIZE = 31
ARM_PROTOCOL_VERSION = 1

# Target positions (degrees)
targets = {
    'm1': 0.0,
    'm2': 0.0,
    'm3': 0.0,
    'pitch': 0.0,
    'roll': 0.0,
    'z': 0.0
}
feedback = [0.0]*6
running = True
initial_sync_done = False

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

def pack_command(m1, m2, m3, pitch, roll, z) -> bytes:
    """Pack setpoint command (ST) with CRC."""
    header = b'ST'
    partial = struct.pack('<2s 6i B B', 
                          header, 
                          int(m1 * 1000), int(m2 * 1000), int(m3 * 1000), 
                          int(pitch * 1000), int(roll * 1000), int(z * 1000), 
                          0, 
                          ARM_PROTOCOL_VERSION)
    crc = crc16_ccitt(partial)
    return struct.pack('<2s 6i B B H c', 
                       header, 
                       int(m1 * 1000), int(m2 * 1000), int(m3 * 1000), 
                       int(pitch * 1000), int(roll * 1000), int(z * 1000), 
                       0, 
                       ARM_PROTOCOL_VERSION, 
                       crc, 
                       b'\n')

def get_latest_feedback_frame(ser) -> bytes:
    """Read all available bytes from serial and return the latest complete FB frame."""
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

def serial_thread(port_name):
    global feedback, running, initial_sync_done
    try:
        ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
        print(f"Connected to {port_name} successfully!")
    except Exception as e:
        print(f"Error opening serial port: {e}")
        running = False
        return

    # Hardware Sync - wait for the first valid feedback
    start_time = time.time()
    while running and not initial_sync_done and (time.time() - start_time < 3.0):
        # Send read target command
        partial = struct.pack('<2s 6i B B', b'RT', 0,0,0,0,0,0, 0, ARM_PROTOCOL_VERSION)
        sync_cmd = struct.pack('<2s 6i B B H c', b'RT', 0,0,0,0,0,0, 0, ARM_PROTOCOL_VERSION, crc16_ccitt(partial), b'\n')
        try:
            ser.write(sync_cmd)
        except Exception:
            pass
        time.sleep(0.1)

        raw = get_latest_feedback_frame(ser)
        if raw is not None:
            unpacked = struct.unpack('<2s 6i 6i B B H', raw)
            expected = crc16_ccitt(raw[:52])
            if unpacked[15] == expected:
                feedback = [val / 1000.0 for val in unpacked[1:7]]
                # Initialize targets to current resting state
                targets['m1'] = feedback[0]
                targets['m2'] = feedback[1]
                targets['m3'] = feedback[2]
                targets['pitch'] = feedback[3]
                targets['roll'] = feedback[4]
                targets['z'] = feedback[5]
                initial_sync_done = True
                print("\n[SYNC] Hardware resting position captured! Ready to test.")
                break

    # Main control loop
    while running:
        cmd = pack_command(targets['m1'], targets['m2'], targets['m3'],
                           targets['pitch'], targets['roll'], targets['z'])
        try:
            ser.write(cmd)
            raw = get_latest_feedback_frame(ser)
            if raw is not None:
                unpacked = struct.unpack('<2s 6i 6i B B H', raw)
                expected = crc16_ccitt(raw[:52])
                if unpacked[15] == expected:
                    feedback = [val / 1000.0 for val in unpacked[1:7]]
        except Exception as e:
            print(f"\nConnection lost: {e}")
            running = False
            break
        time.sleep(0.05)

    if ser.is_open:
        ser.close()

def main():
    global running
    ports = list(serial.tools.list_ports.comports())
    print("--- Available Serial Ports ---")
    for p in ports:
        print(f"  {p.device} - {p.description}")
        
    port_name = input(f"\nEnter COM Port [Default: COM15]: ").strip()
    if not port_name:
        port_name = 'COM15'

    t = threading.Thread(target=serial_thread, args=(port_name,), daemon=True)
    t.start()

    # Wait for sync
    print("Connecting and syncing position...")
    start_wait = time.time()
    while not initial_sync_done and running:
        if time.time() - start_wait > 4.0:
            print("Sync timed out! Check if the board is powered and COM port is correct.")
            running = False
            return
        time.sleep(0.1)

    print("\n" + "="*50)
    print("=== SAFE WRIST CLOSED-LOOP TEST TOOL ===")
    print("Uses the STM32's built-in PID control loops.")
    print("Controls:")
    print("  'i' : Pitch UP   (+1 degree)")
    print("  'k' : Pitch DOWN (-1 degree)")
    print("  'j' : Roll LEFT  (-2 degrees)")
    print("  'l' : Roll RIGHT (+2 degrees)")
    print("  'Space' : Emergency Stop (Reset target to current feedback position)")
    print("  'Esc'   : Exit script")
    print("="*50)

    # Empty spacer lines for live display
    print("\n" * 4)

    try:
        while running:
            # Check keyboard input (non-blocking)
            if msvcrt.kbhit():
                key = msvcrt.getch().lower()
                if key == b'\x1b': # ESC
                    print("\nExiting...")
                    break
                elif key == b'i':
                    targets['pitch'] += 1.0
                elif key == b'k':
                    targets['pitch'] -= 1.0
                elif key == b'j':
                    targets['roll'] -= 2.0
                elif key == b'l':
                    targets['roll'] += 2.0
                elif key == b' ':
                    # Emergency target reset (holds position right here)
                    targets['pitch'] = feedback[3]
                    targets['roll'] = feedback[4]
                    print("\n[HOLD] Targets reset to current resting state.")

            # Move cursor up 4 lines
            sys.stdout.write("\033[F" * 4)
            sys.stdout.flush()
            
            print(f"  PITCH ->  Target: {targets['pitch']:6.1f}°  |  Feedback: {feedback[3]:6.1f}°")
            print(f"  ROLL  ->  Target: {targets['roll']:6.1f}°  |  Feedback: {feedback[4]:6.1f}°")
            print(f"  (Move: i/k/j/l | Space to Hold | Esc to Exit)")
            print(" "*50) # Clear remaining chars
            
            time.sleep(0.05)

    except KeyboardInterrupt:
        pass
    finally:
        running = False
        time.sleep(0.2)

if __name__ == '__main__':
    main()
