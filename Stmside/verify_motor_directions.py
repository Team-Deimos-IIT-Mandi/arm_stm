import sys
import time
import struct
import os
from colorama import init, Fore, Style

# Colorama initialization for Windows terminal color support
init(autoreset=True)

# ----------------- CONFIGURATION -----------------
DEFAULT_COM_PORT = 'COM15'
BAUD_RATE = 115200
FB_SIZE = 54
CMD_SIZE = 31

# ProtocolCOM Constants
ARM_PROTOCOL_VERSION = 1
# -------------------------------------------------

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

def pack_gains_command(joint_idx, kp, ki, kd) -> bytes:
    """Pack a Gains (K) command to update PID parameters."""
    header = b'KT'
    # Format: header (2s), joint_idx, kp*1000, ki*1000, kd*1000, 0, 0 (6i), flags (B), version (B)
    partial = struct.pack('<2s 6i B B', 
                          header, 
                          int(joint_idx), int(kp * 1000), int(ki * 1000), int(kd * 1000), 
                          0, 0, 
                          0, 
                          ARM_PROTOCOL_VERSION)
    crc = crc16_ccitt(partial)
    return struct.pack('<2s 6i B B H c', 
                       header, 
                       int(joint_idx), int(kp * 1000), int(ki * 1000), int(kd * 1000), 
                       0, 0, 
                       0, 
                       ARM_PROTOCOL_VERSION, 
                       crc, 
                       b'\n')

def pack_setpoint_command(m1, m2, m3, pitch, roll, z) -> bytes:
    """Pack a Setpoint (S) command to establish comms."""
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

def main():
    import serial.tools.list_ports
    ports = list(serial.tools.list_ports.comports())
    
    print("--- Available Serial Ports ---")
    for p in ports:
        print(f"  {p.device} - {p.description}")
    
    # Allow passing COM port via command-line arg or COM_PORT env var to avoid interactive prompt
    if len(sys.argv) > 1:
        port_name = sys.argv[1]
        print(f"\nUsing COM port from command-line: {port_name}")
    elif os.environ.get('COM_PORT'):
        port_name = os.environ.get('COM_PORT')
        print(f"\nUsing COM port from COM_PORT environment variable: {port_name}")
    else:
        port_name = input(f"\nEnter COM Port to connect [Default: {DEFAULT_COM_PORT}]: ").strip()
        if not port_name:
            port_name = DEFAULT_COM_PORT

    try:
        ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
        print(f"\n{Fore.GREEN}Connected to {port_name} successfully!{Style.RESET_ALL}")
    except Exception as e:
        print(f"{Fore.RED}Failed to open port {port_name}: {e}{Style.RESET_ALL}")
        sys.exit(1)

    print("\nInitializing: Setting all joint PID gains to 0 to disable motor torque...")
    # Send K commands to set gains to 0
    for i in range(6):
        ser.write(pack_gains_command(i, 0.0, 0.0, 0.0))
        time.sleep(0.05)

    print("Sending activation setpoints to enable I2C encoders...")
    # Send a dummy setpoint command to establish comms_ok and start encoder reads
    ser.write(pack_setpoint_command(0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    time.sleep(0.1)

    print(f"\n{Fore.CYAN}=== Motor Direction Verification Tool ==={Style.RESET_ALL}")
    print("Manually move any joint (by pressing motor driver buttons or turning shaft).")
    print("Press Ctrl+C to exit.\n")

    joint_names = ["M1 (Link 1)", "M2 (Link 2)", "M3 (Link 3)", "Pitch", "Roll", "Z-Axis"]
    last_positions = [None] * 6
    NOISE_THRESHOLD = 50.0 # milli-degrees (0.05 deg)

    # Clear terminal space
    print("\n" * 8)

    try:
        while True:
            # Send keep-alive command to prevent timeout
            ser.write(pack_setpoint_command(0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
            
            # Read feedback
            if ser.in_waiting >= FB_SIZE:
                raw = ser.read(FB_SIZE)
                if len(raw) == FB_SIZE and raw.startswith(b'FB'):
                    # Check CRC
                    partial = raw[:52]
                    expected_crc = crc16_ccitt(partial)
                    unpacked_crc = struct.unpack('<H', raw[52:54])[0]
                    if expected_crc != unpacked_crc:
                        continue # Skip corrupted
                    
                    unpacked = struct.unpack('<2s 6i 6i B B H', raw)
                    # positions are in milli-degrees
                    positions = list(unpacked[1:7])
                    
                    # Move cursor up 8 lines to refresh display dynamically
                    sys.stdout.write("\033[F" * 8)
                    sys.stdout.flush()

                    print(f"| {'Joint':<12} | {'Current Pos (deg)':<18} | {'Movement Direction':<30} |")
                    print("-" * 72)
                    
                    for i in range(6):
                        pos_deg = positions[i] / 1000.0
                        direction_str = "STATIONARY"
                        color = Style.DIM + Fore.WHITE

                        if last_positions[i] is not None:
                            diff = positions[i] - last_positions[i]
                            if diff > NOISE_THRESHOLD:
                                direction_str = f"INCREASING / POSITIVE (+)"
                                color = Fore.GREEN + Style.BRIGHT
                            elif diff < -NOISE_THRESHOLD:
                                direction_str = f"DECREASING / NEGATIVE (-)"
                                color = Fore.RED + Style.BRIGHT
                        
                        last_positions[i] = positions[i]
                        print(f"| {joint_names[i]:<12} | {pos_deg:>17.3f}° | {color}{direction_str:<30}{Style.RESET_ALL} |")
                    
                    print("-" * 72)
            
            time.sleep(0.05)

    except KeyboardInterrupt:
        print(f"\nExiting Direction Verification. Closing port...")
        ser.close()

if __name__ == '__main__':
    main()
