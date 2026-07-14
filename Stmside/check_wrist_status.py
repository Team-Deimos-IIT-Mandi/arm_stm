import serial
import struct
import time
import serial.tools.list_ports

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

def main():
    ports = list(serial.tools.list_ports.comports())
    port_name = None
    for p in ports:
        if "STM32" in p.description or "Virtual ComPort" in p.description or "STLink" in p.description:
            port_name = p.device
            break
    if not port_name and ports:
        port_name = ports[0].device
    if not port_name:
        port_name = "COM15"
        
    print(f"Connecting to {port_name}...")
    try:
        ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
    except Exception as e:
        print(f"Error: {e}")
        return

    # Clear buffers
    ser.reset_input_buffer()
    
    # Request a few frames
    print("Reading feedback frames...")
    for _ in range(10):
        # Write debug command to prompt feedback
        header = b'DT'
        partial = struct.pack('<2s 6i B B', header, 0,0,0,0,0,0, 0, ARM_PROTOCOL_VERSION)
        crc = crc16_ccitt(partial)
        cmd = struct.pack('<2s 6i B B H c', header, 0,0,0,0,0,0, 0, ARM_PROTOCOL_VERSION, crc, b'\n')
        ser.write(cmd)
        
        time.sleep(0.05)
        in_w = ser.in_waiting
        if in_w >= FB_SIZE:
            data = ser.read(in_w)
            idx = data.rfind(b'FB')
            if idx != -1 and len(data) - idx >= FB_SIZE:
                frame = data[idx:idx+FB_SIZE]
                unpacked = struct.unpack('<2s 6i 6i B B H', frame)
                if crc16_ccitt(frame[:52]) == unpacked[15]:
                    pos = unpacked[1:7]
                    vel = unpacked[7:13]
                    flags = unpacked[13]
                    version = unpacked[14]
                    
                    pitch_frozen = bool(flags & 1)
                    z_collision = bool(flags & 2)
                    
                    print(f"\nFeedback Frame:")
                    print(f"  Raw Encoders  -> M1:{pos[0]} M2:{pos[1]} M3:{pos[2]} Pitch:{pos[3]} Roll:{pos[4]} Z:{pos[5]}")
                    print(f"  Flags Byte    -> {flags:08b}")
                    print(f"    * Pitch Frozen: {pitch_frozen}")
                    print(f"    * Z Collision:  {z_collision}")
                    break
        time.sleep(0.1)
    ser.close()

if __name__ == '__main__':
    main()
