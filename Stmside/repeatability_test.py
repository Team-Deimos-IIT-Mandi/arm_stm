#!/usr/bin/env python3
import serial
import serial.tools.list_ports
import struct
import time
import random
import sys

# matplotlib might not be installed, we will handle that gracefully
try:
    import matplotlib.pyplot as plt
except ImportError:
    print("Warning: matplotlib not installed. Running 'pip install matplotlib' to plot results...")
    import subprocess
    subprocess.check_call([sys.executable, "-m", "pip", "install", "matplotlib"])
    import matplotlib.pyplot as plt

# Protocol constants
ARM_PROTOCOL_VERSION = 1
CMD_SIZE = 31
FB_SIZE  = 54
BAUD_RATE = 115200

# Safe boundaries for testing (narrower than physical limits for safety)
SAFE_LIMITS = {
    'm1': (-20.0, 20.0),
    'm2': (-15.0, 15.0),
    'm3': (-60.0, 60.0),
    'pitch': (-30.0, 30.0),
    'roll': (-60.0, 60.0),
    'z': (-40.0, 40.0)
}

JOINT_NAMES = ['m1', 'm2', 'm3', 'pitch', 'roll', 'z']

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

def pack_command(m1, m2, m3, pitch, roll, z):
    return pack_generic_command(b'ST', [
        int(m1 * 1000), int(m2 * 1000), int(m3 * 1000), 
        int(pitch * 1000), int(roll * 1000), int(z * 1000)
    ])

def move_and_settle(ser, targets, settle_time=3.0, dt=0.05):
    """Sends command packets at 20Hz for settle_time and returns final feedback."""
    cmd_bytes = pack_command(targets['m1'], targets['m2'], targets['m3'], 
                             targets['pitch'], targets['roll'], targets['z'])
    
    steps = int(settle_time / dt)
    last_fb = [0.0]*6
    
    for _ in range(steps):
        try:
            ser.write(cmd_bytes)
            raw_data = get_latest_feedback_frame(ser)
            if raw_data is not None:
                unpacked = struct.unpack('<2s 6i 6i B B H', raw_data)
                fb_checksum = unpacked[15]
                expected_cs = crc16_ccitt(raw_data[:52])
                if expected_cs == fb_checksum:
                    last_fb = [val / 1000.0 for val in unpacked[1:7]]
        except Exception as e:
            print(f"Error during motion: {e}")
        time.sleep(dt)
        
    return last_fb

def auto_detect_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if "STM32" in p.description or "Virtual ComPort" in p.description:
            return p.device
    return '/dev/ttyACM0'

def main():
    print("========================================")
    print(" Robot Arm Repeatability Tester         ")
    print("========================================")
    
    port_name = auto_detect_port()
    print(f"Connecting to: {port_name}")
    try:
        ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
    except Exception as e:
        print(f"Failed to open port {port_name}: {e}")
        sys.exit(1)
        
    # Phase 1: Hardware Sync
    print("Syncing with hardware...")
    initial_sync = False
    start_time = time.time()
    current_state = [0.0]*6
    
    while time.time() - start_time < 3.0:
        sync_cmd = pack_generic_command(b'RT', [0]*6)
        try:
            ser.write(sync_cmd)
            raw_data = get_latest_feedback_frame(ser)
            if raw_data is not None:
                unpacked = struct.unpack('<2s 6i 6i B B H', raw_data)
                if crc16_ccitt(raw_data[:52]) == unpacked[15]:
                    current_state = [val / 1000.0 for val in unpacked[1:7]]
                    initial_sync = True
                    break
        except Exception:
            pass
        time.sleep(0.05)
        
    if not initial_sync:
        print("Error: Could not sync with STM32. Is the board powered on and flashed?")
        ser.close()
        sys.exit(1)
        
    print(f"Synced! Current angles: {dict(zip(JOINT_NAMES, current_state))}")
    
    # Prompt for iterations
    try:
        n_input = input("\nEnter number of test cycles [Default: 10]: ").strip()
        N = int(n_input) if n_input else 10
    except ValueError:
        N = 10
    print(f"Starting test with {N} cycles...")
    
    # Settle time config
    try:
        settle_input = input("Enter settling time per movement in seconds [Default: 3.0]: ").strip()
        settle_time = float(settle_input) if settle_input else 3.0
    except ValueError:
        settle_time = 3.0
        
    # Lists to store history for plotting
    history_target = {name: [] for name in JOINT_NAMES}
    history_achieved = {name: [] for name in JOINT_NAMES}
    history_home = {name: [] for name in JOINT_NAMES}
    cycles = list(range(1, N + 1))
    
    home_position = {'m1': 0.0, 'm2': 0.0, 'm3': 0.0, 'pitch': 0.0, 'roll': 0.0, 'z': 0.0}
    
    # First make sure we start at Home
    print("\nMoving to initial Home position...")
    move_and_settle(ser, home_position, settle_time=2.0)
    
    for cycle in range(1, N + 1):
        print(f"\n--- Cycle {cycle} / {N} ---")
        
        # 1. Choose random target angles
        targets = {}
        for joint in JOINT_NAMES:
            limits = SAFE_LIMITS[joint]
            targets[joint] = round(random.uniform(limits[0], limits[1]), 2)
            
        print(f"Target angles:   {targets}")
        for joint in JOINT_NAMES:
            history_target[joint].append(targets[joint])
            
        # 2. Move to target angles and record achieved position
        achieved = move_and_settle(ser, targets, settle_time=settle_time)
        achieved_dict = dict(zip(JOINT_NAMES, [round(v, 2) for v in achieved]))
        print(f"Achieved angles: {achieved_dict}")
        
        for i, joint in enumerate(JOINT_NAMES):
            history_achieved[joint].append(achieved[i])
            
        # 3. Bring back to Home and record home position error
        print("Returning to Home...")
        home_achieved = move_and_settle(ser, home_position, settle_time=settle_time)
        home_achieved_dict = dict(zip(JOINT_NAMES, [round(v, 2) for v in home_achieved]))
        print(f"Home achieved:   {home_achieved_dict}")
        
        for i, joint in enumerate(JOINT_NAMES):
            history_home[joint].append(home_achieved[i])
            
    # Clean up serial
    ser.close()
    print("\nTest completed successfully! Generating plots...")
    
    # Plot results
    fig, axes = plt.subplots(3, 2, figsize=(12, 10))
    fig.suptitle(f"Repeatability Test Results ({N} Cycles)", fontsize=16, fontweight='bold')
    
    for i, joint in enumerate(JOINT_NAMES):
        row = i // 2
        col = i % 2
        ax = axes[row, col]
        
        # Plot target vs achieved at random position
        ax.plot(cycles, history_target[joint], 'o--', label='Target', color='gray', alpha=0.6)
        ax.plot(cycles, history_achieved[joint], 's-', label='Achieved (Target)', color='blue')
        
        # Plot home error on secondary axis or same axis
        ax.plot(cycles, history_home[joint], 'x-', label='Home Return', color='red')
        
        ax.set_title(f"Joint {joint.upper()}", fontsize=12, fontweight='bold')
        ax.set_xlabel("Cycle #")
        ax.set_ylabel("Angle (degrees)")
        ax.grid(True, linestyle=':', alpha=0.6)
        ax.legend(loc='best')
        
        # Calculate statistics
        errors = [abs(t - a) for t, a in zip(history_target[joint], history_achieved[joint])]
        max_err = max(errors)
        avg_err = sum(errors) / len(errors)
        home_errors = [abs(h) for h in history_home[joint]]
        max_home_err = max(home_errors)
        
        stats_text = f"Max Target Err: {max_err:.2f}°\nAvg Target Err: {avg_err:.2f}°\nMax Home Return Err: {max_home_err:.2f}°"
        ax.text(0.05, 0.05, stats_text, transform=ax.transAxes, fontsize=9,
                bbox=dict(boxstyle="round", facecolor="wheat", alpha=0.5))
        
    plt.tight_layout(rect=[0, 0.03, 1, 0.95])
    
    # Save plot to file
    plot_path = "repeatability_results.png"
    plt.savefig(plot_path, dpi=300)
    print(f"Plot saved successfully to: {plot_path}")
    
    plt.show()

if __name__ == '__main__':
    main()
