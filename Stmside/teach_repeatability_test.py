#!/usr/bin/env python3
import tkinter as tk
from tkinter import messagebox, simpledialog
import serial
import serial.tools.list_ports
import struct
import time
import threading
import csv

# Open CSV log file and write headers
csv_header = [
    'Timestamp', 'Mode', 
    'Cmd_M1', 'Cmd_M2', 'Cmd_M3', 'Cmd_Pitch', 'Cmd_Roll', 'Cmd_Z', 'Profiled_Z',
    'Fb_M1', 'Fb_M2', 'Fb_M3', 'Fb_Pitch', 'Fb_Roll', 'Fb_Z',
    'Err_M1', 'Err_M2', 'Err_M3', 'Err_Pitch', 'Err_Roll', 'Err_Z'
]
try:
    log_file = open('logs.csv', mode='w', newline='')
    log_writer = csv.writer(log_file)
    log_writer.writerow(csv_header)
    log_file.flush()
except Exception as e:
    print(f"Warning: Could not open logs.csv for writing: {e}")
    log_file = None
    log_writer = None

# Protocol constants
ARM_PROTOCOL_VERSION = 1
CMD_SIZE = 31
FB_SIZE  = 54
BAUD_RATE = 115200

# Joint ranges
JOINT_LIMITS = {
    'm1': (-40.0, 40.0),
    'm2': (-23.0, 23.0),
    'm3': (-180.0, 180.0),
    'pitch': (-80.0, 80.0),
    'roll': (0.0, 360.0),
    'z': (-120.0, 120.0)
}
JOINT_NAMES = ['m1', 'm2', 'm3', 'pitch', 'roll', 'z']

# Global variables
targets = {name: 0.0 for name in JOINT_NAMES}
feedback = [0.0]*6
running = True
initial_sync_done = False
pid_update_pending = None
playback_settle_time = 8.0  # settling time in seconds between movements during playback

# PID gains to automatically push to the STM32 on startup
# Format: [Kp, Ki, Kd] for joints 0-5
PID_GAINS = [
    [4.0,  2.0,  0.05], # M1
    [1.0,  0.05, 0.05], # M2
    [1.2,  1.8,  0.08], # M3
    [2.0,  0.02, 0.05], # Pitch
    [2.0,  0.02, 0.05], # Roll
    [1.0,  2.0,  0.35]  # Z (index 5)
]

# Z-axis S-curve velocity profiling config & state
z_max_speed = 20.0  # default max speed in deg/s
z_trap_pos = None
z_trap_vel = 0.0
z_smooth_queue = []

def update_z_scurve(target_z, max_v, dt=0.05):
    global z_trap_pos, z_trap_vel, z_smooth_queue
    if z_trap_pos is None:
        z_trap_pos = target_z
        z_smooth_queue = [target_z] * 10
        
    max_a = max_v * 0.5
    if max_a < 1.0: max_a = 1.0
    
    stop_dist = (z_trap_vel ** 2) / (2.0 * max_a)
    direction = 1.0 if target_z > z_trap_pos else -1.0
    dist_to_target = abs(target_z - z_trap_pos)
    
    if dist_to_target <= stop_dist + (abs(z_trap_vel)*dt):
        desired_vel = 0.0
    else:
        desired_vel = direction * max_v
        
    if desired_vel > z_trap_vel:
        z_trap_vel += max_a * dt
        if z_trap_vel > desired_vel:
            z_trap_vel = desired_vel
    elif desired_vel < z_trap_vel:
        z_trap_vel -= max_a * dt
        if z_trap_vel < desired_vel:
            z_trap_vel = desired_vel
            
    if dist_to_target < 0.1 and abs(z_trap_vel) < 0.1:
        z_trap_pos = target_z
        z_trap_vel = 0.0
    else:
        z_trap_pos += z_trap_vel * dt
        
    z_smooth_queue.append(z_trap_pos)
    if len(z_smooth_queue) > 15:
        z_smooth_queue.pop(0)
        
    return sum(z_smooth_queue) / len(z_smooth_queue)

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

def push_pid_gains(ser):
    print("Pushing PID gains to STM32...")
    for idx, gains in enumerate(PID_GAINS):
        kp, ki, kd = gains
        # Pack command KT
        cmd_bytes = pack_generic_command(b'KT', [
            idx,
            int(kp * 1000),
            int(ki * 1000),
            int(kd * 1000),
            0,
            0
        ])
        try:
            ser.write(cmd_bytes)
            time.sleep(0.02) # Give the STM32 a brief moment to process the packet
        except Exception as e:
            print(f"Error pushing PID gains for joint {idx}: {e}")
            break
    print("PID gains pushed successfully.")

def serial_thread(port_name):
    global feedback, running, initial_sync_done, targets, pid_update_pending
    print(f"Connecting to: {port_name}")
    
    while running:
        try:
            ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
            print(f"Connected to {port_name}!")
        except Exception as e:
            print(f"Connection failed: {e}. Retrying in 1s...")
            time.sleep(1.0)
            continue
            
        # Hardware sync
        start_time = time.time()
        sync_ok = False
        while running and (time.time() - start_time < 2.0):
            sync_cmd = pack_generic_command(b'RT', [0]*6)
            try:
                ser.write(sync_cmd)
                raw_data = get_latest_feedback_frame(ser)
                if raw_data is not None:
                    unpacked = struct.unpack('<2s 6i 6i B B H', raw_data)
                    if crc16_ccitt(raw_data[:52]) == unpacked[15]:
                        feedback = [val / 1000.0 for val in unpacked[1:7]]
                        if not initial_sync_done:
                            for i, joint in enumerate(JOINT_NAMES):
                                targets[joint] = feedback[i]
                            initial_sync_done = True
                            print("Hardware synced!")
                        sync_ok = True
                        break
            except Exception:
                break
            time.sleep(0.05)
            
        if not sync_ok:
            ser.close()
            continue

        # Main control loop
        while running:
            if pid_update_pending is not None:
                cmd_bytes = pid_update_pending
                pid_update_pending = None
            else:
                cmd_bytes = pack_command(targets['m1'], targets['m2'], targets['m3'], 
                                         targets['pitch'], targets['roll'], targets['z'])
            try:
                ser.write(cmd_bytes)
                raw_data = get_latest_feedback_frame(ser)
                if raw_data is not None:
                    unpacked = struct.unpack('<2s 6i 6i B B H', raw_data)
                    if crc16_ccitt(raw_data[:52]) == unpacked[15]:
                        feedback = [val / 1000.0 for val in unpacked[1:7]]
                
                # Write to CSV log
                if log_writer and log_file:
                    t_now = time.time()
                    errs = [targets[name] - feedback[i] for i, name in enumerate(JOINT_NAMES)]
                    log_writer.writerow([
                        f"{t_now:.4f}", "ST",
                        targets['m1'], targets['m2'], targets['m3'], targets['pitch'], targets['roll'], targets['z'], targets['z'],
                        feedback[0], feedback[1], feedback[2], feedback[3], feedback[4], feedback[5],
                        errs[0], errs[1], errs[2], errs[3], errs[4], errs[5]
                    ])
                    log_file.flush()
            except Exception as e:
                print(f"Serial error: {e}")
                break
            time.sleep(0.05)
            
        ser.close()

def auto_detect_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if "STM32" in p.description or "Virtual ComPort" in p.description:
            return p.device
    return '/dev/ttyACM0'


class TeachRepeatabilityGUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Teach & Repeatability Test Utility")
        self.root.geometry("600x650")
        
        self.recorded_position = None
        self.testing_in_progress = False
        self.sliders = {}
        self.entries = {}
        
        # Build UI
        title_label = tk.Label(root, text="Teach & Playback Repeatability Tester", font=('Arial', 14, 'bold'))
        title_label.pack(pady=10)
        
        # Sliders Frame
        sliders_frame = tk.LabelFrame(root, text="Joint Manual Controls", font=('Arial', 10, 'bold'))
        sliders_frame.pack(fill='both', expand=True, padx=20, pady=5)
        
        for name in JOINT_NAMES:
            frame = tk.Frame(sliders_frame)
            frame.pack(fill='x', padx=15, pady=5)
            
            lbl = tk.Label(frame, text=f"{name.upper()}:", width=8, anchor='w')
            lbl.pack(side='left')
            
            limits = JOINT_LIMITS[name]
            
            var = tk.DoubleVar(value=targets[name])
            scale = tk.Scale(frame, from_=limits[0], to=limits[1], resolution=0.1, 
                             orient='horizontal', variable=var, length=300,
                             command=lambda val, n=name: self.update_target_from_slider(n, val))
            scale.pack(side='left')
            self.sliders[name] = scale
            
            ent = tk.Entry(frame, width=8, font=('Arial', 10))
            ent.insert(0, f"{targets[name]:.1f}")
            ent.pack(side='left', padx=10)
            
            def make_update(n=name, s=scale, e=ent):
                def update_target(event=None):
                    try:
                        val = float(e.get())
                        lims = JOINT_LIMITS[n]
                        val = max(lims[0], min(lims[1], val))
                        s.set(val)
                        if not self.testing_in_progress:
                            targets[n] = val
                        e.delete(0, tk.END)
                        e.insert(0, f"{val:.1f}")
                    except ValueError:
                        e.delete(0, tk.END)
                        e.insert(0, f"{targets[n]:.1f}")
                return update_target
                
            update_func = make_update()
            ent.bind('<Return>', update_func)
            ent.bind('<FocusOut>', update_func)
            self.entries[name] = ent
            
        # Z-axis speed slider
        z_speed_frame = tk.Frame(sliders_frame)
        z_speed_frame.pack(fill='x', padx=15, pady=5)
        tk.Label(z_speed_frame, text="Z Speed Scale (%):", width=15, anchor='w').pack(side='left')
        z_speed_var = tk.DoubleVar(value=30.0)
        z_speed_scale = tk.Scale(z_speed_frame, from_=5.0, to=100.0, resolution=5.0, 
                                 orient='horizontal', variable=z_speed_var, length=200,
                                 command=self.update_z_speed_scaler)
        z_speed_scale.pack(side='left')
        
        # Control Buttons Frame
        btn_frame = tk.LabelFrame(root, text="Repeatability Control Panel", font=('Arial', 10, 'bold'))
        btn_frame.pack(fill='x', padx=20, pady=10)
        
        self.record_btn = tk.Button(btn_frame, text="Record Position", bg="blue", fg="white", 
                                    font=('Arial', 11, 'bold'), command=self.record_current_pos)
        self.record_btn.pack(side='left', padx=10, pady=10, fill='x', expand=True)
        
        self.test_btn = tk.Button(btn_frame, text="Start Playback Test", bg="green", fg="white", 
                                  font=('Arial', 11, 'bold'), command=self.start_repeatability_test)
        self.test_btn.pack(side='left', padx=10, pady=10, fill='x', expand=True)
        
        # Status Frame
        status_frame = tk.Frame(root)
        status_frame.pack(fill='x', padx=20, pady=5)
        
        self.recorded_label = tk.Label(status_frame, text="Recorded Position: [None]", font=('Arial', 10, 'italic'), fg="gray")
        self.recorded_label.pack(pady=2)
        
        self.status_label = tk.Label(status_frame, text="Status: Ready", font=('Arial', 11, 'bold'), fg="black")
        self.status_label.pack(pady=2)
        
        # Feedback display
        self.fb_label = tk.Label(root, text="Feedback: waiting for serial...", font=('Arial', 10, 'bold'))
        self.fb_label.pack(pady=10)
        
        # Start periodic GUI updates
        self.root.after(50, self.update_gui_loop)

    def update_target_from_slider(self, name, val):
        if not self.testing_in_progress:
            targets[name] = float(val)
            # Update the entry box to match
            self.entries[name].delete(0, tk.END)
            self.entries[name].insert(0, f"{float(val):.1f}")

    def update_z_speed_scaler(self, val):
        global pid_update_pending
        try:
            scaler = float(val) / 100.0
            pid_update_pending = pack_generic_command(b'KT', [
                10,
                int(scaler * 1000),
                0,
                0,
                0,
                0
            ])
        except Exception:
            pass

    def record_current_pos(self):
        self.recorded_position = {name: targets[name] for name in JOINT_NAMES}
        display_str = ", ".join([f"{k.upper()}={v:.1f}" for k, v in self.recorded_position.items()])
        self.recorded_label.config(text=f"Recorded Position:\n{display_str}", fg="blue", font=('Arial', 10, 'bold'))
        self.status_label.config(text="Status: Position Recorded!", fg="green")

    def start_repeatability_test(self):
        if self.recorded_position is None:
            messagebox.showerror("Error", "Please record a position first using 'Record Position'.")
            return
            
        if self.testing_in_progress:
            return
            
        # Dialog box to ask for cycles
        n_cycles = 50
        if n_cycles is None:
            return # Cancelled
            
        self.testing_in_progress = True
        self.record_btn.config(state='disabled')
        self.test_btn.config(state='disabled')
        
        # Start test in background thread so the GUI does not freeze
        t = threading.Thread(target=self.run_playback_thread, args=(n_cycles,), daemon=True)
        t.start()

    def run_playback_thread(self, n_cycles):
        global playback_settle_time
        settle_time = playback_settle_time
        
        try:
            for cycle in range(1, n_cycles + 1):
                # 1. Move to Home
                self.status_label.config(text=f"Cycle {cycle}/{n_cycles}: Moving to Home...", fg="orange")
                self.set_targets_programmatically({name: 0.0 for name in JOINT_NAMES})
                time.sleep(settle_time)
                
                # 2. Move to Recorded Position
                self.status_label.config(text=f"Cycle {cycle}/{n_cycles}: Moving to Recorded Position...", fg="orange")
                self.set_targets_programmatically(self.recorded_position)
                time.sleep(settle_time)
                
            self.status_label.config(text="Status: Test Completed Successfully!", fg="green")
            messagebox.showinfo("Success", f"Repeatability test of {n_cycles} cycles completed successfully.")
        except Exception as e:
            self.status_label.config(text=f"Status: Error during test: {e}", fg="red")
        finally:
            self.testing_in_progress = False
            self.record_btn.config(state='normal')
            self.test_btn.config(state='normal')

    def set_targets_programmatically(self, position_dict):
        """Sets targets and updates the Tkinter sliders to show the movement visually"""
        for name, val in position_dict.items():
            targets[name] = val
            # Safely update GUI elements from thread
            self.root.after(0, lambda n=name, v=val: self.update_gui_element(n, v))

    def update_gui_element(self, name, val):
        self.sliders[name].set(val)
        self.entries[name].delete(0, tk.END)
        self.entries[name].insert(0, f"{val:.1f}")

    def update_gui_loop(self):
        # Update live feedback display
        fb_dict = dict(zip(JOINT_NAMES, [round(v, 2) for v in feedback]))
        self.fb_label.config(text=f"Live Feedback:\n{fb_dict}")
        self.root.after(50, self.update_gui_loop)


def on_closing(root):
    global running
    running = False
    root.destroy()

def main():
    port_name = auto_detect_port()
    
    # Start serial thread
    t = threading.Thread(target=serial_thread, args=(port_name,), daemon=True)
    t.start()
    
    # Create GUI
    root = tk.Tk()
    app = TeachRepeatabilityGUI(root)
    root.protocol("WM_DELETE_WINDOW", lambda: on_closing(root))
    
    # Wait for serial thread to sync
    start_wait = time.time()
    while not initial_sync_done and running and (time.time() - start_wait < 1.0):
        root.update()
        time.sleep(0.01)
        
    root.mainloop()

if __name__ == '__main__':
    main()
