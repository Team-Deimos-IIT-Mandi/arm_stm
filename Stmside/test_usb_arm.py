import serial
import struct
import time
import sys
import threading
import tkinter as tk
import tkinter.messagebox as messagebox
import serial.tools.list_ports

import matplotlib
matplotlib.use('TkAgg')
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure


# BAUD_RATE
BAUD_RATE = 115200

# Global target variables state — initialized to 0 as safe fallback if hardware sync fails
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
is_calibration_mode = False
initial_sync_done = False
pid_update_pending = None
pitch_error = False  # Set when firmware reports pitch freeze
z_error = False      # Set when firmware reports Z-axis collision

# Protocol constants
ARM_PROTOCOL_VERSION = 1
CMD_SIZE = 31   # header (2s) + 6i + flags (B) + version (B) + crc (H) + footer (c)
FB_SIZE  = 54   # header (2s) + 6i (pos) + 6i (vel) + flags (B) + version (B) + crc (H)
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

def pack_generic_command(header: bytes, motor_cmds, flags=0) -> bytes:
    """Pack a generic 31-byte command with version and CRC-16."""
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

def pack_command(m1, m2, m3, pitch, roll, z, is_calib):
    # The STM32 code expects values multiplied by 1000
    header = b'DT' if is_calib else b'ST'
    return pack_generic_command(header, [
        int(m1 * 1000), int(m2 * 1000), int(m3 * 1000), 
        int(pitch * 1000), int(roll * 1000), int(z * 1000)
    ])

def serial_thread(port_name):
    global feedback, running, initial_sync_done, pid_update_pending, pitch_error, z_error
    try:
        ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
        print(f"Successfully connected to {port_name}!")
    except Exception as e:
        print(f"Error opening serial port: {e}\nPlease check Device Manager.")
        running = False
        return

    # Phase 1: Hardware Sync — actively send RT packets and listen for the first FB response
    # to capture the true physical resting state before the GUI creates sliders.
    start_time = time.time()
    while running and not initial_sync_done and (time.time() - start_time < 2.0):
        # Send a RT (Read Targets) packet to trigger physical angle response
        sync_cmd = pack_generic_command(b'RT', [0]*6)
        try:
            ser.write(sync_cmd)
        except Exception:
            pass
        time.sleep(0.05)
        
        raw_data = get_latest_feedback_frame(ser)
        if raw_data is not None:
            unpacked = struct.unpack('<2s 6i 6i B B H', raw_data)
            fb_checksum = unpacked[15]
            expected_cs = crc16_ccitt(raw_data[:52])
            if expected_cs == fb_checksum:
                feedback = [val / 1000.0 for val in unpacked[1:7]]
                targets['m1'] = feedback[0]
                targets['m2'] = feedback[1]
                targets['m3'] = feedback[2]
                targets['pitch'] = feedback[3]
                targets['roll'] = feedback[4]
                targets['z'] = feedback[5]
                initial_sync_done = True
                print("Hardware synced! GUI is live.")
                break
        if initial_sync_done:
            break

    # Phase 2: RT warmup — send more RT packets so the MCU finishes its comms_ok
    # self-sync before we push the first real ST positional command.
    WARMUP_COUNT = 10  # ~500ms of RT packets at 20Hz
    for _ in range(WARMUP_COUNT):
        if not running:
            break
        warmup_cmd = pack_command(targets['m1'], targets['m2'],
                                 targets['m3'], targets['pitch'],
                                 targets['roll'], targets['z'], False)
        # Overwrite header to RT
        warmup_cmd = b'RT' + warmup_cmd[2:]
        try:
            ser.write(warmup_cmd)
            raw_data = get_latest_feedback_frame(ser)
            if raw_data is not None:
                unpacked = struct.unpack('<2s 6i 6i B B H', raw_data)
                fb_checksum = unpacked[15]
                expected_cs = crc16_ccitt(raw_data[:52])
                if expected_cs == fb_checksum:
                    feedback = [val / 1000.0 for val in unpacked[1:7]]
                    targets['m1'] = feedback[0]
                    targets['m2'] = feedback[1]
                    targets['m3'] = feedback[2]
                    targets['pitch'] = feedback[3]
                    targets['roll'] = feedback[4]
                    targets['z'] = feedback[5]
        except Exception:
            pass
        time.sleep(0.05)

    # Phase 3: Hardware sync complete. Holding current positions.
    print("Alignment complete! Arm will hold its current physical position.")

    # Phase 4: Main loop — now safe to send real ST commands
    while running:
        if pid_update_pending is not None:
            cmd_bytes = pid_update_pending
            pid_update_pending = None
        else:
            cmd_bytes = pack_command(targets['m1'], targets['m2'], targets['m3'], 
                                     targets['pitch'], targets['roll'], targets['z'],
                                     is_calibration_mode)
        
        try:
            ser.write(cmd_bytes)
            
            # Flush and Parse Feedback Data
            raw_data = get_latest_feedback_frame(ser)
            if raw_data is not None:
                unpacked = struct.unpack('<2s 6i 6i B B H', raw_data)
                fb_flags = unpacked[13]    # flags byte
                fb_checksum = unpacked[15]  # checksum byte
                
                expected_cs = crc16_ccitt(raw_data[:52])  # CRC over first 52 bytes
                if expected_cs == fb_checksum:
                    if is_calibration_mode:
                        feedback = list(unpacked[1:7]) # Raw integers (0-4095)
                    else:
                        fb_vals = [val / 1000.0 for val in unpacked[1:7]]
                        pitch_error = bool(fb_flags & 0x01)
                        z_error     = bool(fb_flags & 0x02)
                        feedback = fb_vals
        except Exception as e:
            print("Serial disconnected or error:", e)
            running = False
            break
            
        # Send packets at roughly 20Hz
        time.sleep(0.05) 
        
    if ser.is_open:
        ser.close()

def on_closing(root):
    global running
    running = False
    root.destroy()

def create_gui():
    root = tk.Tk()
    root.title("STM32 Robot Arm Control")
    root.protocol("WM_DELETE_WINDOW", lambda: on_closing(root))
    
    # Start maximized
    try:
        root.state('zoomed')
    except Exception:
        root.geometry("1024x768")
        
    # Split layout: Top half controls, Bottom half graph
    top_frame = tk.Frame(root)
    top_frame.pack(side='top', fill='x', padx=10, pady=5)
    
    bottom_frame = tk.Frame(root)
    bottom_frame.pack(side='bottom', fill='both', expand=True, padx=10, pady=5)
    
    sliders = {}
    
    def update_targets(val=None):
        try:
            if 'm1' in sliders: targets['m1'] = sliders['m1'].get()
            if 'm2' in sliders: targets['m2'] = sliders['m2'].get()
            if 'm3' in sliders: targets['m3'] = sliders['m3'].get()
            if 'pitch' in sliders: targets['pitch'] = sliders['pitch'].get()
            if 'roll' in sliders: targets['roll'] = sliders['roll'].get()
            if 'z' in sliders: targets['z'] = sliders['z'].get()
        except (tk.TclError, KeyError):
            pass # Ignore mid-typing blank or initialization errors
            
    def create_slider(name, label, min_val, max_val, init_val):
        frame = tk.Frame(top_frame)
        frame.pack(fill='x', padx=10, pady=2)
        tk.Label(frame, text=label, width=15, anchor="w").pack(side='left')
        clamped_val = max(min(init_val, max_val), min_val)
        v = tk.DoubleVar(value=clamped_val)
        sliders[name] = v
        s = tk.Scale(frame, variable=v, from_=min_val, to=max_val, resolution=0.1, 
                     orient='horizontal', length=250, command=update_targets)
        s.pack(side='left')
        
        e = tk.Entry(frame, textvariable=v, width=7, font=('Arial', 10), justify='center')
        e.pack(side='left', padx=15)
        e.bind('<Return>', lambda event: update_targets())
        e.bind('<FocusOut>', lambda event: update_targets())
        
    # Wait for serial thread to capture physical feedback (max 1s)
    start_wait = time.time()
    while not initial_sync_done and running and (time.time() - start_wait < 1.0):
        root.update()
        time.sleep(0.01)
        
    # Sliders default to current resting state via targets dict
    create_slider('m1', 'M1 (Link 1)', -40.0, 40.0, targets['m1'])
    create_slider('m2', 'M2 (Link 2)', -23.0, 23.0, targets['m2'])
    create_slider('m3', 'M3 (Link 3)', -180.0, 180.0, targets['m3'])
    create_slider('pitch', 'Pitch', -80.0, 80.0, targets['pitch'])
    create_slider('roll', 'Roll', 0.0, 360.0, targets['roll'])
    create_slider('z', 'Z-Axis', -180.0, 180.0, targets['z'])
    
    # Grid configuration frame for tuning and step controls side-by-side
    control_grid = tk.Frame(top_frame)
    control_grid.pack(fill='x', padx=10, pady=5)
    
    # PID Tuning Section (6-row grid for concurrent P, I, D editing)
    pid_frame = tk.LabelFrame(control_grid, text="Live PID Tuning (Pushes KT Packets)", padx=5, pady=5)
    pid_frame.pack(side='left', fill='both', expand=True, padx=5)
    
    joints = ['M1 (Link 1)', 'M2 (Link 2)', 'M3 (Link 3)', 'Pitch', 'Roll', 'Z-Axis']
    default_p = [4.0, 4.0, 1.2, 2.0, 2.0, 1.0]
    default_i = [2.0, 2.0, 1.8, 0.02, 0.02, 0.05]
    default_d = [0.05, 0.05, 0.08, 0.05, 0.05, 0.1]
    
    p_vars = []
    i_vars = []
    d_vars = []
    plot_joint_var = tk.IntVar(value=2)  # Default selection: M3 (index 2)
    
    # Header row
    hdr_frame = tk.Frame(pid_frame)
    hdr_frame.pack(fill='x', pady=1)
    tk.Label(hdr_frame, text="Plot", width=4, anchor='center', font=('Arial', 8, 'bold')).pack(side='left')
    tk.Label(hdr_frame, text="Joint Name", width=12, anchor='w', font=('Arial', 8, 'bold')).pack(side='left')
    tk.Label(hdr_frame, text="P", width=8, anchor='center', font=('Arial', 8, 'bold')).pack(side='left')
    tk.Label(hdr_frame, text="I", width=8, anchor='center', font=('Arial', 8, 'bold')).pack(side='left')
    tk.Label(hdr_frame, text="D", width=8, anchor='center', font=('Arial', 8, 'bold')).pack(side='left')
    
    for idx, name in enumerate(joints):
        row_frame = tk.Frame(pid_frame)
        row_frame.pack(fill='x', pady=2)
        
        # Radiobutton for selecting active plotting joint
        tk.Radiobutton(row_frame, variable=plot_joint_var, value=idx).pack(side='left', padx=(5, 5))
        
        # Joint Label
        tk.Label(row_frame, text=name, width=12, anchor='w').pack(side='left')
        
        # P Entry
        pv = tk.StringVar(value=str(default_p[idx]))
        p_vars.append(pv)
        tk.Entry(row_frame, textvariable=pv, width=6).pack(side='left', padx=5)
        
        # I Entry
        iv = tk.StringVar(value=str(default_i[idx]))
        i_vars.append(iv)
        tk.Entry(row_frame, textvariable=iv, width=6).pack(side='left', padx=5)
        
        # D Entry
        dv = tk.StringVar(value=str(default_d[idx]))
        d_vars.append(dv)
        tk.Entry(row_frame, textvariable=dv, width=6).pack(side='left', padx=5)
        
        # Push Button callback using index closure
        def make_send_callback(j_idx=idx):
            def send_pid_callback():
                global pid_update_pending
                try:
                    p_val = float(p_vars[j_idx].get())
                    i_val = float(i_vars[j_idx].get())
                    d_val = float(d_vars[j_idx].get())
                    pid_update_pending = pack_generic_command(b'KT', [j_idx, int(p_val*1000), int(i_val*1000), int(d_val*1000), 0, 0])
                    print(f"Sent PID Update -> {joints[j_idx]}: P={p_val}, I={i_val}, D={d_val}")
                except ValueError:
                    print(f"Invalid Floating Point PID values for {joints[j_idx]}")
            return send_pid_callback
            
        tk.Button(row_frame, text="Push", command=make_send_callback(idx), bg="lightblue", font=('Arial', 8)).pack(side='left', padx=5)
        
    # Step Response Section
    step_frame = tk.LabelFrame(control_grid, text="Step Response Test", padx=5, pady=5)
    step_frame.pack(side='left', fill='y', expand=True, padx=5)
    
    tk.Label(step_frame, text="Size (°):").grid(row=0, column=0)
    step_amp_var = tk.StringVar(value="10.0")
    tk.Entry(step_frame, textvariable=step_amp_var, width=5).grid(row=0, column=1)
    
    tk.Label(step_frame, text="Time (s):").grid(row=0, column=2)
    step_dur_var = tk.StringVar(value="3.0")
    tk.Entry(step_frame, textvariable=step_dur_var, width=4).grid(row=0, column=3)
    
    # Step testing variables
    is_step_testing = False
    step_time_history = []
    step_target_history = []
    step_actual_history = []
    
    # Continuous scrolling plot history
    start_gui_time = time.time()
    time_history = []
    target_history = []
    actual_history = []
    
    def trigger_step_test():
        nonlocal is_step_testing, step_time_history, step_target_history, step_actual_history
        if is_step_testing:
            return
            
        try:
            step_amp = float(step_amp_var.get())
            step_dur = float(step_dur_var.get())
            if step_dur <= 0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Invalid Input", "Step size and duration must be valid numbers (duration > 0).")
            return
            
        if not initial_sync_done:
            messagebox.showwarning("Sync Warning", "Cannot run step test: serial port not synced yet.")
            return
            
        # Lock mode
        is_step_testing = True
        step_time_history = []
        step_target_history = []
        step_actual_history = []
        
        # Get active joint details
        joint_idx = plot_joint_var.get()
        joint_keys = ['m1', 'm2', 'm3', 'pitch', 'roll', 'z']
        active_key = joint_keys[joint_idx]
        baseline_val = targets[active_key]
        
        # Move to step position
        target_val = baseline_val + step_amp
        targets[active_key] = target_val
        if active_key in sliders:
            sliders[active_key].set(target_val)
            
        step_start_time = time.time()
        
        def step_loop():
            nonlocal is_step_testing, step_time_history, step_target_history, step_actual_history
            if not running or not is_step_testing:
                return
            elapsed = time.time() - step_start_time
            if elapsed < step_dur:
                step_time_history.append(elapsed)
                step_target_history.append(target_val)
                step_actual_history.append(feedback[joint_idx])
                
                # Update axes
                target_line.set_data(step_time_history, step_target_history)
                actual_line.set_data(step_time_history, step_actual_history)
                ax.set_xlim(0, step_dur)
                margin = max(2.0, abs(step_amp) * 0.1)
                ymin = min(min(step_target_history), min(step_actual_history)) - margin
                ymax = max(max(step_target_history), max(step_actual_history)) + margin
                ax.set_ylim(ymin, ymax)
                ax.set_title(f"Step Test - {joints[joint_idx]} (Running: {elapsed:.1f}s / {step_dur:.1f}s)", color='orange')
                canvas.draw_idle()
                
                root.after(50, step_loop)
            else:
                # Test finished: return joint to baseline
                targets[active_key] = baseline_val
                if active_key in sliders:
                    sliders[active_key].set(baseline_val)
                
                # Freeze graph
                ax.set_title(f"Step Test - {joints[joint_idx]} (COMPLETE: {step_amp:+.1f}° step)", color='lime')
                canvas.draw_idle()
                
        step_loop()
        
    def resume_plot():
        nonlocal is_step_testing, time_history, target_history, actual_history
        is_step_testing = False
        time_history = []
        target_history = []
        actual_history = []
        ax.set_title(f"Live Telemetry - {joints[plot_joint_var.get()]}", color='white')
        canvas.draw_idle()
        
    # Bind active joint radiobutton changes to auto-reset the plot history
    plot_joint_var.trace_add("write", lambda *args: resume_plot())
    
    tk.Button(step_frame, text="Trigger", command=trigger_step_test, bg="orange", fg="black", font=('Arial', 9, 'bold')).grid(row=0, column=4, padx=5)
    tk.Button(step_frame, text="Resume Live", command=resume_plot, bg="lightgreen", fg="black").grid(row=0, column=5, padx=5)
    
    # Calibration & Error Status frame
    status_frame = tk.Frame(top_frame)
    status_frame.pack(fill='x', padx=10, pady=2)
    
    calib_var = tk.BooleanVar(value=False)
    def toggle_calib():
        global is_calibration_mode
        is_calibration_mode = calib_var.get()
    tk.Checkbutton(status_frame, text="RAW Calibration Mode (Reads absolute 0-4096)", 
                   variable=calib_var, command=toggle_calib, font=('Arial', 9, 'bold'), fg="red").pack(side='left', padx=10)
                   
    pitch_err_label = tk.Label(status_frame, text="", font=('Arial', 10, 'bold'), fg="red", bg="#FFE0E0")
    pitch_err_label.pack(side='left', padx=10)
    pitch_err_label.pack_forget()
    
    # Feedback display
    fb_display_frame = tk.Frame(top_frame)
    fb_display_frame.pack(fill='x', padx=10, pady=2)
    
    tk.Label(fb_display_frame, text="Live Hardware Feedback:", font=('Arial', 10, 'bold')).pack(side='left', padx=5)
    fb_label = tk.Label(fb_display_frame, text="Waiting for feedback...", font=('Courier', 11), bg="black", fg="lime", width=42, height=2)
    fb_label.pack(side='left', padx=10)
    
    # Embed Matplotlib Figure in bottom_frame
    fig = Figure(figsize=(8, 4), dpi=100)
    fig.patch.set_facecolor('#1c1c1c')
    ax = fig.add_subplot(111)
    ax.set_facecolor('#111111')
    ax.tick_params(colors='white')
    ax.xaxis.label.set_color('white')
    ax.yaxis.label.set_color('white')
    ax.title.set_color('white')
    ax.grid(True, color='#333333')
    ax.set_xlabel("Time (seconds)")
    ax.set_ylabel("Angle (degrees)")
    
    target_line, = ax.plot([], [], 'r--', label='Target')
    actual_line, = ax.plot([], [], 'g-', label='Actual')
    ax.legend(facecolor='#1c1c1c', edgecolor='#333333', labelcolor='white')
    
    canvas = FigureCanvasTkAgg(fig, master=bottom_frame)
    canvas.get_tk_widget().pack(fill='both', expand=True, padx=5, pady=5)
    
    def update_feedback_ui():
        if not running: return
        
        # Pitch freeze error display
        msg = []
        if pitch_error:
            msg.append("⚠ PITCH LIMIT EXCEEDED")
        if z_error:
            msg.append("⚠ Z-AXIS COLLISION DETECTED")
            
        if msg:
            pitch_err_label.config(text=" | ".join(msg))
            pitch_err_label.pack(side='left', padx=10)
        else:
            pitch_err_label.pack_forget()
            
        if is_calibration_mode:
            t1 = f"M1: {int(feedback[0]):04d} | M2: {int(feedback[1]):04d} | M3: {int(feedback[2]):04d}"
            t2 = f"Pit:{int(feedback[3]):04d} | Rol:{int(feedback[4]):04d} | Z:  {int(feedback[5]):04d}"
        else:
            t1 = f"M1: {feedback[0]:6.1f} | M2: {feedback[1]:6.1f} | M3: {feedback[2]:6.1f}"
            t2 = f"Pit:{feedback[3]:6.1f} | Rol:{feedback[4]:6.1f} | Z:  {feedback[5]:6.1f}"
            
        fb_label.config(text=f"{t1}\n{t2}")
        
        # Rolling live telemetry plot update
        if not is_step_testing and initial_sync_done:
            try:
                joint_idx = plot_joint_var.get()
                joint_keys = ['m1', 'm2', 'm3', 'pitch', 'roll', 'z']
                target_val = targets[joint_keys[joint_idx]]
                actual_val = feedback[joint_idx]
                
                cur_t = time.time() - start_gui_time
                time_history.append(cur_t)
                target_history.append(target_val)
                actual_history.append(actual_val)
                
                # Keep last 10 seconds of history
                cutoff = cur_t - 10.0
                while time_history and time_history[0] < cutoff:
                    time_history.pop(0)
                    target_history.pop(0)
                    actual_history.pop(0)
                    
                if time_history:
                    target_line.set_data(time_history, target_history)
                    actual_line.set_data(time_history, actual_history)
                    ax.set_xlim(time_history[0], time_history[-1])
                    margin = 2.0
                    ymin = min(min(target_history), min(actual_history)) - margin
                    ymax = max(max(target_history), max(actual_history)) + margin
                    ax.set_ylim(ymin, ymax)
                    ax.set_title(f"Live Telemetry - {joints[joint_idx]}", color='white')
                    canvas.draw_idle()
            except Exception:
                pass
                
        root.after(50, update_feedback_ui)
        
    root.after(50, update_feedback_ui)
    root.mainloop()

if __name__ == '__main__':
    ports = list(serial.tools.list_ports.comports())
    
    print("--- Available Serial Ports ---")
    for p in ports:
        print(f"  {p.device} - {p.description}")
        
    port_name = input(f"\nEnter COM Port to connect [Default: COM15]: ").strip()
    if not port_name:
        port_name = 'COM15'
        
    t = threading.Thread(target=serial_thread, args=(port_name,), daemon=True)
    t.start()
    create_gui()
    running = False
