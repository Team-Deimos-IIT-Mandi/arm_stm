import serial
import struct
import time
import sys
import threading
import tkinter as tk
from tkinter import ttk
import tkinter.messagebox as messagebox
import serial.tools.list_ports

import matplotlib

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

# BAUD_RATE
BAUD_RATE = 115200

# Global target variables state — initialized to 0 as safe fallback if hardware sync fails
targets = {"m1": 0.0, "m2": 0.0, "m3": 0.0, "pitch": 0.0, "roll": 0.0, "z": 0.0}
feedback = [0.0] * 6
running = True
is_calibration_mode = False
initial_sync_done = False
pid_update_pending = None

# PID gains (or ADRC params if joint is ADRC) to automatically push to the STM32 on startup
# Format: [Kp, Ki, Kd] for PID, or [b0, wo, wc] for ADRC
PID_GAINS = [
    [4.0, 2.0, 0.05],  # M1 (PID)
    [1.0, 0.05, 0.05],  # M2 (PID)
    [10.0, 8.0, 2.5],  # M3 (ADRC: b0=10.0, wo=8.0, wc=2.5)
    [7.5, 8.0, 2.5],  # Pitch (ADRC)
    [7.1, 8.0, 2.5],  # Roll (ADRC)
    [1.0, 2.0, 0.35],  # Z (PID)
]
pitch_error = False  # Set when firmware reports pitch freeze
z_error = False  # Set when firmware reports Z-axis collision

# Z-axis S-curve velocity profiling config & statex1
z_max_speed = 20.0  # default max speed in deg/s
z_trap_pos = None
z_trap_vel = 0.0
z_smooth_queue = []


def update_z_scurve(target_z, max_v, dt=0.05):
    global z_trap_pos, z_trap_vel, z_smooth_queue

    if z_trap_pos is None:
        z_trap_pos = target_z
        z_smooth_queue = [target_z] * 10

    # Hardcoded smooth acceleration for Z-axis (takes 2s to reach max_v)
    max_a = max_v * 0.5
    if max_a < 1.0:
        max_a = 1.0

    stop_dist = (z_trap_vel**2) / (2.0 * max_a)
    direction = 1.0 if target_z > z_trap_pos else -1.0
    dist_to_target = abs(target_z - z_trap_pos)

    if dist_to_target <= stop_dist + (abs(z_trap_vel) * dt):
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
    if len(z_smooth_queue) > 15:  # 0.75s smoothing tail
        z_smooth_queue.pop(0)

    return sum(z_smooth_queue) / len(z_smooth_queue)


# Protocol constants
ARM_PROTOCOL_VERSION = 1
CMD_SIZE = 31  # header (2s) + 6i + flags (B) + version (B) + crc (H) + footer (c)
FB_SIZE = 54  # header (2s) + 6i (pos) + 6i (vel) + flags (B) + version (B) + crc (H)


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
        idx = data.rfind(b"FB")
        while idx != -1:
            if len(data) - idx >= FB_SIZE:
                return data[idx : idx + FB_SIZE]
            idx = data.rfind(b"FB", 0, idx)
    except Exception:
        pass
    return None


def pack_generic_command(header: bytes, motor_cmds, flags=0) -> bytes:
    """Pack a generic 31-byte command with version and CRC-16."""
    partial = struct.pack(
        "<2s 6i B B",
        header,
        int(motor_cmds[0]),
        int(motor_cmds[1]),
        int(motor_cmds[2]),
        int(motor_cmds[3]),
        int(motor_cmds[4]),
        int(motor_cmds[5]),
        flags,
        ARM_PROTOCOL_VERSION,
    )
    crc = crc16_ccitt(partial)
    return struct.pack(
        "<2s 6i B B H c",
        header,
        int(motor_cmds[0]),
        int(motor_cmds[1]),
        int(motor_cmds[2]),
        int(motor_cmds[3]),
        int(motor_cmds[4]),
        int(motor_cmds[5]),
        flags,
        ARM_PROTOCOL_VERSION,
        crc,
        b"\n",
    )


def pack_command(m1, m2, m3, pitch, roll, z, is_calib):
    # The STM32 code expects values multiplied by 1000
    header = b"DT" if is_calib else b"ST"
    return pack_generic_command(
        header,
        [
            int(m1 * 1000),
            int(m2 * 1000),
            int(m3 * 1000),
            int(pitch * 1000),
            int(roll * 1000),
            int(z * 1000),
        ],
    )


def push_pid_gains(ser):
    print("Pushing PID gains to STM32...")
    for idx, gains in enumerate(PID_GAINS):
        kp, ki, kd = gains
        # Pack command KT
        cmd_bytes = pack_generic_command(
            b"KT", [idx, int(kp * 1000), int(ki * 1000), int(kd * 1000), 0, 0]
        )
        try:
            ser.write(cmd_bytes)
            time.sleep(0.02)  # Give the STM32 a brief moment to process the packet
        except Exception as e:
            print(f"Error pushing PID gains for joint {idx}: {e}")
            break
    print("PID gains pushed successfully.")


def serial_thread(port_name):
    global feedback, running, initial_sync_done, pid_update_pending, pitch_error, z_error

    print(f"Serial thread started for {port_name}")

    while running:
        # Try to connect
        try:
            ser = serial.Serial(port_name, BAUD_RATE, timeout=0.1)
            print(f"Successfully connected to {port_name}!")
        except Exception as e:
            print(f"Serial port connection failed: {e}. Retrying in 1 second...")
            time.sleep(1.0)
            continue

        # Phase 1: Hardware Sync — actively send RT packets and listen for the first FB response
        start_time = time.time()
        sync_success = False
        while running and (time.time() - start_time < 2.0):
            sync_cmd = pack_generic_command(b"RT", [0] * 6)
            try:
                ser.write(sync_cmd)
                raw_data = get_latest_feedback_frame(ser)
                if raw_data is not None:
                    unpacked = struct.unpack("<2s 6i 6i B B H", raw_data)
                    fb_checksum = unpacked[15]
                    expected_cs = crc16_ccitt(raw_data[:52])
                    if expected_cs == fb_checksum:
                        feedback = [val / 1000.0 for val in unpacked[1:7]]
                        if not initial_sync_done:
                            targets["m1"] = feedback[0]
                            targets["m2"] = feedback[1]
                            targets["m3"] = feedback[2]
                            targets["pitch"] = feedback[3]
                            targets["roll"] = feedback[4]
                            targets["z"] = feedback[5]
                            initial_sync_done = True
                            print("Hardware synced! GUI is live.")
                        sync_success = True
                        break
            except Exception:
                break  # connection failed, break out of sync and reconnect
            time.sleep(0.05)

        if not sync_success:
            try:
                ser.close()
            except Exception:
                pass
            continue

        # Phase 2: RT warmup — send more RT packets so the MCU finishes its comms_ok
        warmup_success = True
        WARMUP_COUNT = 10  # ~500ms of RT packets at 20Hz
        for _ in range(WARMUP_COUNT):
            if not running:
                break
            warmup_cmd = pack_command(
                targets["m1"],
                targets["m2"],
                targets["m3"],
                targets["pitch"],
                targets["roll"],
                targets["z"],
                False,
            )
            warmup_cmd = b"RT" + warmup_cmd[2:]
            try:
                ser.write(warmup_cmd)
                raw_data = get_latest_feedback_frame(ser)
                if raw_data is not None:
                    unpacked = struct.unpack("<2s 6i 6i B B H", raw_data)
                    fb_checksum = unpacked[15]
                    expected_cs = crc16_ccitt(raw_data[:52])
                    if expected_cs == fb_checksum:
                        feedback = [val / 1000.0 for val in unpacked[1:7]]
            except Exception:
                warmup_success = False
                break
            time.sleep(0.05)

        if not warmup_success:
            try:
                ser.close()
            except Exception:
                pass
            continue

        # Phase 3: Hardware sync complete. Holding current positions.
        print("Alignment complete! Arm will hold its current physical position.")

        # Phase 4: Main loop — now safe to send real ST commands
        while running:
            if pid_update_pending is not None:
                cmd_bytes = pid_update_pending
                pid_update_pending = None
            else:
                cmd_bytes = pack_command(
                    targets["m1"],
                    targets["m2"],
                    targets["m3"],
                    targets["pitch"],
                    targets["roll"],
                    targets["z"],
                    is_calibration_mode,
                )

            try:
                ser.write(cmd_bytes)

                # Flush and Parse Feedback Data
                raw_data = get_latest_feedback_frame(ser)
                if raw_data is not None:
                    unpacked = struct.unpack("<2s 6i 6i B B H", raw_data)
                    fb_flags = unpacked[13]  # flags byte
                    fb_checksum = unpacked[15]  # checksum byte

                    expected_cs = crc16_ccitt(raw_data[:52])  # CRC over first 52 bytes
                    if expected_cs == fb_checksum:
                        if is_calibration_mode:
                            feedback = list(unpacked[1:7])  # Raw integers (0-4095)
                        else:
                            fb_vals = [val / 1000.0 for val in unpacked[1:7]]
                            pitch_error = bool(fb_flags & 0x01)
                            z_error = bool(fb_flags & 0x02)
                            feedback = fb_vals
            except Exception as e:
                print("Serial disconnected or error:", e)
                break

            # Send packets at roughly 20Hz
            time.sleep(0.05)

        try:
            ser.close()
        except Exception:
            pass


def on_closing(root):
    global running
    running = False
    root.destroy()


def create_gui():
    root = tk.Tk()
    root.title("STM32 Robot Arm Control")
    root.protocol("WM_DELETE_WINDOW", lambda: on_closing(root))

    # Modern Dark Theme Styling
    root.configure(bg="#1e1e1e")
    style = ttk.Style(root)
    style.theme_use("clam")
    style.configure(
        ".", background="#1e1e1e", foreground="#e0e0e0", font=("Helvetica", 10)
    )
    style.configure("TFrame", background="#1e1e1e")
    style.configure("TLabel", background="#1e1e1e", foreground="#e0e0e0")
    style.configure(
        "TButton",
        background="#3a3a3a",
        foreground="white",
        font=("Helvetica", 10, "bold"),
        borderwidth=0,
    )
    style.map("TButton", background=[("active", "#505050")])
    style.configure("TRadiobutton", background="#1e1e1e", foreground="white")
    style.configure(
        "TCheckbutton",
        background="#1e1e1e",
        foreground="#4a90e2",
        font=("Helvetica", 11, "bold"),
    )
    style.configure("TLabelframe", background="#1e1e1e", bordercolor="#444444")
    style.configure(
        "TLabelframe.Label",
        background="#1e1e1e",
        foreground="#4a90e2",
        font=("Helvetica", 11, "bold"),
    )

    # Start maximized
    try:
        root.state("zoomed")
    except Exception:
        root.geometry("1024x768")

    # Split layout: Top half controls, Bottom half graph
    top_frame = tk.Frame(root, bg="#1e1e1e")
    top_frame.pack(side="top", fill="x", padx=15, pady=10)

    bottom_frame = tk.Frame(root, bg="#1e1e1e")
    bottom_frame.pack(side="bottom", fill="both", expand=True, padx=15, pady=10)

    sliders = {}

    def update_targets(val=None):
        try:
            if "m1" in sliders:
                targets["m1"] = sliders["m1"].get()
            if "m2" in sliders:
                targets["m2"] = sliders["m2"].get()
            if "m3" in sliders:
                targets["m3"] = sliders["m3"].get()
            if "pitch" in sliders:
                targets["pitch"] = sliders["pitch"].get()
            if "roll" in sliders:
                targets["roll"] = sliders["roll"].get()
            if "z" in sliders:
                targets["z"] = sliders["z"].get()
        except (tk.TclError, KeyError):
            pass  # Ignore mid-typing blank or initialization errors

    def create_slider(name, label, min_val, max_val, init_val):
        frame = tk.Frame(top_frame, bg="#1e1e1e")
        frame.pack(fill="x", padx=10, pady=2)
        tk.Label(
            frame,
            text=label,
            width=15,
            anchor="w",
            bg="#1e1e1e",
            fg="white",
            font=("Helvetica", 10, "bold"),
        ).pack(side="left")
        clamped_val = max(min(init_val, max_val), min_val)
        v = tk.DoubleVar(value=clamped_val)
        sliders[name] = v
        s = tk.Scale(
            frame,
            variable=v,
            from_=min_val,
            to=max_val,
            resolution=0.1,
            orient="horizontal",
            length=250,
            command=update_targets,
            bg="#2d2d2d",
            fg="white",
            highlightthickness=0,
            troughcolor="#444444",
        )
        s.pack(side="left")

        e = tk.Entry(
            frame,
            textvariable=v,
            width=7,
            font=("Helvetica", 11),
            justify="center",
            bg="#2d2d2d",
            fg="white",
            insertbackground="white",
        )
        e.pack(side="left", padx=15)
        e.bind("<Return>", lambda event: update_targets())
        e.bind("<FocusOut>", lambda event: update_targets())

        if name == "z":
            tk.Label(
                frame,
                text="Z Speed Scale (%):",
                font=("Helvetica", 9),
                bg="#1e1e1e",
                fg="#aaaaaa",
            ).pack(side="left", padx=(20, 5))
            sc_var = tk.DoubleVar(value=30.0)

            def update_z_speed_scaler(val):
                global pid_update_pending
                try:
                    scaler = float(val) / 100.0
                    pid_update_pending = pack_generic_command(
                        b"KT", [10, int(scaler * 1000), 0, 0, 0, 0]
                    )
                except Exception:
                    pass

            sc_scale = tk.Scale(
                frame,
                variable=sc_var,
                from_=5.0,
                to=100.0,
                resolution=5.0,
                orient="horizontal",
                length=120,
                command=update_z_speed_scaler,
            )
            sc_scale.pack(side="left")

    # Wait for serial thread to capture physical feedback (max 1s)
    start_wait = time.time()
    while not initial_sync_done and running and (time.time() - start_wait < 1.0):
        root.update()
        time.sleep(0.01)

    # Sliders default to current resting state via targets dict
    create_slider("m1", "M1 (Link 1)", -31.0, 31.0, targets["m1"])
    create_slider("m2", "M2 (Link 2)", -23.0, 23.0, targets["m2"])
    create_slider("m3", "M3 (Link 3)", -160.0, 160.0, targets["m3"])
    create_slider("pitch", "Pitch", -80.0, 80.0, targets["pitch"])
    create_slider("roll", "Roll", 0.0, 360.0, targets["roll"])
    create_slider("z", "Z-Axis", -180.0, 180.0, targets["z"])

    # Grid configuration frame for tuning and step controls side-by-side
    control_grid = tk.Frame(top_frame, bg="#1e1e1e")
    control_grid.pack(fill="x", padx=10, pady=10)

    # PID Tuning Section
    pid_frame = tk.LabelFrame(
        control_grid,
        text="Live PID Tuning (Pushes KT Packets)",
        padx=10,
        pady=5,
        bg="#2a2a2a",
        fg="#4a90e2",
        font=("Helvetica", 11, "bold"),
    )
    pid_frame.pack(side="left", fill="both", expand=True, padx=5)

    joints = [
        "M1 (Link 1)",
        "M2 (Link 2)",
        "M3 (ADRC)",
        "Pitch (ADRC)",
        "Roll (ADRC)",
        "Z-Axis",
    ]
    default_p = [4.0, 1.0, 10.0, 7.5, 7.1, 1.0]  # P-gain or ADRC_b0
    default_i = [2.0, 0.05, 8.0, 8.0, 8.0, 2.0]  # I-gain or ADRC_wo
    default_d = [0.05, 0.05, 2.5, 2.5, 2.5, 0.35]  # D-gain or ADRC_wc

    p_vars = []
    i_vars = []
    d_vars = []
    plot_joint_var = tk.IntVar(value=2)  # Default selection: M3 (index 2)

    # Header row
    hdr_frame = tk.Frame(pid_frame, bg="#2a2a2a")
    hdr_frame.pack(fill="x", pady=5)
    tk.Label(
        hdr_frame,
        text="Plot",
        width=4,
        anchor="center",
        font=("Helvetica", 9, "bold"),
        bg="#2a2a2a",
        fg="#aaaaaa",
    ).pack(side="left")
    tk.Label(
        hdr_frame,
        text="Joint Name",
        width=12,
        anchor="w",
        font=("Helvetica", 9, "bold"),
        bg="#2a2a2a",
        fg="#aaaaaa",
    ).pack(side="left")
    tk.Label(
        hdr_frame,
        text="P",
        width=8,
        anchor="center",
        font=("Helvetica", 9, "bold"),
        bg="#2a2a2a",
        fg="#aaaaaa",
    ).pack(side="left")
    tk.Label(
        hdr_frame,
        text="I",
        width=8,
        anchor="center",
        font=("Helvetica", 9, "bold"),
        bg="#2a2a2a",
        fg="#aaaaaa",
    ).pack(side="left")
    tk.Label(
        hdr_frame,
        text="D",
        width=8,
        anchor="center",
        font=("Helvetica", 9, "bold"),
        bg="#2a2a2a",
        fg="#aaaaaa",
    ).pack(side="left")

    for idx, name in enumerate(joints):
        row_frame = tk.Frame(pid_frame, bg="#2a2a2a")
        row_frame.pack(fill="x", pady=2)

        # Radiobutton for selecting active plotting joint
        tk.Radiobutton(
            row_frame,
            variable=plot_joint_var,
            value=idx,
            bg="#2a2a2a",
            selectcolor="#1e1e1e",
            activebackground="#2a2a2a",
        ).pack(side="left", padx=(5, 5))

        # Joint Label
        tk.Label(
            row_frame,
            text=name,
            width=12,
            anchor="w",
            bg="#2a2a2a",
            fg="white",
            font=("Helvetica", 10),
        ).pack(side="left")

        # P Entry
        pv = tk.StringVar(value=str(default_p[idx]))
        p_vars.append(pv)
        tk.Entry(
            row_frame,
            textvariable=pv,
            width=6,
            bg="#1e1e1e",
            fg="white",
            insertbackground="white",
            justify="center",
        ).pack(side="left", padx=5)

        # I Entry
        iv = tk.StringVar(value=str(default_i[idx]))
        i_vars.append(iv)
        tk.Entry(
            row_frame,
            textvariable=iv,
            width=6,
            bg="#1e1e1e",
            fg="white",
            insertbackground="white",
            justify="center",
        ).pack(side="left", padx=5)

        # D Entry
        dv = tk.StringVar(value=str(default_d[idx]))
        d_vars.append(dv)
        tk.Entry(
            row_frame,
            textvariable=dv,
            width=6,
            bg="#1e1e1e",
            fg="white",
            insertbackground="white",
            justify="center",
        ).pack(side="left", padx=5)

        # Push Button callback using index closure
        def make_send_callback(j_idx=idx):
            def send_pid_callback():
                global pid_update_pending
                try:
                    p_val = float(p_vars[j_idx].get())
                    i_val = float(i_vars[j_idx].get())
                    d_val = float(d_vars[j_idx].get())
                    pid_update_pending = pack_generic_command(
                        b"KT",
                        [
                            j_idx,
                            int(p_val * 1000),
                            int(i_val * 1000),
                            int(d_val * 1000),
                            0,
                            0,
                        ],
                    )
                    print(
                        f"Sent PID Update -> {joints[j_idx]}: P={p_val}, I={i_val}, D={d_val}"
                    )
                except ValueError:
                    print(f"Invalid Floating Point PID values for {joints[j_idx]}")

            return send_pid_callback

        tk.Button(
            row_frame,
            text="Push",
            command=make_send_callback(idx),
            bg="#4a90e2",
            fg="white",
            font=("Helvetica", 9, "bold"),
            width=5,
        ).pack(side="left", padx=10)

    # Step Response Tools Frame
    step_frame = tk.LabelFrame(
        control_grid,
        text="Step Response Tools",
        padx=10,
        pady=10,
        bg="#2a2a2a",
        fg="#4a90e2",
        font=("Helvetica", 11, "bold"),
    )
    step_frame.pack(side="left", fill="both", expand=True, padx=5)

    tk.Label(step_frame, text="Amplitude (deg):", bg="#2a2a2a", fg="white").grid(
        row=0, column=0, padx=5, sticky="e"
    )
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
            messagebox.showerror(
                "Invalid Input",
                "Step size and duration must be valid numbers (duration > 0).",
            )
            return

        if not initial_sync_done:
            messagebox.showwarning(
                "Sync Warning", "Cannot run step test: serial port not synced yet."
            )
            return

        # Lock mode
        is_step_testing = True
        step_time_history = []
        step_target_history = []
        step_actual_history = []

        # Get active joint details
        joint_idx = plot_joint_var.get()
        joint_keys = ["m1", "m2", "m3", "pitch", "roll", "z"]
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
                ax.set_title(
                    f"Step Test - {joints[joint_idx]} (Running: {elapsed:.1f}s / {step_dur:.1f}s)",
                    color="orange",
                )
                canvas.draw_idle()

                root.after(50, step_loop)
            else:
                # Test finished: return joint to baseline
                targets[active_key] = baseline_val
                if active_key in sliders:
                    sliders[active_key].set(baseline_val)

                # Freeze graph
                ax.set_title(
                    f"Step Test - {joints[joint_idx]} (COMPLETE: {step_amp:+.1f}° step)",
                    color="lime",
                )
                canvas.draw_idle()

        step_loop()

    def resume_plot():
        nonlocal is_step_testing, time_history, target_history, actual_history
        is_step_testing = False
        time_history = []
        target_history = []
        actual_history = []
        ax.set_title(f"Live Telemetry - {joints[plot_joint_var.get()]}", color="white")
        canvas.draw_idle()

    # Bind active joint radiobutton changes to auto-reset the plot history
    plot_joint_var.trace_add("write", lambda *args: resume_plot())

    tk.Button(
        step_frame,
        text="Trigger Test",
        command=trigger_step_test,
        bg="#e67e22",
        fg="white",
        font=("Helvetica", 9, "bold"),
    ).grid(row=0, column=4, padx=10)
    tk.Button(
        step_frame,
        text="Resume Live",
        command=resume_plot,
        bg="#2ecc71",
        fg="white",
        font=("Helvetica", 9, "bold"),
    ).grid(row=0, column=5, padx=5)

    # Calibration & Error Status frame
    status_frame = tk.Frame(top_frame, bg="#1e1e1e")
    status_frame.pack(fill="x", padx=10, pady=5)

    # Feedback display inside the status frame to organize them together
    fb_display_frame = tk.Frame(
        status_frame, bg="#1c1c1c", highlightbackground="#444444", highlightthickness=2
    )
    fb_display_frame.pack(side="left", padx=5, pady=2, fill="y")

    # Raw encoder toggle switch
    calib_var = tk.BooleanVar(value=False)

    def toggle_calib():
        global is_calibration_mode
        is_calibration_mode = calib_var.get()

    tk.Label(
        fb_display_frame,
        text="Telemetry:",
        font=("Helvetica", 10, "bold"),
        bg="#1c1c1c",
        fg="#4a90e2",
    ).pack(side="left", padx=10)
    fb_label = tk.Label(
        fb_display_frame,
        text="Waiting for feedback...",
        font=("Courier", 12, "bold"),
        bg="#1c1c1c",
        fg="#00ff00",
        width=42,
        height=2,
    )
    fb_label.pack(side="left", padx=10)

    tk.Checkbutton(
        fb_display_frame,
        text="SHOW RAW ENCODER",
        variable=calib_var,
        command=toggle_calib,
        font=("Helvetica", 10, "bold"),
        bg="#1c1c1c",
        fg="#ff4757",
        selectcolor="#1e1e1e",
        activebackground="#1c1c1c",
    ).pack(side="right", padx=15)

    def home_arm():
        home_positions = {
            "m1": 0.0,
            "m2": 0.0,
            "m3": 0.0,
            "pitch": 0.0,
            "roll": 0.0,
            "z": 0.0,
        }
        for name, val in home_positions.items():
            if name in sliders:
                sliders[name].set(val)
                targets[name] = val

    tk.Button(
        status_frame,
        text="HOME ARM",
        command=home_arm,
        bg="#ff4757",
        fg="white",
        font=("Helvetica", 11, "bold"),
        width=12,
    ).pack(side="right", padx=20)

    pitch_err_label = tk.Label(
        status_frame, text="", font=("Helvetica", 10, "bold"), fg="red", bg="#1e1e1e"
    )
    pitch_err_label.pack(side="right", padx=10)
    pitch_err_label.pack_forget()

    # Embed Matplotlib Figure in bottom_frame
    fig = Figure(figsize=(8, 4), dpi=100)
    fig.patch.set_facecolor("#1c1c1c")
    ax = fig.add_subplot(111)
    ax.set_facecolor("#111111")
    ax.tick_params(colors="white")
    ax.xaxis.label.set_color("white")
    ax.yaxis.label.set_color("white")
    ax.title.set_color("white")
    ax.grid(True, color="#333333")
    ax.set_xlabel("Time (seconds)")
    ax.set_ylabel("Angle (degrees)")

    (target_line,) = ax.plot([], [], "r--", label="Target")
    (actual_line,) = ax.plot([], [], "g-", label="Actual")
    ax.legend(facecolor="#1c1c1c", edgecolor="#333333", labelcolor="white")

    canvas = FigureCanvasTkAgg(fig, master=bottom_frame)
    canvas.get_tk_widget().pack(fill="both", expand=True, padx=5, pady=5)

    def update_feedback_ui():
        if not running:
            return

        # Pitch freeze error display
        msg = []
        if pitch_error:
            msg.append("⚠ PITCH LIMIT EXCEEDED")
        if z_error:
            msg.append("⚠ Z-AXIS COLLISION DETECTED")

        if msg:
            pitch_err_label.config(text=" | ".join(msg))
            pitch_err_label.pack(side="left", padx=10)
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
                joint_keys = ["m1", "m2", "m3", "pitch", "roll", "z"]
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
                    ax.set_title(f"Live Telemetry - {joints[joint_idx]}", color="white")
                    canvas.draw_idle()
            except Exception:
                pass

        root.after(50, update_feedback_ui)

    root.after(50, update_feedback_ui)
    root.mainloop()


if __name__ == "__main__":
    ports = list(serial.tools.list_ports.comports())

    print("--- Available Serial Ports ---")
    stm_port = None
    for p in ports:
        print(f"  {p.device} - {p.description}")
        if "STM32" in p.description or "Virtual ComPort" in p.description:
            stm_port = p.device

    if stm_port:
        port_name = stm_port
        print(f"\nAuto-connecting to STM32 at: {port_name}")
    else:
        port_name = "COM15"
        print(f"\nSTM32 not automatically detected, defaulting to: {port_name}")

    t = threading.Thread(target=serial_thread, args=(port_name,), daemon=True)
    t.start()
    create_gui()
    running = False
