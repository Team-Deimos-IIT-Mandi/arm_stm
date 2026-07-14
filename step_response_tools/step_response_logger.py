#!/usr/bin/env python3
"""
step_response_logger.py — Open-Loop Step Response for Pitch & Roll

Sends a PWM step via 'P' mode (bypasses PID), logs raw encoder feedback.
Tests both Pitch and Roll simultaneously.

Usage:
    python step_response_logger.py --port /dev/ttyACM0 --pwm 150
    python step_response_logger.py --port /dev/ttyACM0 --pwm 150 --duration 0.8

Output: step_response_wrist.csv + step_response_wrist.png
"""

import serial
import serial.tools.list_ports
import struct
import time
import argparse
import csv
import sys

BAUD_RATE = 115200
FB_SIZE = 54
ARM_PROTOCOL_VERSION = 1
LOOP_HZ = 20  # Match test_usb_arm.py timing — 20Hz, NOT 50Hz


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


def pack_command(header: bytes, motor_cmds, flags=0) -> bytes:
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


def get_feedback(ser):
    """Read latest valid feedback frame with CRC check (same as test_usb_arm.py)."""
    try:
        in_waiting = ser.in_waiting
        if in_waiting < FB_SIZE:
            return None
        data = ser.read(in_waiting)
        # Search backwards for last valid 'FB' header
        idx = data.rfind(b'FB')
        while idx != -1:
            if len(data) - idx >= FB_SIZE:
                frame = data[idx:idx + FB_SIZE]
                unpacked = struct.unpack('<2s 6i 6i B B H', frame)
                expected_crc = crc16_ccitt(frame[:52])
                if expected_crc == unpacked[15]:
                    return {
                        'pos': list(unpacked[1:7]),
                        'vel': list(unpacked[7:13]),
                        'flags': unpacked[13],
                    }
            idx = data.rfind(b'FB', 0, idx)
    except Exception:
        pass
    return None


def sync_and_warmup(ser):
    """
    Full sync sequence matching test_usb_arm.py:
    Phase 1: Send RT packets until first valid FB response
    Phase 2: 10 more RT warmup packets so MCU sets comms_ok
    """
    print("Phase 1: Syncing...")
    fb = None
    for _ in range(40):
        ser.write(pack_command(b'RT', [0]*6))
        time.sleep(0.05)
        fb = get_feedback(ser)
        if fb is not None:
            print(f"  Got first FB! Raw encoders: {fb['pos']}")
            break

    if fb is None:
        return None

    print("Phase 2: Warmup (10 RT packets)...")
    for _ in range(10):
        ser.write(pack_command(b'RT', [0]*6))
        time.sleep(0.05)
        result = get_feedback(ser)
        if result is not None:
            fb = result

    print("  Sync complete!")
    return fb


def run_step_test(ser, pwm_pitch, pwm_roll, step_duration, pre_settle, post_settle):
    """
    Open-loop step test for both Pitch and Roll.

    Timeline:
      [0, pre_settle)                        → zero PWM (baseline)
      [pre_settle, pre_settle+step_duration) → apply PWM step
      [pre_settle+step_duration, total)      → zero PWM (coast-down)

    Sends PT (direct PWM) commands. Firmware returns raw encoder values.
    """
    total = pre_settle + step_duration + post_settle
    log = []
    phase = "BASELINE"

    print(f"\n  Test: Pitch PWM={pwm_pitch}, Roll PWM={pwm_roll}")
    print(f"  Timeline: {pre_settle}s baseline → {step_duration}s step → {post_settle}s coast")
    print(f"  {'─'*50}")

    t_start = time.time()
    last_print = 0
    dt = 1.0 / LOOP_HZ

    while True:
        elapsed = time.time() - t_start
        if elapsed >= total:
            break

        # Determine current phase
        if elapsed < pre_settle:
            p_pwm, r_pwm = 0, 0
            new_phase = "BASELINE"
        elif elapsed < pre_settle + step_duration:
            p_pwm, r_pwm = pwm_pitch, pwm_roll
            new_phase = "STEP ON"
        else:
            p_pwm, r_pwm = 0, 0
            new_phase = "COAST"

        if new_phase != phase:
            phase = new_phase
            print(f"  [{elapsed:.2f}s] → {phase}" +
                  (f" (Pitch={p_pwm}, Roll={r_pwm})" if phase == "STEP ON" else ""))

        # Send PWM command: [M1, M2, M3, Pitch, Roll, Z]
        ser.write(pack_command(b'PT', [0, 0, 0, p_pwm, r_pwm, 0]))
        time.sleep(dt)

        # Read feedback
        fb = get_feedback(ser)
        if fb is not None:
            log.append({
                'time': elapsed,
                'pwm_pitch': p_pwm,
                'pwm_roll': r_pwm,
                'raw_pitch': fb['pos'][3],
                'raw_roll': fb['pos'][4],
                'raw_m1': fb['pos'][0],
                'raw_m2': fb['pos'][1],
                'raw_m3': fb['pos'][2],
                'raw_z': fb['pos'][5],
            })

        # Status print every 0.5s
        if elapsed - last_print > 0.5 and fb is not None:
            last_print = elapsed
            print(f"  [{elapsed:.1f}s] Pitch raw={fb['pos'][3]:5d}  Roll raw={fb['pos'][4]:5d}")

    # Stop motors
    for _ in range(5):
        ser.write(pack_command(b'PT', [0]*6))
        time.sleep(0.05)

    print(f"  Done. {len(log)} valid samples.")
    return log


def save_csv(log, filename):
    """Save log to CSV."""
    with open(filename, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=[
            'time', 'pwm_pitch', 'pwm_roll',
            'raw_pitch', 'raw_roll',
            'raw_m1', 'raw_m2', 'raw_m3', 'raw_z'
        ])
        writer.writeheader()
        writer.writerows(log)
    print(f"  Saved: {filename} ({len(log)} rows)")


def plot_results(log, filename):
    """Quick plot of step response."""
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print("  [WARN] matplotlib not found, skipping plot")
        return

    t = [r['time'] for r in log]
    pitch_raw = [r['raw_pitch'] for r in log]
    roll_raw = [r['raw_roll'] for r in log]
    pwm_p = [r['pwm_pitch'] for r in log]
    pwm_r = [r['pwm_roll'] for r in log]

    fig, axes = plt.subplots(2, 2, figsize=(14, 8))
    fig.suptitle("Open-Loop Step Response — Pitch & Roll", fontsize=14, fontweight='bold')

    # Pitch response
    ax = axes[0, 0]
    ax.plot(t, pitch_raw, 'b.-', markersize=3, label='Pitch encoder')
    ax.set_ylabel('Raw encoder')
    ax.set_title('Pitch Response')
    ax.grid(True, alpha=0.3)
    ax.legend()

    # Pitch PWM
    ax = axes[1, 0]
    ax.plot(t, pwm_p, 'r-', linewidth=2)
    ax.set_ylabel('PWM')
    ax.set_xlabel('Time (s)')
    ax.set_title('Pitch PWM Input')
    ax.grid(True, alpha=0.3)

    # Roll response
    ax = axes[0, 1]
    ax.plot(t, roll_raw, 'g.-', markersize=3, label='Roll encoder')
    ax.set_ylabel('Raw encoder')
    ax.set_title('Roll Response')
    ax.grid(True, alpha=0.3)
    ax.legend()

    # Roll PWM
    ax = axes[1, 1]
    ax.plot(t, pwm_r, 'r-', linewidth=2)
    ax.set_ylabel('PWM')
    ax.set_xlabel('Time (s)')
    ax.set_title('Roll PWM Input')
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(filename, dpi=150)
    print(f"  Plot saved: {filename}")


def main():
    parser = argparse.ArgumentParser(description='Open-loop step response for Pitch & Roll')
    parser.add_argument('--port', default='/dev/ttyACM0', help='Serial port')
    parser.add_argument('--pwm', type=int, default=150, help='PWM amplitude (default: 150)')
    parser.add_argument('--pwm-pitch', type=int, default=None, help='Pitch PWM (overrides --pwm)')
    parser.add_argument('--pwm-roll', type=int, default=None, help='Roll PWM (overrides --pwm)')
    parser.add_argument('--duration', type=float, default=0.5, help='Step duration (default: 0.5s)')
    parser.add_argument('--pre', type=float, default=1.5, help='Pre-step baseline (default: 1.5s)')
    parser.add_argument('--post', type=float, default=2.0, help='Post-step coast (default: 2.0s)')
    parser.add_argument('--repeats', type=int, default=3, help='Number of repeats (default: 3)')
    parser.add_argument('--output', default='step_response_wrist.csv', help='Output CSV')
    args = parser.parse_args()

    pwm_pitch = args.pwm_pitch if args.pwm_pitch is not None else args.pwm
    pwm_roll = args.pwm_roll if args.pwm_roll is not None else args.pwm

    print(f"Opening {args.port}...")
    try:
        ser = serial.Serial(args.port, BAUD_RATE, timeout=0.1)
    except Exception as e:
        print(f"Error: {e}")
        print("Available ports:")
        for p in serial.tools.list_ports.comports():
            print(f"  {p.device}: {p.description}")
        sys.exit(1)

    fb = sync_and_warmup(ser)
    if fb is None:
        print("Failed to sync. Check connection.")
        ser.close()
        sys.exit(1)

    all_logs = []
    for rep in range(args.repeats):
        print(f"\n{'='*50}")
        print(f"  REPEAT {rep+1}/{args.repeats}")
        print(f"{'='*50}")

        log = run_step_test(ser, pwm_pitch, pwm_roll,
                            args.duration, args.pre, args.post)
        all_logs.extend(log)

        # Pause between repeats — send DT to keep comms alive
        if rep < args.repeats - 1:
            print("  Cooling 3s...")
            for _ in range(60):
                ser.write(pack_command(b'DT', [0]*6))
                time.sleep(0.05)

    # Save
    save_csv(all_logs, args.output)

    # Plot
    png_name = args.output.replace('.csv', '.png')
    plot_results(all_logs, png_name)

    # Clean shutdown
    for _ in range(10):
        ser.write(pack_command(b'DT', [0]*6))
        time.sleep(0.05)
    ser.close()

    print(f"\n  Next step:")
    print(f"    python fit_and_tune.py {args.output}")


if __name__ == '__main__':
    main()
