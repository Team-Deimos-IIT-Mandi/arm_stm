#!/usr/bin/env python3
import csv
import numpy as np
import matplotlib.pyplot as plt
import sys

JOINT_NAMES = ['m1', 'm2', 'm3', 'pitch', 'roll', 'z']

def get_header_name(prefix, j):
    if j in ['m1', 'm2', 'm3']:
        return f"{prefix}_{j.upper()}"
    else:
        return f"{prefix}_{j.capitalize()}"

def load_data(filepath):
    data = []
    with open(filepath, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            parsed = {}
            parsed['t'] = float(row['Timestamp'])
            for j in JOINT_NAMES:
                parsed[f'cmd_{j}'] = float(row[get_header_name('Cmd', j)])
                parsed[f'fb_{j}'] = float(row[get_header_name('Fb', j)])
                parsed[f'err_{j}'] = float(row[get_header_name('Err', j)])
            data.append(parsed)
    return data

def analyze_telemetry(data):
    # Detect transitions by looking at target changes
    blocks = []
    current_block = []
    
    prev_cmd = [data[0][f'cmd_{j}'] for j in JOINT_NAMES]
    current_block.append(data[0])
    
    for row in data[1:]:
        cmd = [row[f'cmd_{j}'] for j in JOINT_NAMES]
        # Check if targets changed significantly
        if any(abs(c - p) > 0.05 for c, p in zip(cmd, prev_cmd)):
            if len(current_block) > 10:  # Ignore tiny transient blocks
                blocks.append(current_block)
            current_block = [row]
        else:
            current_block.append(row)
        prev_cmd = cmd
    if len(current_block) > 10:
        blocks.append(current_block)
        
    print(f"Detected {len(blocks)} steady-state target blocks.")
    
    home_runs = []
    target_runs = []
    
    for idx, block in enumerate(blocks):
        # Determine if Home or Target block based on Z command
        cmd_z = block[0]['cmd_z']
        is_home = abs(cmd_z) < 5.0
        
        # Calculate settling time for each joint
        # Settling time is when the feedback is within a threshold of the target and stays there
        start_time = block[0]['t']
        block_duration = block[-1]['t'] - start_time
        
        settling_times = {}
        settled_vals = {}
        max_overshoots = {}
        
        for j in JOINT_NAMES:
            target_val = block[0][f'cmd_{j}']
            # Final position is the average of the last 10 samples
            final_val = np.mean([row[f'fb_{j}'] for row in block[-10:]])
            settled_vals[j] = final_val
            
            # Find the time when it stays within 0.5 degrees of the final value
            threshold = 0.5
            settled_idx = len(block) - 1
            for k in range(len(block) - 1, -1, -1):
                fb = block[k][f'fb_{j}']
                if abs(fb - final_val) > threshold:
                    settled_idx = k + 1
                    break
            
            settling_idx = min(settled_idx, len(block) - 1)
            settling_time = block[settling_idx]['t'] - start_time
            settling_times[j] = settling_time
            
            # Max error during transition
            errors = [abs(row[f'cmd_{j}'] - row[f'fb_{j}']) for row in block]
            max_overshoots[j] = max(errors)
            
        run_data = {
            'index': idx,
            'duration': block_duration,
            'settled_vals': settled_vals,
            'settling_times': settling_times,
            'max_overshoots': max_overshoots,
            'cmd_z': cmd_z
        }
        
        if is_home:
            home_runs.append(run_data)
        else:
            target_runs.append(run_data)
            
    return home_runs, target_runs

def main():
    filepath = 'logs.csv'
    print(f"Loading {filepath}...")
    try:
        data = load_data(filepath)
    except FileNotFoundError:
        print(f"Error: {filepath} not found.")
        sys.exit(1)
        
    home_runs, target_runs = analyze_telemetry(data)
    
    # 1. Plot Settling Times over trials
    # Let's count how many target runs we have
    num_trials = min(len(home_runs), len(target_runs))
    trials = list(range(1, num_trials + 1))
    
    fig, axes = plt.subplots(3, 2, figsize=(14, 10))
    fig.suptitle("Telemetry Analysis: Performance Degradation & Drift over 50 Trials", fontsize=16, fontweight='bold')
    
    # Plot 1: Settling Times for Target Runs
    ax1 = axes[0, 0]
    for j in JOINT_NAMES:
        times = [run['settling_times'][j] for run in target_runs[:num_trials]]
        ax1.plot(trials, times, 'o-', label=j.upper())
    ax1.set_title("Settling Time to Target Position vs. Trial #", fontsize=12, fontweight='bold')
    ax1.set_xlabel("Trial #")
    ax1.set_ylabel("Settling Time (seconds)")
    ax1.grid(True, linestyle=':', alpha=0.6)
    ax1.legend(loc='best')
    
    # Plot 2: Settling Times for Home Runs
    ax2 = axes[0, 1]
    for j in JOINT_NAMES:
        times = [run['settling_times'][j] for run in home_runs[:num_trials]]
        ax2.plot(trials, times, 'o-', label=j.upper())
    ax2.set_title("Settling Time to Home (0.0) vs. Trial #", fontsize=12, fontweight='bold')
    ax2.set_xlabel("Trial #")
    ax2.set_ylabel("Settling Time (seconds)")
    ax2.grid(True, linestyle=':', alpha=0.6)
    ax2.legend(loc='best')
    
    # Plot 3: Home Position Drift (achieved position at Home)
    ax3 = axes[1, 0]
    for j in JOINT_NAMES:
        vals = [run['settled_vals'][j] for run in home_runs[:num_trials]]
        # Subtract initial home to see the relative drift
        initial_val = vals[0]
        drift = [v - initial_val for v in vals]
        ax3.plot(trials, drift, '.-', label=j.upper())
    ax3.set_title("Home Position Drift (Relative to Trial 1)", fontsize=12, fontweight='bold')
    ax3.set_xlabel("Trial #")
    ax3.set_ylabel("Drift (degrees)")
    ax3.grid(True, linestyle=':', alpha=0.6)
    ax3.legend(loc='best')
    
    # Plot 4: Target Position Drift (achieved position at Target)
    ax4 = axes[1, 1]
    for j in JOINT_NAMES:
        vals = [run['settled_vals'][j] for run in target_runs[:num_trials]]
        initial_val = vals[0]
        drift = [v - initial_val for v in vals]
        ax4.plot(trials, drift, '.-', label=j.upper())
    ax4.set_title("Target Position Drift (Relative to Trial 1)", fontsize=12, fontweight='bold')
    ax4.set_xlabel("Trial #")
    ax4.set_ylabel("Drift (degrees)")
    ax4.grid(True, linestyle=':', alpha=0.6)
    ax4.legend(loc='best')
    
    # Plot 5: Maximum Overshoot / Transient Error during Target transition
    ax5 = axes[2, 0]
    for j in JOINT_NAMES:
        overshoots = [run['max_overshoots'][j] for run in target_runs[:num_trials]]
        ax5.plot(trials, overshoots, 's-', label=j.upper())
    ax5.set_title("Max Error during Transition vs. Trial #", fontsize=12, fontweight='bold')
    ax5.set_xlabel("Trial #")
    ax5.set_ylabel("Max Error (degrees)")
    ax5.grid(True, linestyle=':', alpha=0.6)
    ax5.legend(loc='best')
    
    # Plot 6: Overall Transition Settle Duration trend (average settling time of all joints)
    ax6 = axes[2, 1]
    avg_settling_target = []
    avg_settling_home = []
    for t_run, h_run in zip(target_runs[:num_trials], home_runs[:num_trials]):
        avg_settling_target.append(np.mean([t_run['settling_times'][j] for j in JOINT_NAMES]))
        avg_settling_home.append(np.mean([h_run['settling_times'][j] for j in JOINT_NAMES]))
        
    ax6.plot(trials, avg_settling_target, '^--', color='blue', label='Avg Target Settle')
    ax6.plot(trials, avg_settling_home, 'v--', color='red', label='Avg Home Settle')
    ax6.set_title("Mean Settling Time Trend (All Joints)", fontsize=12, fontweight='bold')
    ax6.set_xlabel("Trial #")
    ax6.set_ylabel("Average Settling Time (seconds)")
    ax6.grid(True, linestyle=':', alpha=0.6)
    ax6.legend(loc='best')
    
    plt.tight_layout(rect=[0, 0.03, 1, 0.95])
    plt.savefig('telemetry_analysis.png', dpi=300)
    print("Saved telemetry analysis plot as telemetry_analysis.png.")
    
    # Print out summary text
    print("\n========================================")
    print(" Telemetry Summary & Diagnosis          ")
    print("========================================")
    print(f"Total Trials Analyzed: {num_trials}")
    print("\n1. Settling Time Trend (First vs. Last Trial):")
    for j in JOINT_NAMES:
        first_t = target_runs[0]['settling_times'][j]
        last_t = target_runs[num_trials - 1]['settling_times'][j]
        diff_t = last_t - first_t
        pct = (diff_t / first_t * 100) if first_t > 0 else 0
        print(f"  Joint {j.upper()}: First={first_t:.2f}s, Last={last_t:.2f}s (Change: {diff_t:+.2f}s, {pct:+.1f}%)")
        
    print("\n2. Position Drift (First vs. Last Trial):")
    for j in JOINT_NAMES:
        first_h = home_runs[0]['settled_vals'][j]
        last_h = home_runs[num_trials - 1]['settled_vals'][j]
        drift_h = last_h - first_h
        
        first_t = target_runs[0]['settled_vals'][j]
        last_t = target_runs[num_trials - 1]['settled_vals'][j]
        drift_t = last_t - first_t
        
        print(f"  Joint {j.upper()}: Home Drift={drift_h:+.3f}°, Target Drift={drift_t:+.3f}°")
        
    # Diagnosis heuristics
    print("\n========================================")
    print(" Diagnosis & Recommendations            ")
    print("========================================")
    
    # Check for slowdown
    slowdown_detected = False
    for j in JOINT_NAMES:
        first_t = target_runs[0]['settling_times'][j]
        last_t = target_runs[num_trials - 1]['settling_times'][j]
        if last_t - first_t > 0.4:
            print(f"[!] Joint {j.upper()} showed significant slowdown (+{last_t - first_t:.2f}s).")
            slowdown_detected = True
            
    if slowdown_detected:
        print("    -> Diagnosis: Slowdown is typically caused by:")
        print("       - Motor heating (increasing coil resistance, reducing torque and speed).")
        print("       - Battery voltage sag under continuous load (lowering voltage limits max speed).")
        print("       - Mechanical friction increasing as joints heat up.")
        
    # Check for drift
    drift_detected = False
    for j in JOINT_NAMES:
        first_h = home_runs[0]['settled_vals'][j]
        last_h = home_runs[num_trials - 1]['settled_vals'][j]
        if abs(last_h - first_h) > 0.2:
            print(f"[!] Joint {j.upper()} showed significant drift ({last_h - first_h:+.3f}°).")
            drift_detected = True
            
    if drift_detected:
        print("    -> Diagnosis: Drift is typically caused by:")
        print("       - Mechanical slip (belts slipping, couplings sliding on shafts).")
        print("       - Magnetic sensor slipping (the magnet attached to the joint shaft rotating slightly relative to the shaft).")
        print("       - Thermal expansion or change in encoder calibration due to temperature changes.")
    else:
        print("[+] No significant joint drift detected! Mechanical couplings and sensors are secure.")

if __name__ == '__main__':
    main()
