#!/usr/bin/env python3
"""
adrc_comparison.py — Quantitative PID vs ADRC Comparison Pipeline

Computes standard control metrics from telemetry CSV logs and produces
side-by-side comparison plots and statistical summaries.

Usage:
    python adrc_comparison.py <pid_log.csv> <adrc_log.csv>
    python adrc_comparison.py <single_log.csv>   # single-controller analysis

Input CSV format (from teach_repeatability_test.py):
    Timestamp, Cmd_M1, Fb_M1, Err_M1, ..., Cmd_Roll, Fb_Roll, Err_Roll, ...

Metrics computed per test run:
    - IAE  (Integral of Absolute Error)
    - ISE  (Integral of Squared Error)
    - Overshoot %
    - Rise time (10% → 90%)
    - Settling time (within ±0.5° band)
    - Actuator effort (Σ|Δu|/s — chattering detector)
    - Cross-axis leakage (peak/RMS deviation on held axis)
    - Degradation slope (linear regression of metric vs trial number)
"""

import csv
import sys
import os
import numpy as np

try:
    import matplotlib
    matplotlib.use('Agg')  # Non-interactive backend
    import matplotlib.pyplot as plt
    from matplotlib.gridspec import GridSpec
    HAS_PLOT = True
except ImportError:
    HAS_PLOT = False
    print("[WARN] matplotlib not found — text output only.")

JOINT_NAMES = ['m1', 'm2', 'm3', 'pitch', 'roll', 'z']
WRIST_JOINTS = ['pitch', 'roll']  # Joints under ADRC evaluation


def get_header_name(prefix, j):
    """Match the CSV header naming convention from teach_repeatability_test.py"""
    if j in ['m1', 'm2', 'm3']:
        return f"{prefix}_{j.upper()}"
    else:
        return f"{prefix}_{j.capitalize()}"


def load_data(filepath):
    """Load telemetry CSV file."""
    data = []
    with open(filepath, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            parsed = {'t': float(row['Timestamp'])}
            for j in JOINT_NAMES:
                parsed[f'cmd_{j}'] = float(row[get_header_name('Cmd', j)])
                parsed[f'fb_{j}'] = float(row[get_header_name('Fb', j)])
                parsed[f'err_{j}'] = float(row[get_header_name('Err', j)])
            data.append(parsed)
    return data


def detect_step_transitions(data, joint='pitch', threshold=0.5):
    """
    Detect step command transitions in the data.
    Returns a list of (start_idx, end_idx, cmd_before, cmd_after) tuples.
    """
    transitions = []
    cmd_key = f'cmd_{joint}'

    prev_cmd = data[0][cmd_key]
    transition_start = None

    for i in range(1, len(data)):
        cmd = data[i][cmd_key]
        if abs(cmd - prev_cmd) > threshold and transition_start is None:
            transition_start = i
        elif transition_start is not None and abs(cmd - data[transition_start][cmd_key]) < 0.01:
            # Command has settled to new value, mark the transition
            cmd_after = cmd
            cmd_before = data[transition_start - 1][cmd_key] if transition_start > 0 else 0.0
            transitions.append((transition_start, i, cmd_before, cmd_after))
            transition_start = None
        prev_cmd = cmd

    return transitions


def extract_step_runs(data, joint='pitch', settle_window=5.0, min_block_len=20):
    """
    Extract individual step-response runs from the telemetry data.
    Each run starts at a command change and ends after the settling window.
    """
    blocks = []
    cmd_key = f'cmd_{joint}'
    fb_key = f'fb_{joint}'

    # Detect target blocks (periods with constant command)
    current_block = [data[0]]
    prev_cmd = data[0][cmd_key]

    for row in data[1:]:
        cmd = row[cmd_key]
        if abs(cmd - prev_cmd) > 0.05:
            if len(current_block) >= min_block_len:
                blocks.append(current_block)
            current_block = [row]
        else:
            current_block.append(row)
        prev_cmd = cmd

    if len(current_block) >= min_block_len:
        blocks.append(current_block)

    return blocks


def compute_metrics(block, joint='pitch', settling_band=0.5):
    """
    Compute all control metrics for a single step-response block.

    Returns dict with: iae, ise, overshoot_pct, rise_time, settling_time,
                        actuator_effort, ss_error
    """
    cmd_key = f'cmd_{joint}'
    fb_key = f'fb_{joint}'
    err_key = f'err_{joint}'

    times = np.array([row['t'] for row in block])
    cmd = np.array([row[cmd_key] for row in block])
    fb = np.array([row[fb_key] for row in block])
    err = np.array([row[err_key] for row in block])

    dt = np.diff(times)
    if len(dt) == 0:
        return None

    target = cmd[0]  # Assume constant command within block
    step_size = abs(target - fb[0]) if len(fb) > 0 else 1.0

    # IAE — Integral of Absolute Error
    iae = np.sum(np.abs(err[1:]) * dt)

    # ISE — Integral of Squared Error
    ise = np.sum(err[1:]**2 * dt)

    # Steady-state error (average of last 10 samples)
    ss_error = np.mean(np.abs(err[-10:])) if len(err) >= 10 else np.abs(err[-1])

    # Final value (mean of last 10 samples)
    final_val = np.mean(fb[-10:]) if len(fb) >= 10 else fb[-1]

    # Overshoot %
    if step_size > 0.1:
        if target > fb[0]:  # Rising step
            peak = np.max(fb)
            overshoot_pct = max(0.0, (peak - target) / step_size * 100.0)
        else:  # Falling step
            trough = np.min(fb)
            overshoot_pct = max(0.0, (target - trough) / step_size * 100.0)
    else:
        overshoot_pct = 0.0

    # Rise time (10% to 90% of step)
    rise_time = None
    if step_size > 0.1:
        start_val = fb[0]
        target_10 = start_val + 0.1 * (target - start_val)
        target_90 = start_val + 0.9 * (target - start_val)

        if target > start_val:
            idx_10 = np.where(fb >= target_10)[0]
            idx_90 = np.where(fb >= target_90)[0]
        else:
            idx_10 = np.where(fb <= target_10)[0]
            idx_90 = np.where(fb <= target_90)[0]

        if len(idx_10) > 0 and len(idx_90) > 0:
            rise_time = times[idx_90[0]] - times[idx_10[0]]

    # Settling time (last time error exceeds settling band)
    settled_idx = len(block) - 1
    for k in range(len(block) - 1, -1, -1):
        if abs(fb[k] - final_val) > settling_band:
            settled_idx = min(k + 1, len(block) - 1)
            break
    settling_time = times[settled_idx] - times[0]

    # Actuator effort: Σ|Δu|/s — approximated from Σ|Δ(error)|/s since we
    # don't have direct control output in the standard telemetry.
    # When debug telemetry is available, this should use actual controller output.
    delta_err = np.abs(np.diff(err))
    total_time = times[-1] - times[0]
    actuator_effort = np.sum(delta_err) / total_time if total_time > 0 else 0.0

    return {
        'iae': iae,
        'ise': ise,
        'overshoot_pct': overshoot_pct,
        'rise_time': rise_time,
        'settling_time': settling_time,
        'ss_error': ss_error,
        'actuator_effort': actuator_effort,
        'target': target,
        'final_val': final_val,
        'step_size': step_size,
    }


def compute_cross_coupling(block, command_joint='roll', held_joint='pitch'):
    """
    Compute cross-axis leakage: deviation on the held joint when the
    command joint steps.
    """
    fb_key = f'fb_{held_joint}'
    fb_held = np.array([row[fb_key] for row in block])

    # Baseline: mean of first 5 samples
    baseline = np.mean(fb_held[:5]) if len(fb_held) >= 5 else fb_held[0]

    deviation = fb_held - baseline
    peak_deviation = np.max(np.abs(deviation))
    rms_deviation = np.sqrt(np.mean(deviation**2))

    return {
        'peak_deviation': peak_deviation,
        'rms_deviation': rms_deviation,
    }


def compute_degradation_slope(metric_values):
    """
    Linear regression of metric vs trial number.
    Returns slope, intercept, r_squared.
    """
    if len(metric_values) < 3:
        return 0.0, 0.0, 0.0

    x = np.arange(len(metric_values))
    y = np.array(metric_values)

    # Remove NaN/None
    mask = np.isfinite(y)
    if np.sum(mask) < 3:
        return 0.0, 0.0, 0.0

    x, y = x[mask], y[mask]
    coeffs = np.polyfit(x, y, 1)
    slope = coeffs[0]
    intercept = coeffs[1]

    y_pred = np.polyval(coeffs, x)
    ss_res = np.sum((y - y_pred)**2)
    ss_tot = np.sum((y - np.mean(y))**2)
    r_squared = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0

    return slope, intercept, r_squared


def analyze_controller(data, label='PID'):
    """Run full analysis on one controller's telemetry data."""
    results = {}
    for joint in WRIST_JOINTS:
        blocks = extract_step_runs(data, joint=joint)
        if not blocks:
            print(f"  [{label}] No step runs detected for {joint}")
            continue

        metrics_list = []
        for block in blocks:
            m = compute_metrics(block, joint=joint)
            if m is not None:
                metrics_list.append(m)

        if not metrics_list:
            continue

        results[joint] = {
            'blocks': blocks,
            'metrics': metrics_list,
            'label': label,
        }

        # Compute degradation slopes
        for metric_name in ['iae', 'ise', 'settling_time', 'overshoot_pct', 'actuator_effort', 'ss_error']:
            vals = [m[metric_name] for m in metrics_list if m[metric_name] is not None]
            slope, _, r2 = compute_degradation_slope(vals)
            results[joint][f'{metric_name}_slope'] = slope
            results[joint][f'{metric_name}_r2'] = r2

    return results


def print_comparison(results_a, results_b=None):
    """Print tabular comparison of metrics."""
    label_a = 'PID' if results_b else 'Controller'
    label_b = 'ADRC' if results_b else None

    for joint in WRIST_JOINTS:
        if joint not in results_a:
            continue

        metrics_a = results_a[joint]['metrics']
        print(f"\n{'='*70}")
        print(f"  Joint: {joint.upper()}    ({len(metrics_a)} runs)")
        print(f"{'='*70}")

        # Summary table
        metric_names = ['iae', 'ise', 'overshoot_pct', 'rise_time', 'settling_time', 'ss_error', 'actuator_effort']
        display_names = ['IAE', 'ISE', 'Overshoot %', 'Rise Time (s)', 'Settling Time (s)', 'SS Error (°)', 'Actuator Effort']

        if results_b and joint in results_b:
            metrics_b = results_b[joint]['metrics']
            print(f"\n  {'Metric':<22} {'PID (mean±std)':<22} {'ADRC (mean±std)':<22} {'Δ%':<10}")
            print(f"  {'-'*76}")

            for mn, dn in zip(metric_names, display_names):
                vals_a = [m[mn] for m in metrics_a if m[mn] is not None]
                vals_b = [m[mn] for m in metrics_b if m[mn] is not None]

                if vals_a and vals_b:
                    mean_a, std_a = np.mean(vals_a), np.std(vals_a)
                    mean_b, std_b = np.mean(vals_b), np.std(vals_b)
                    delta_pct = ((mean_b - mean_a) / mean_a * 100) if mean_a != 0 else 0.0
                    print(f"  {dn:<22} {mean_a:>8.3f}±{std_a:<8.3f}  {mean_b:>8.3f}±{std_b:<8.3f}  {delta_pct:>+7.1f}%")
                elif vals_a:
                    mean_a, std_a = np.mean(vals_a), np.std(vals_a)
                    print(f"  {dn:<22} {mean_a:>8.3f}±{std_a:<8.3f}  {'N/A':<22}")
        else:
            print(f"\n  {'Metric':<22} {'Mean±Std':<22} {'Min':<10} {'Max':<10}")
            print(f"  {'-'*64}")

            for mn, dn in zip(metric_names, display_names):
                vals = [m[mn] for m in metrics_a if m[mn] is not None]
                if vals:
                    print(f"  {dn:<22} {np.mean(vals):>8.3f}±{np.std(vals):<8.3f}  {np.min(vals):<10.3f} {np.max(vals):<10.3f}")

        # Degradation slopes
        print(f"\n  Degradation Slopes (metric/trial):")
        for mn, dn in zip(['settling_time', 'overshoot_pct', 'ss_error'], ['Settling Time', 'Overshoot', 'SS Error']):
            slope_a = results_a[joint].get(f'{mn}_slope', 0)
            r2_a = results_a[joint].get(f'{mn}_r2', 0)
            line = f"  {dn:<20} PID: slope={slope_a:+.4f} (R²={r2_a:.2f})"
            if results_b and joint in results_b:
                slope_b = results_b[joint].get(f'{mn}_slope', 0)
                r2_b = results_b[joint].get(f'{mn}_r2', 0)
                line += f"  ADRC: slope={slope_b:+.4f} (R²={r2_b:.2f})"
            print(line)


def make_decision(results_pid, results_adrc):
    """Apply pre-set decision criteria and print verdict."""
    print(f"\n{'='*70}")
    print(f"  DECISION VERDICT")
    print(f"{'='*70}")

    adopt = False
    reasons = []

    for joint in WRIST_JOINTS:
        if joint not in results_pid or joint not in results_adrc:
            continue

        m_pid = results_pid[joint]['metrics']
        m_adrc = results_adrc[joint]['metrics']

        # Cross-coupling improvement
        pid_ss_errors = [m['ss_error'] for m in m_pid if m['ss_error'] is not None]
        adrc_ss_errors = [m['ss_error'] for m in m_adrc if m['ss_error'] is not None]

        # Actuator effort regression check (must not increase >20%)
        pid_effort = [m['actuator_effort'] for m in m_pid if m['actuator_effort'] is not None]
        adrc_effort = [m['actuator_effort'] for m in m_adrc if m['actuator_effort'] is not None]

        if pid_effort and adrc_effort:
            effort_delta_pct = (np.mean(adrc_effort) - np.mean(pid_effort)) / np.mean(pid_effort) * 100
            if effort_delta_pct > 20:
                reasons.append(f"  [FAIL] {joint.upper()}: Actuator effort increased by {effort_delta_pct:+.1f}% (threshold: +20%)")
            else:
                reasons.append(f"  [PASS] {joint.upper()}: Actuator effort delta {effort_delta_pct:+.1f}% (within ±20% tolerance)")

        # Degradation slope improvement
        pid_slope = results_pid[joint].get('settling_time_slope', 0)
        adrc_slope = results_adrc[joint].get('settling_time_slope', 0)
        if abs(adrc_slope) < abs(pid_slope) * 0.8:  # 20% improvement
            adopt = True
            reasons.append(f"  [WIN]  {joint.upper()}: ADRC degradation slope ({adrc_slope:+.4f}) better than PID ({pid_slope:+.4f})")

        # Settling time improvement
        pid_settle = np.mean([m['settling_time'] for m in m_pid if m['settling_time'] is not None])
        adrc_settle = np.mean([m['settling_time'] for m in m_adrc if m['settling_time'] is not None])
        settle_delta = (adrc_settle - pid_settle) / pid_settle * 100 if pid_settle > 0 else 0
        if settle_delta < -10:
            adopt = True
            reasons.append(f"  [WIN]  {joint.upper()}: ADRC settling time {settle_delta:+.1f}% faster")
        elif settle_delta > 10:
            reasons.append(f"  [LOSS] {joint.upper()}: ADRC settling time {settle_delta:+.1f}% slower")

    for r in reasons:
        print(r)

    print()
    if adopt:
        print("  ➤ RECOMMENDATION: Adopt ADRC for qualifying joints.")
    else:
        print("  ➤ RECOMMENDATION: Keep PID — ADRC did not demonstrate meaningful improvement.")
    print("    (See per-joint breakdown above for details)")


def plot_comparison(results_a, results_b=None, output_path='adrc_comparison.png'):
    """Generate comparison plots."""
    if not HAS_PLOT:
        return

    n_joints = len([j for j in WRIST_JOINTS if j in results_a])
    if n_joints == 0:
        return

    fig = plt.figure(figsize=(16, 12))
    fig.suptitle("PID vs ADRC Controller Comparison", fontsize=16, fontweight='bold')

    gs = GridSpec(3, 2, figure=fig, hspace=0.35, wspace=0.3)

    metric_pairs = [
        ('iae', 'IAE (Integral Absolute Error)'),
        ('settling_time', 'Settling Time (s)'),
        ('overshoot_pct', 'Overshoot (%)'),
        ('actuator_effort', 'Actuator Effort (Σ|Δu|/s)'),
        ('ss_error', 'Steady-State Error (°)'),
        ('rise_time', 'Rise Time 10→90% (s)'),
    ]

    for plot_idx, (metric_key, metric_title) in enumerate(metric_pairs):
        row, col = divmod(plot_idx, 2)
        ax = fig.add_subplot(gs[row, col])

        for joint in WRIST_JOINTS:
            if joint not in results_a:
                continue

            metrics_a = results_a[joint]['metrics']
            vals_a = [m[metric_key] for m in metrics_a if m[metric_key] is not None]
            trials_a = range(1, len(vals_a) + 1)

            if vals_a:
                ax.plot(trials_a, vals_a, 'o-', label=f'{results_a[joint]["label"]} {joint.upper()}',
                        markersize=4, alpha=0.8)

            if results_b and joint in results_b:
                metrics_b = results_b[joint]['metrics']
                vals_b = [m[metric_key] for m in metrics_b if m[metric_key] is not None]
                trials_b = range(1, len(vals_b) + 1)
                if vals_b:
                    ax.plot(trials_b, vals_b, 's--', label=f'{results_b[joint]["label"]} {joint.upper()}',
                            markersize=4, alpha=0.8)

        ax.set_title(metric_title, fontsize=11, fontweight='bold')
        ax.set_xlabel("Trial #")
        ax.set_ylabel(metric_title.split('(')[0].strip())
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)

    plt.savefig(output_path, dpi=200, bbox_inches='tight')
    print(f"\n  Comparison plot saved to: {output_path}")


def main():
    if len(sys.argv) < 2:
        print("Usage:")
        print("  python adrc_comparison.py <pid_log.csv> <adrc_log.csv>   # compare two")
        print("  python adrc_comparison.py <log.csv>                       # analyze one")
        sys.exit(1)

    file_a = sys.argv[1]
    file_b = sys.argv[2] if len(sys.argv) > 2 else None

    print(f"Loading: {file_a}")
    data_a = load_data(file_a)
    label_a = 'PID'

    results_a = analyze_controller(data_a, label=label_a)
    results_b = None

    if file_b:
        print(f"Loading: {file_b}")
        data_b = load_data(file_b)
        label_b = 'ADRC'
        results_b = analyze_controller(data_b, label=label_b)

    # Print results
    print_comparison(results_a, results_b)

    if results_b:
        make_decision(results_a, results_b)

    # Plot
    if HAS_PLOT:
        out_name = 'adrc_comparison.png'
        plot_comparison(results_a, results_b, output_path=out_name)

    print("\n[DONE]")


if __name__ == '__main__':
    main()
