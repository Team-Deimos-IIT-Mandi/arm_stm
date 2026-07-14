#!/usr/bin/env python3
"""
fit_plant_model.py — Offline Plant Model Fitting for ADRC Pre-Tuning

Fits a 1st-order transfer function G(s) = K/(τs+1) to open-loop step
response data, then computes recommended ADRC parameters (b0, wo, wc).

Usage:
    python fit_plant_model.py [path_to_step_response.csv]

Input CSV format (from test_roll_no_gui.py or similar):
    Time (s), PWM Input, Sensor Output

Output:
    - Plant parameters: K (static gain), τ (time constant)
    - ADRC starting parameters: b0, wo, wc
    - Matplotlib plot of fit quality
"""

import csv
import sys
import numpy as np

try:
    import matplotlib.pyplot as plt
    HAS_PLOT = True
except ImportError:
    HAS_PLOT = False
    print("[WARN] matplotlib not found — skipping plot output.")


def load_step_response(filepath):
    """Load step response CSV with columns: Time (s), PWM Input, Sensor Output"""
    time_s = []
    pwm = []
    sensor = []
    with open(filepath, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            time_s.append(float(row['Time (s)']))
            pwm.append(float(row['PWM Input']))
            sensor.append(float(row['Sensor Output']))
    return np.array(time_s), np.array(pwm), np.array(sensor)


def find_step_region(time_s, pwm, sensor):
    """Extract the step-on region (PWM goes from 0 to nonzero)."""
    # Find first nonzero PWM
    step_indices = np.where(pwm > 0)[0]
    if len(step_indices) == 0:
        raise ValueError("No step input found in data (PWM is always 0).")

    step_start_idx = step_indices[0]
    step_start_time = time_s[step_start_idx]

    # Find where PWM goes back to 0 (step off)
    step_off_indices = np.where((pwm == 0) & (np.arange(len(pwm)) > step_start_idx))[0]
    if len(step_off_indices) > 0:
        step_end_idx = step_off_indices[0]
    else:
        step_end_idx = len(pwm)

    # Get the step amplitude
    step_amplitude = pwm[step_start_idx]

    return step_start_idx, step_end_idx, step_start_time, step_amplitude


def fit_first_order(time_s, pwm, sensor):
    """
    Fit a first-order model y(t) = K * u * (1 - exp(-(t-t0)/τ)) to the
    step response during the step-on region.

    Returns: K (static gain per unit input), τ (time constant in seconds)
    """
    step_start_idx, step_end_idx, t0, u_step = find_step_region(time_s, pwm, sensor)

    # Baseline (sensor value before step)
    baseline = np.mean(sensor[max(0, step_start_idx-5):step_start_idx]) if step_start_idx > 0 else 0.0

    # Get the response during step-on
    t_step = time_s[step_start_idx:step_end_idx] - t0
    y_step = sensor[step_start_idx:step_end_idx] - baseline

    # Steady-state value at end of step (or peak if step is short)
    # Use the value just before step-off, or max if still rising
    y_final = y_step[-1] if len(y_step) > 0 else 0.0

    # Static gain K = y_final / u_step
    K = y_final / u_step if u_step != 0 else 0.0

    # Time constant τ: time to reach 63.2% of final value
    target_63 = 0.632 * y_final
    tau_idx = np.where(y_step >= target_63)[0]
    if len(tau_idx) > 0:
        tau = t_step[tau_idx[0]]
    else:
        # Fallback: rough estimate from rise time
        target_10 = 0.1 * y_final
        target_90 = 0.9 * y_final
        idx_10 = np.where(y_step >= target_10)[0]
        idx_90 = np.where(y_step >= target_90)[0]
        if len(idx_10) > 0 and len(idx_90) > 0:
            t_rise = t_step[idx_90[0]] - t_step[idx_10[0]]
            tau = t_rise / 2.2  # For first-order: t_rise(10-90%) ≈ 2.2τ
        else:
            tau = 0.1  # Fallback default

    return K, tau, t0, baseline, u_step, t_step, y_step, y_final


def compute_adrc_params(K, tau, dt=0.02):
    """
    Compute recommended ADRC parameters from plant model.

    For a 2nd-order ADRC formulation on a 1st-order plant:
      b0 = K / τ   (input gain, in output-units per control-unit per second)

    Controller bandwidth wc:
      Should be ≤ 1/τ (don't ask controller to be faster than plant)
      Start conservative at 1/(2τ)

    Observer bandwidth wo:
      Should be 3-5× wc for good disturbance tracking
      Must stay below Nyquist (π/dt ≈ 157 rad/s at 50Hz)

    All values are in rad/s.
    """
    # Plant input gain
    # For 2nd-order ADRC: if plant is ÿ = b0*u + f(disturbance)
    # and true plant is 1st order: ẏ = (K/τ)*u - (1/τ)*y
    # then b0 ≈ K/τ (approximate, will be refined by ESO)
    b0 = K / tau if tau > 0 else 1.0

    # Controller bandwidth (conservative start)
    wc = 1.0 / (2.0 * tau) if tau > 0 else 5.0

    # Observer bandwidth (3× controller for good tracking)
    wo = 3.0 * wc

    # Safety: check against Nyquist
    nyquist = np.pi / dt
    if wo > 0.5 * nyquist:
        print(f"[WARN] wo={wo:.1f} is close to Nyquist ({nyquist:.1f}). Clamping to {0.4*nyquist:.1f}")
        wo = 0.4 * nyquist
        wc = wo / 3.0

    return b0, wo, wc


def main():
    # Default to the existing step response file
    if len(sys.argv) > 1:
        filepath = sys.argv[1]
    else:
        filepath = 'step_response_actuator_4.csv'

    print(f"Loading step response from: {filepath}")
    try:
        time_s, pwm, sensor = load_step_response(filepath)
    except FileNotFoundError:
        print(f"Error: '{filepath}' not found.")
        print("Usage: python fit_plant_model.py [path_to_csv]")
        sys.exit(1)

    print(f"  Loaded {len(time_s)} samples, time range: {time_s[0]:.3f}–{time_s[-1]:.3f}s")

    # Fit model
    K, tau, t0, baseline, u_step, t_step, y_step, y_final = fit_first_order(time_s, pwm, sensor)

    print(f"\n{'='*50}")
    print(f"  PLANT MODEL FIT (1st-order: K/(τs+1))")
    print(f"{'='*50}")
    print(f"  Step input:     PWM = {u_step:.0f}")
    print(f"  Baseline:       {baseline:.1f}")
    print(f"  Final value:    {y_final:.1f}")
    print(f"  Static gain K:  {K:.4f}  (output-steps per PWM-unit)")
    print(f"  Time constant τ: {tau:.4f}s")
    print(f"  Rise time (est): {2.2*tau:.4f}s")

    # Compute ADRC parameters
    b0, wo, wc = compute_adrc_params(K, tau)

    print(f"\n{'='*50}")
    print(f"  RECOMMENDED ADRC STARTING PARAMETERS")
    print(f"{'='*50}")
    print(f"  b0 (plant gain):          {b0:.1f}")
    print(f"  wo (observer bandwidth):  {wo:.1f} rad/s")
    print(f"  wc (controller bandwidth): {wc:.1f} rad/s")
    print(f"  wo/wc ratio:              {wo/wc:.1f}×")

    print(f"\n  Copy-paste for RobotConfig.h:")
    print(f"  constexpr float ADRC_b0[6] = {{0.0f, 0.0f, 0.0f,  {b0:.1f}f,  {b0:.1f}f, 0.0f}};")
    print(f"  constexpr float ADRC_wo[6] = {{0.0f, 0.0f, 0.0f,  {wo:.1f}f,  {wo:.1f}f, 0.0f}};")
    print(f"  constexpr float ADRC_wc[6] = {{0.0f, 0.0f, 0.0f,  {wc:.1f}f,  {wc:.1f}f, 0.0f}};")

    # Generate model curve for visual validation
    if HAS_PLOT:
        t_model = np.linspace(0, t_step[-1], 500)
        y_model = K * u_step * (1.0 - np.exp(-t_model / tau))

        fig, axes = plt.subplots(2, 1, figsize=(10, 8))
        fig.suptitle("Plant Model Fit for ADRC Pre-Tuning", fontsize=14, fontweight='bold')

        # Plot 1: Step response + model fit
        ax1 = axes[0]
        ax1.plot(t_step, y_step, 'b.-', label='Measured response', markersize=4)
        ax1.plot(t_model, y_model, 'r-', linewidth=2, label=f'1st-order fit: K={K:.3f}, τ={tau:.3f}s')
        ax1.axhline(y=y_final, color='gray', linestyle='--', alpha=0.5, label=f'Steady state = {y_final:.0f}')
        ax1.axhline(y=0.632 * y_final, color='green', linestyle=':', alpha=0.5, label=f'63.2% = {0.632*y_final:.0f}')
        ax1.axvline(x=tau, color='green', linestyle=':', alpha=0.5, label=f'τ = {tau:.3f}s')
        ax1.set_xlabel("Time since step (s)")
        ax1.set_ylabel("Sensor Output (steps)")
        ax1.set_title("Step Response vs. 1st-Order Model Fit")
        ax1.legend(fontsize=9)
        ax1.grid(True, alpha=0.3)

        # Plot 2: Residual
        ax2 = axes[1]
        # Interpolate model to match data timestamps
        y_model_at_data = K * u_step * (1.0 - np.exp(-t_step / tau))
        residual = y_step - y_model_at_data
        ax2.stem(t_step, residual, linefmt='b-', markerfmt='bo', basefmt='k-')
        ax2.axhline(y=0, color='k', linewidth=0.5)
        ax2.set_xlabel("Time since step (s)")
        ax2.set_ylabel("Residual (measured − model)")
        ax2.set_title("Model Fit Residual")
        ax2.grid(True, alpha=0.3)

        plt.tight_layout()
        outpath = 'plant_model_fit.png'
        plt.savefig(outpath, dpi=150)
        print(f"\n  Plot saved to: {outpath}")

    print("\n[DONE] Use these values as starting point. Fine-tune on hardware.")


if __name__ == '__main__':
    main()
