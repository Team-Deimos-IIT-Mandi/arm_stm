#!/usr/bin/env python3
"""
fit_and_tune.py — Fit plant model from step response, output ADRC params.

Reads the CSV from step_response_logger.py (has both Pitch and Roll),
fits a 1st-order model per joint, prints b0/wo/wc for RobotConfig.h.

Usage:
    python fit_and_tune.py step_response_wrist.csv
"""

import csv
import sys
import numpy as np

try:
    from scipy.optimize import curve_fit
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False

try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    HAS_PLOT = True
except ImportError:
    HAS_PLOT = False


def load_csv(filepath):
    """Load CSV from step_response_logger.py."""
    rows = []
    with open(filepath, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append({k: float(v) for k, v in row.items()})
    return rows


def extract_first_step(rows, pwm_key, raw_key):
    """
    Extract the first step-on region for one joint.
    Returns: t (relative), y (sensor - baseline), u (pwm amplitude)
    """
    # Find first nonzero PWM
    start_idx = None
    for i, r in enumerate(rows):
        if r[pwm_key] != 0:
            start_idx = i
            break
    if start_idx is None:
        return None, None, None

    # Baseline = mean of samples before step
    pre = [r[raw_key] for r in rows[max(0, start_idx-10):start_idx]]
    baseline = np.mean(pre) if len(pre) > 0 else rows[0][raw_key]

    # Find step-off
    end_idx = len(rows)
    for i in range(start_idx + 1, len(rows)):
        if rows[i][pwm_key] == 0:
            end_idx = i
            break

    u = rows[start_idx][pwm_key]
    t0 = rows[start_idx]['time']
    t = np.array([rows[i]['time'] - t0 for i in range(start_idx, end_idx)])
    y = np.array([rows[i][raw_key] - baseline for i in range(start_idx, end_idx)])

    return t, y, u


def first_order(t, Ku, tau):
    """y(t) = Ku * (1 - exp(-t/tau))"""
    return Ku * (1.0 - np.exp(-t / tau))


def fit_joint(t, y, u, name):
    """Fit 1st-order model to one joint's step response."""
    if t is None or len(t) < 4:
        print(f"  [{name}] Not enough data points")
        return None

    y_final = np.mean(y[-3:]) if len(y) >= 3 else y[-1]
    K = y_final / u if u != 0 else 1.0

    if HAS_SCIPY:
        try:
            p0 = [y_final, 0.1]
            lo = [min(0, y_final * 3), 1e-4]
            hi = [max(0, y_final * 3), 5.0]
            popt, _ = curve_fit(first_order, t, y, p0=p0,
                                bounds=(lo, hi), maxfev=5000)
            Ku_fit, tau_fit = popt
            K_fit = Ku_fit / u

            y_pred = first_order(t, Ku_fit, tau_fit)
            ss_res = np.sum((y - y_pred)**2)
            ss_tot = np.sum((y - np.mean(y))**2)
            r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0

            return {'K': K_fit, 'tau': tau_fit, 'r2': r2, 'u': u,
                    'y_final': y_final, 't': t, 'y': y, 'name': name}
        except Exception as e:
            print(f"  [{name}] curve_fit failed: {e}")

    # Fallback: interpolate to 63.2%
    target = 0.632 * y_final
    tau = 0.05  # default
    for i in range(1, len(y)):
        crossed = (y_final > 0 and y[i] >= target) or (y_final < 0 and y[i] <= target)
        if crossed:
            if y[i] != y[i-1]:
                frac = (target - y[i-1]) / (y[i] - y[i-1])
                tau = t[i-1] + frac * (t[i] - t[i-1])
            else:
                tau = t[i]
            break

    tau = max(tau, 0.005)
    return {'K': K, 'tau': tau, 'r2': 0.0, 'u': u,
            'y_final': y_final, 't': t, 'y': y, 'name': name}


def compute_adrc(K, tau, dt=0.02):
    """Plant model → ADRC params."""
    b0 = abs(K / tau) if tau > 0 else 1.0
    wc = 1.0 / (2.0 * tau) if tau > 0 else 5.0
    wo = 3.0 * wc
    nyquist = np.pi / dt
    if wo > 0.4 * nyquist:
        wo = 0.4 * nyquist
        wc = wo / 3.0
    return b0, wo, wc


def main():
    if len(sys.argv) < 2:
        print("Usage: python fit_and_tune.py <step_response_wrist.csv>")
        sys.exit(1)

    filepath = sys.argv[1]
    print(f"Loading: {filepath}")
    rows = load_csv(filepath)
    print(f"  {len(rows)} samples")

    joints = [
        ('Pitch', 'pwm_pitch', 'raw_pitch'),
        ('Roll',  'pwm_roll',  'raw_roll'),
    ]

    results = {}
    for name, pwm_key, raw_key in joints:
        t, y, u = extract_first_step(rows, pwm_key, raw_key)
        if u is None or u == 0:
            print(f"  [{name}] No step found (PWM always 0), skipping")
            continue
        fit = fit_joint(t, y, u, name)
        if fit is not None:
            results[name] = fit

    if not results:
        print("No fits succeeded.")
        sys.exit(1)

    # Print results
    for name, r in results.items():
        b0, wo, wc = compute_adrc(r['K'], r['tau'])
        print(f"\n{'='*55}")
        print(f"  {name}: G(s) = {r['K']:.4f} / ({r['tau']:.4f}s + 1)")
        print(f"{'='*55}")
        print(f"  PWM input:   {r['u']:.0f}")
        print(f"  Δ output:    {r['y_final']:.1f} raw steps")
        print(f"  K:           {r['K']:.4f} steps/PWM")
        print(f"  τ:           {r['tau']:.4f}s")
        if r['r2'] > 0:
            print(f"  Fit R²:      {r['r2']:.4f}")
        print(f"  → b0={b0:.1f}  wo={wo:.1f}  wc={wc:.1f}")

    # Print copy-paste block
    pitch_r = results.get('Pitch')
    roll_r = results.get('Roll')

    pb0, pwo, pwc = compute_adrc(pitch_r['K'], pitch_r['tau']) if pitch_r else (50, 30, 15)
    rb0, rwo, rwc = compute_adrc(roll_r['K'], roll_r['tau']) if roll_r else (50, 30, 15)

    print(f"\n{'='*55}")
    print(f"  Copy-paste for RobotConfig.h:")
    print(f"{'='*55}")
    print(f"constexpr float ADRC_b0[6] = {{0.0f, 0.0f, 0.0f,  {pb0:.1f}f,  {rb0:.1f}f, 0.0f}};")
    print(f"constexpr float ADRC_wo[6] = {{0.0f, 0.0f, 0.0f,  {pwo:.1f}f,  {rwo:.1f}f, 0.0f}};")
    print(f"constexpr float ADRC_wc[6] = {{0.0f, 0.0f, 0.0f,  {pwc:.1f}f,  {rwc:.1f}f, 0.0f}};")

    # Plot
    if HAS_PLOT and results:
        n = len(results)
        fig, axes = plt.subplots(n, 1, figsize=(10, 4*n))
        if n == 1:
            axes = [axes]
        fig.suptitle("Plant Model Fits — ADRC Pre-Tuning", fontsize=14, fontweight='bold')

        for ax, (name, r) in zip(axes, results.items()):
            ax.plot(r['t'], r['y'], 'b.-', markersize=3, label=f'{name} measured')
            if r['tau'] > 0:
                t_m = np.linspace(0, r['t'][-1], 300)
                y_m = r['K'] * r['u'] * (1.0 - np.exp(-t_m / r['tau']))
                ax.plot(t_m, y_m, 'r-', lw=2,
                        label=f'Fit: K={r["K"]:.3f}, τ={r["tau"]:.4f}s')
            ax.axhline(y=r['y_final'], color='gray', ls='--', alpha=0.5)
            ax.set_xlabel('Time (s)')
            ax.set_ylabel('Δ Raw encoder')
            ax.set_title(f'{name} Step Response')
            ax.legend()
            ax.grid(True, alpha=0.3)

        plt.tight_layout()
        out = filepath.replace('.csv', '_fit.png')
        plt.savefig(out, dpi=150)
        print(f"\n  Plot: {out}")

    print("\n[DONE]")


if __name__ == '__main__':
    main()
