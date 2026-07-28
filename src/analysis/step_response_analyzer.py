"""
step_response_analyzer.py
=========================
Batch analyzer untuk ZN step input experiment di SITL.
Baca ROS2 bag (mcap), extract step response, hitung damping ratio,
period, dan auto-identify Ku/Tu untuk Ziegler-Nichols closed-loop.

USAGE:
------
  # Batch mode — semua trial di parent folder:
  python3 step_response_analyzer.py ~/eksperimen/zn_sim_a1/

  # Single trial:
  python3 step_response_analyzer.py ~/eksperimen/zn_sim_a1/trial_01_stage1_Kp_0.50_*/

OUTPUT (batch mode):
--------------------
  <trial>/response_plot.png           per trial: step response + annotations
  <experiment>/summary.csv            tabel metrik semua trial
  <experiment>/multi_stage_overlay.png    overlay step response
  <experiment>/damping_vs_kp.png      ζ vs Kp + overshoot vs Kp
  <experiment>/analysis_report.txt    ringkasan teks + Ku/Tu + Tyreus-Luyben

DEPENDENCIES:
-------------
  ROS2 Jazzy (sourced):  rclpy, rosbag2_py, px4_msgs
  Python packages:       numpy, scipy, matplotlib, pandas
"""

import argparse
import re
import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
import pandas as pd
from scipy.signal import find_peaks

from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


# =============================================================================
# KONFIGURASI
# =============================================================================

POSITION_TOPIC = '/fmu/out/vehicle_local_position_v1'
SETPOINT_TOPIC = '/fmu/in/trajectory_setpoint'

POSITION_MSG_TYPE = 'px4_msgs/msg/VehicleLocalPosition'
SETPOINT_MSG_TYPE = 'px4_msgs/msg/TrajectorySetpoint'

# Step detection threshold
STEP_DETECT_THRESHOLD_M = 4.0   # delta x_setpoint untuk detect step
TARGET_X = 5.0                  # step amplitude (m)

# Peak detection
PEAK_PROMINENCE_M = 0.02        # min prominence (2cm) untuk peak/trough
PEAK_DISTANCE_S = 0.4           # min jarak antar peak (s)

# Settling time band
SETTLING_BAND = 0.02            # ±2% dari target


# =============================================================================
# HELPERS
# =============================================================================

def parse_trial_folder(folder_path):
    """Extract metadata dari nama folder.

    Expected pattern: trial_<NN>_stage<N>_Kp_<value>_<YYYYMMDD>_<HHMMSS>
    """
    name = Path(folder_path).name
    pattern = r'trial_(\d+)_stage(\d+)_Kp_([\d.]+)_(\d+_\d+)'
    m = re.search(pattern, name)
    if not m:
        return None
    return {
        'trial_id': int(m.group(1)),
        'stage': int(m.group(2)),
        'Kp': float(m.group(3)),
        'timestamp': m.group(4),
        'folder': str(folder_path),
        'name': name,
    }


def read_bag(bag_dir):
    """Read mcap bag, return dict berisi time series."""
    storage_opts = StorageOptions(uri=str(bag_dir), storage_id='mcap')
    converter_opts = ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')

    reader = SequentialReader()
    reader.open(storage_opts, converter_opts)

    t_pos, x_pos, y_pos, vx_arr = [], [], [], []
    t_sp, x_sp = [], []

    PosMsgType = get_message(POSITION_MSG_TYPE)
    SpMsgType = get_message(SETPOINT_MSG_TYPE)

    while reader.has_next():
        topic, data, ts = reader.read_next()
        ts_s = ts / 1e9

        if topic == POSITION_TOPIC:
            msg = deserialize_message(data, PosMsgType)
            t_pos.append(ts_s)
            x_pos.append(msg.x)
            y_pos.append(msg.y)
            vx_arr.append(msg.vx)
        elif topic == SETPOINT_TOPIC:
            msg = deserialize_message(data, SpMsgType)
            t_sp.append(ts_s)
            x_sp.append(msg.position[0])

    if not t_pos:
        return None

    t0 = t_pos[0]
    return {
        't_pos': np.array(t_pos) - t0,
        'x_pos': np.array(x_pos),
        'y_pos': np.array(y_pos),
        'vx': np.array(vx_arr),
        't_sp': np.array(t_sp) - t0,
        'x_sp': np.array(x_sp),
    }


def detect_step_trigger(t_sp, x_sp):
    """Detect waktu step trigger dari setpoint jumping."""
    if len(x_sp) < 2:
        return None
    delta = np.diff(x_sp)
    step_idx = np.where(delta > STEP_DETECT_THRESHOLD_M)[0]
    if len(step_idx) == 0:
        return None
    return t_sp[step_idx[0] + 1]


def compute_metrics(t_pos, x_pos, vx, step_time, origin_x):
    """Hitung metrik step response."""
    mask = t_pos >= step_time
    t = t_pos[mask] - step_time
    x = x_pos[mask] - origin_x

    if len(t) < 10:
        return None

    # Sample rate untuk min_distance peak detection
    dt = np.median(np.diff(t)) if len(t) > 1 else 0.02
    min_dist_samples = max(int(PEAK_DISTANCE_S / dt), 5)

    # Peaks: positions above target
    peaks_idx, _ = find_peaks(x, prominence=PEAK_PROMINENCE_M,
                              distance=min_dist_samples)
    troughs_idx, _ = find_peaks(-x, prominence=PEAK_PROMINENCE_M,
                                distance=min_dist_samples)

    # Filter: hanya peaks di atas target, troughs di bawah target
    valid_peaks = [i for i in peaks_idx if x[i] > TARGET_X]
    valid_troughs = [i for i in troughs_idx if 0 < x[i] < TARGET_X]

    peaks_t = t[valid_peaks] if valid_peaks else np.array([])
    peaks_x = x[valid_peaks] if valid_peaks else np.array([])
    troughs_t = t[valid_troughs] if valid_troughs else np.array([])
    troughs_x = x[valid_troughs] if valid_troughs else np.array([])

    # Rise time (10% to 90% of target)
    rise_time = None
    p10, p90 = TARGET_X * 0.10, TARGET_X * 0.90
    if np.any(x > p10) and np.any(x > p90):
        i10 = np.argmax(x > p10)
        i90 = np.argmax(x > p90)
        if i90 > i10:
            rise_time = t[i90] - t[i10]

    # Peak overshoot
    if len(peaks_x) > 0:
        max_x_val = peaks_x[0]
        peak_time = peaks_t[0]
    else:
        max_x_val = np.max(x)
        peak_time = t[np.argmax(x)]
    max_overshoot_m = max_x_val - TARGET_X
    max_overshoot_pct = (max_overshoot_m / TARGET_X) * 100

    # Settling time (2% band)
    band = TARGET_X * SETTLING_BAND
    out_of_band_idx = np.where(np.abs(x - TARGET_X) > band)[0]
    settling_time = t[out_of_band_idx[-1] + 1] if len(out_of_band_idx) > 0 and \
                    out_of_band_idx[-1] + 1 < len(t) else None

    # Damping ratio via logarithmic decrement
    damping_ratio = None
    decay_ratio = None
    if len(peaks_x) >= 2:
        os1 = peaks_x[0] - TARGET_X
        os2 = peaks_x[1] - TARGET_X
        if os1 > 0 and os2 > 0:
            decay_ratio = os2 / os1
            if os2 < os1:
                # Decaying
                delta = np.log(os1 / os2)
                damping_ratio = delta / np.sqrt(4 * np.pi**2 + delta**2)
            else:
                # Growing — extrapolate negative damping
                delta = np.log(os1 / os2)
                damping_ratio = delta / np.sqrt(4 * np.pi**2 + delta**2)

    # Period (peak-to-peak)
    period_damped = (peaks_t[1] - peaks_t[0]) if len(peaks_t) >= 2 else None

    # Steady-state error
    n_ss = max(int(len(x) * 0.15), 5)
    ss_mean = np.mean(x[-n_ss:])
    ss_error = abs(ss_mean - TARGET_X)

    return {
        'rise_time': rise_time,
        'peak_time': peak_time,
        'max_x': max_x_val,
        'max_overshoot_m': max_overshoot_m,
        'max_overshoot_pct': max_overshoot_pct,
        'settling_time': settling_time,
        'damping_ratio': damping_ratio,
        'decay_ratio': decay_ratio,
        'period_damped': period_damped,
        'ss_error': ss_error,
        'peaks_t': peaks_t, 'peaks_x': peaks_x,
        'troughs_t': troughs_t, 'troughs_x': troughs_x,
        't_step': t, 'x_step': x,
    }


# =============================================================================
# PLOTTING
# =============================================================================

def plot_single_trial(metadata, metrics, output_path):
    fig, ax = plt.subplots(figsize=(13, 6.5))
    t, x = metrics['t_step'], metrics['x_step']

    ax.plot(t, x, 'b-', linewidth=1.5, label='x_rel (response)')
    ax.axhline(y=TARGET_X, color='r', linestyle='--', linewidth=1.2,
               label=f'Target ({TARGET_X} m)')
    ax.fill_between(t, TARGET_X*0.98, TARGET_X*1.02, alpha=0.12,
                    color='green', label='±2% band')

    if len(metrics['peaks_t']) > 0:
        ax.plot(metrics['peaks_t'], metrics['peaks_x'], 'r^',
                markersize=10, label='Peaks', markeredgecolor='darkred')
    if len(metrics['troughs_t']) > 0:
        ax.plot(metrics['troughs_t'], metrics['troughs_x'], 'bv',
                markersize=10, label='Troughs', markeredgecolor='darkblue')

    # Metrics text box
    lines = [f"Kp = {metadata['Kp']}"]
    lines.append(f"OS = {metrics['max_overshoot_pct']:.1f}%")
    if metrics['damping_ratio'] is not None:
        lines.append(f"ζ = {metrics['damping_ratio']:.3f}")
    if metrics['decay_ratio'] is not None:
        lines.append(f"decay = {metrics['decay_ratio']:.3f}")
    if metrics['period_damped'] is not None:
        lines.append(f"T = {metrics['period_damped']:.2f}s")
    if metrics['settling_time'] is not None:
        lines.append(f"Settling = {metrics['settling_time']:.1f}s")

    ax.text(0.97, 0.97, '\n'.join(lines), transform=ax.transAxes,
            verticalalignment='top', horizontalalignment='right',
            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.85),
            fontsize=10, family='monospace')

    ax.set_xlabel('Time since step trigger (s)')
    ax.set_ylabel('Position X relatif origin (m)')
    ax.set_title(f'Step Response — Trial {metadata["trial_id"]}, '
                 f'Stage {metadata["stage"]}, MPC_XY_P = {metadata["Kp"]}')
    ax.legend(loc='lower right', fontsize=9)
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()


def plot_multi_stage_overlay(all_results, output_path):
    """Overlay step response semua trial."""
    fig, ax = plt.subplots(figsize=(13, 7))
    sorted_results = sorted(all_results, key=lambda r: r['metadata']['Kp'])
    cmap = plt.cm.viridis
    n = len(sorted_results)

    for i, r in enumerate(sorted_results):
        color = cmap(i / max(n - 1, 1))
        kp = r['metadata']['Kp']
        m = r['metrics']
        label = f'Kp={kp}'
        if m['damping_ratio'] is not None:
            label += f' (ζ={m["damping_ratio"]:.2f})'
        ax.plot(m['t_step'], m['x_step'], color=color, linewidth=1.3,
                label=label, alpha=0.85)

    ax.axhline(y=TARGET_X, color='r', linestyle='--', linewidth=1,
               label='Target', alpha=0.7)
    ax.set_xlabel('Time since step trigger (s)')
    ax.set_ylabel('Position X relatif origin (m)')
    ax.set_title('Multi-Stage Step Response Comparison (ZN Sweep)')
    ax.legend(loc='lower right', fontsize=9)
    ax.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()


def plot_damping_vs_kp(summary_df, output_path):
    """Plot ζ vs Kp dan overshoot vs Kp untuk identify Ku."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 6))

    df_d = summary_df.dropna(subset=['damping_ratio']).sort_values('Kp')
    if not df_d.empty:
        ax1.plot(df_d['Kp'], df_d['damping_ratio'], 'bo-',
                 linewidth=2, markersize=10)
    ax1.axhline(y=0, color='r', linestyle='--', label='ζ=0 → Kp=Ku')
    ax1.set_xlabel('MPC_XY_P (Kp)')
    ax1.set_ylabel('Damping ratio ζ')
    ax1.set_title('Damping Ratio vs Kp')
    ax1.grid(True, alpha=0.3)
    ax1.legend()

    df_o = summary_df.dropna(subset=['max_overshoot_pct']).sort_values('Kp')
    if not df_o.empty:
        ax2.plot(df_o['Kp'], df_o['max_overshoot_pct'], 'go-',
                 linewidth=2, markersize=10)
    ax2.set_xlabel('MPC_XY_P (Kp)')
    ax2.set_ylabel('Max overshoot (%)')
    ax2.set_title('Overshoot vs Kp')
    ax2.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()


# =============================================================================
# KU/TU IDENTIFICATION
# =============================================================================

def identify_ku_tu(summary_df):
    """Identifikasi Ku, Tu lewat interpolasi linear di damping zero-crossing."""
    df = summary_df.dropna(subset=['damping_ratio']).sort_values('Kp').reset_index(drop=True)
    if len(df) < 2:
        return None, None, "Tidak cukup data (min 2 trial)"

    # Cari crossing dari ζ > 0 ke ζ ≤ 0
    for i in range(len(df) - 1):
        z1, z2 = df.loc[i, 'damping_ratio'], df.loc[i+1, 'damping_ratio']
        if z1 > 0 and z2 <= 0:
            kp1, kp2 = df.loc[i, 'Kp'], df.loc[i+1, 'Kp']
            tu1, tu2 = df.loc[i, 'period_damped'], df.loc[i+1, 'period_damped']
            ku = kp1 + (kp2 - kp1) * z1 / (z1 - z2)
            if pd.notna(tu1) and pd.notna(tu2):
                tu = tu1 + (tu2 - tu1) * (ku - kp1) / (kp2 - kp1)
            else:
                tu = tu1 if pd.notna(tu1) else tu2
            return ku, tu, f"Interpolasi linear Kp=[{kp1}, {kp2}]"
    
    # Belum reach Ku
    min_z = df['damping_ratio'].min()
    return None, None, f"Belum ada damping ≤ 0 (min ζ={min_z:.3f} di Kp={df.loc[df['damping_ratio'].idxmin(), 'Kp']})"


def generate_report(summary_df, ku, tu, ku_status, output_path):
    """Generate text report."""
    with open(output_path, 'w') as f:
        f.write("=" * 75 + "\n")
        f.write("ZN STEP INPUT IDENTIFICATION — ANALYSIS REPORT\n")
        f.write("=" * 75 + "\n\n")

        f.write("SUMMARY TABLE:\n")
        f.write("-" * 75 + "\n")

        display_cols = ['stage', 'Kp', 'max_overshoot_pct', 'damping_ratio',
                        'decay_ratio', 'period_damped', 'settling_time', 'ss_error']
        df_display = summary_df[display_cols].copy()
        df_display.columns = ['Stage', 'Kp', 'OS%', 'ζ', 'Decay', 'T(s)', 'Settling(s)', 'SS_err(m)']
        for col in df_display.columns:
            if col in ['Kp', 'OS%', 'ζ', 'Decay', 'T(s)', 'Settling(s)', 'SS_err(m)']:
                df_display[col] = df_display[col].apply(
                    lambda v: f"{v:.3f}" if pd.notna(v) else "N/A")
        f.write(df_display.to_string(index=False) + "\n\n")

        f.write("=" * 75 + "\n")
        f.write("ZIEGLER-NICHOLS PARAMETER IDENTIFICATION\n")
        f.write("=" * 75 + "\n")
        f.write(f"Status: {ku_status}\n\n")

        if ku is not None and tu is not None:
            f.write(f"  Ku (ultimate gain)        = {ku:.3f}\n")
            f.write(f"  Tu (ultimate period)      = {tu:.3f} s\n\n")
            f.write("RECOMMENDED TUNING:\n")
            f.write(f"  Classical ZN  : Kp = 0.6*Ku = {0.6*ku:.3f}\n")
            f.write(f"  Tyreus-Luyben : Kp = Ku/3.2 = {ku/3.2:.3f}  ← RECOMMENDED for F450\n\n")
            f.write("  Note: PX4 MPC_XY_P hanya proportional, no integral/derivative.\n")
            f.write("        Kp Tyreus-Luyben langsung apply ke MPC_XY_P.\n")
        else:
            f.write("  Ku/Tu BELUM TERIDENTIFIKASI.\n")
            f.write("  Saran: tambahkan stage Kp lebih tinggi untuk mencapai sustained osc.\n")
        f.write("\n")


# =============================================================================
# MAIN
# =============================================================================

def process_trial(folder, verbose=True):
    """Process satu trial folder. Return dict atau None."""
    metadata = parse_trial_folder(folder)
    if metadata is None:
        if verbose:
            print(f"  SKIP: folder name tidak sesuai pattern")
        return None

    try:
        data = read_bag(folder)
    except Exception as e:
        if verbose:
            print(f"  ERROR reading bag: {e}")
        return None

    if data is None:
        if verbose:
            print(f"  ERROR: no position data")
        return None

    step_t = detect_step_trigger(data['t_sp'], data['x_sp'])
    if step_t is None:
        if verbose:
            print(f"  ERROR: step trigger tidak terdeteksi")
        return None

    # Origin estimate
    mask_pre = data['t_pos'] < step_t
    if np.sum(mask_pre) >= 50:
        origin_x = np.mean(data['x_pos'][mask_pre][-50:])
    elif np.sum(mask_pre) > 0:
        origin_x = np.mean(data['x_pos'][mask_pre])
    else:
        origin_x = 0.0

    metrics = compute_metrics(data['t_pos'], data['x_pos'], data['vx'],
                              step_t, origin_x)
    if metrics is None:
        if verbose:
            print(f"  ERROR: compute_metrics failed")
        return None

    # Plot
    plot_path = Path(folder) / 'response_plot.png'
    plot_single_trial(metadata, metrics, plot_path)

    if verbose:
        os = f"{metrics['max_overshoot_pct']:.2f}%"
        z = f"{metrics['damping_ratio']:.3f}" if metrics['damping_ratio'] is not None else "N/A"
        T = f"{metrics['period_damped']:.2f}s" if metrics['period_damped'] is not None else "N/A"
        print(f"  Kp={metadata['Kp']:5.2f}  OS={os:>7}  ζ={z:>6}  T={T:>7}  → {plot_path.name}")

    return {'metadata': metadata, 'metrics': metrics, 'origin_x': origin_x}


def main():
    parser = argparse.ArgumentParser(description='Analyze ZN step input experiments from ROS2 bag')
    parser.add_argument('path', help='Trial folder atau experiment parent folder')
    parser.add_argument('--single', action='store_true', help='Force single trial mode')
    args = parser.parse_args()

    base = Path(args.path).expanduser().resolve()
    if not base.exists():
        print(f"ERROR: {base} tidak ditemukan")
        sys.exit(1)

    # Detect mode: single trial vs batch
    is_single = args.single or (parse_trial_folder(base) is not None and
                                 any(base.glob('*.mcap')))

    if is_single:
        print(f"=== Single trial mode: {base.name} ===")
        result = process_trial(base, verbose=True)
        if result is None:
            sys.exit(1)
        print(f"\nDone. Plot: {base / 'response_plot.png'}")
        return

    # Batch mode
    trial_folders = sorted([d for d in base.iterdir()
                            if d.is_dir() and parse_trial_folder(d) is not None])
    if not trial_folders:
        print(f"ERROR: Tidak ada trial folder valid di {base}")
        print(f"Expected pattern: trial_NN_stageN_Kp_X.XX_YYYYMMDD_HHMMSS/")
        sys.exit(1)

    print(f"=== Batch mode: {len(trial_folders)} trial(s) di {base.name}/ ===\n")
    results = []
    for folder in trial_folders:
        print(f"[{folder.name}]")
        r = process_trial(folder, verbose=True)
        if r is not None:
            results.append(r)

    if not results:
        print("\nERROR: Tidak ada trial berhasil di-process")
        sys.exit(1)

    # Build summary
    rows = []
    for r in results:
        md, m = r['metadata'], r['metrics']
        rows.append({
            'trial_id': md['trial_id'],
            'stage': md['stage'],
            'Kp': md['Kp'],
            'rise_time': m['rise_time'],
            'peak_time': m['peak_time'],
            'max_overshoot_pct': m['max_overshoot_pct'],
            'settling_time': m['settling_time'],
            'damping_ratio': m['damping_ratio'],
            'decay_ratio': m['decay_ratio'],
            'period_damped': m['period_damped'],
            'ss_error': m['ss_error'],
        })
    summary_df = pd.DataFrame(rows).sort_values('Kp').reset_index(drop=True)

    # Save outputs
    csv_path = base / 'summary.csv'
    summary_df.to_csv(csv_path, index=False, float_format='%.4f')

    overlay_path = base / 'multi_stage_overlay.png'
    plot_multi_stage_overlay(results, overlay_path)

    damping_path = base / 'damping_vs_kp.png'
    plot_damping_vs_kp(summary_df, damping_path)

    ku, tu, status = identify_ku_tu(summary_df)

    report_path = base / 'analysis_report.txt'
    generate_report(summary_df, ku, tu, status, report_path)

    # Console summary
    print("\n" + "=" * 75)
    print("BATCH ANALYSIS COMPLETE")
    print("=" * 75)
    print(f"  Summary CSV       : {csv_path}")
    print(f"  Overlay plot      : {overlay_path}")
    print(f"  Damping vs Kp     : {damping_path}")
    print(f"  Analysis report   : {report_path}")
    print()

    if ku is not None and tu is not None:
        print(f"  >>> Ku = {ku:.3f}, Tu = {tu:.3f}s")
        print(f"  >>> Tyreus-Luyben Kp = Ku/3.2 = {ku/3.2:.3f}")
    else:
        print(f"  Ku/Tu: {status}")
    print("=" * 75)


if __name__ == '__main__':
    main()
