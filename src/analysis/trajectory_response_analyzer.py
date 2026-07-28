"""
trajectory_response_analyzer.py
================================
Analyzer untuk Phase B-Sim trajectory tracking experiments.
Baca ROS2 bag (mcap), hitung RMSE tracking per axis, generate plots
2D trajectory overlay + error time series.

USAGE:
------
  # Single trial:
  python3 trajectory_response_analyzer.py <trial_folder> --single

  # Batch (semua trial di parent folder):
  python3 trajectory_response_analyzer.py ~/eksperimen/zn_sim_b1/

OUTPUT (single trial):
  <trial>/trajectory_xy.png      2D top-down overlay (actual vs setpoint)
  <trial>/error_timeseries.png   error per axis over time

OUTPUT (batch):
  <experiment>/summary.csv               tabel metrik semua trial
  <experiment>/rmse_comparison.png       bar chart RMSE per gain × trajectory
  <experiment>/xy_overlay_<traj>.png     overlay trajectory per traj (multi-gain)
  <experiment>/analysis_report.txt       text summary

FOLDER NAMING:
  Expected: <trajectory>_Kp_<value>_run<R>_<timestamp>/
  Example : square_Kp_0.95_run1_20260622_093000/

DEPENDENCIES: ROS2 Jazzy + numpy, scipy, matplotlib, pandas
"""

import argparse
import re
import sys
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
import pandas as pd
from scipy.interpolate import interp1d

from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


# === KONFIG ===
POSITION_TOPIC = '/fmu/out/vehicle_local_position_v1'
SETPOINT_TOPIC = '/fmu/in/trajectory_setpoint'
POSITION_MSG = 'px4_msgs/msg/VehicleLocalPosition'
SETPOINT_MSG = 'px4_msgs/msg/TrajectorySetpoint'

# Trajectory phase detection (cari window saat drone aktif tracking, exclude hover/land)
MIN_MOVEMENT_THRESHOLD = 0.5   # meter dari origin untuk masuk "trajectory phase"


# === HELPERS ===

def parse_trial_folder(folder_path):
    """Extract metadata dari nama folder.
    Pattern: <trajectory>_Kp_<value>_run<R>_<timestamp>
    """
    name = Path(folder_path).name
    pattern = r'(square|circle|lemniscate|eight)_Kp_([\d.]+)_run(\d+)_(\d+_\d+)'
    m = re.search(pattern, name, re.IGNORECASE)
    if not m:
        return None
    traj = m.group(1).lower()
    if traj == 'eight':
        traj = 'lemniscate'
    return {
        'trajectory': traj,
        'Kp': float(m.group(2)),
        'run': int(m.group(3)),
        'timestamp': m.group(4),
        'folder': str(folder_path),
        'name': name,
    }


def read_bag(bag_dir):
    """Read mcap bag, extract position + setpoint time series."""
    storage_opts = StorageOptions(uri=str(bag_dir), storage_id='mcap')
    converter_opts = ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')

    reader = SequentialReader()
    reader.open(storage_opts, converter_opts)

    PosMsg = get_message(POSITION_MSG)
    SpMsg = get_message(SETPOINT_MSG)

    t_pos, x_pos, y_pos, z_pos = [], [], [], []
    vx_arr, vy_arr, vz_arr = [], [], []
    t_sp, x_sp, y_sp, z_sp = [], [], [], []

    while reader.has_next():
        topic, data, ts = reader.read_next()
        ts_s = ts / 1e9
        if topic == POSITION_TOPIC:
            msg = deserialize_message(data, PosMsg)
            t_pos.append(ts_s)
            x_pos.append(msg.x); y_pos.append(msg.y); z_pos.append(msg.z)
            vx_arr.append(msg.vx); vy_arr.append(msg.vy); vz_arr.append(msg.vz)
        elif topic == SETPOINT_TOPIC:
            msg = deserialize_message(data, SpMsg)
            t_sp.append(ts_s)
            x_sp.append(msg.position[0])
            y_sp.append(msg.position[1])
            z_sp.append(msg.position[2])

    if not t_pos:
        return None

    t0 = t_pos[0]
    return {
        't_pos': np.array(t_pos) - t0,
        'x_pos': np.array(x_pos), 'y_pos': np.array(y_pos), 'z_pos': np.array(z_pos),
        'vx': np.array(vx_arr), 'vy': np.array(vy_arr), 'vz': np.array(vz_arr),
        't_sp': np.array(t_sp) - t0,
        'x_sp': np.array(x_sp), 'y_sp': np.array(y_sp), 'z_sp': np.array(z_sp),
    }


def detect_trajectory_window(data):
    """Detect window saat drone aktif tracking trajectory (exclude hover/takeoff/land).

    Strategi:
        Window mulai saat |setpoint - origin| > threshold pertama kali,
        dan berakhir saat setpoint kembali ke origin selama >2 detik.

    Returns: (t_start, t_end) atau (None, None) kalau tidak terdeteksi
    """
    x_sp = data['x_sp']
    y_sp = data['y_sp']
    t_sp = data['t_sp']

    if len(x_sp) < 10:
        return None, None

    # Origin: ambil mean 10 sample pertama (asumsi hover di origin sebelum trajectory)
    x_origin = np.mean(x_sp[:10])
    y_origin = np.mean(y_sp[:10])

    # Distance dari origin
    dist = np.sqrt((x_sp - x_origin)**2 + (y_sp - y_origin)**2)

    # First crossing > threshold
    active = dist > MIN_MOVEMENT_THRESHOLD
    if not np.any(active):
        return None, None

    idx_start = np.argmax(active)
    t_start = t_sp[idx_start]

    # Last point of activity
    idx_end_arr = np.where(active)[0]
    idx_end = idx_end_arr[-1] if len(idx_end_arr) > 0 else len(t_sp) - 1
    t_end = t_sp[idx_end]

    return t_start, t_end


def compute_tracking_metrics(data, t_start, t_end):
    """Compute tracking RMSE metrics dengan setpoint interpolation."""
    # Window position data
    mask = (data['t_pos'] >= t_start) & (data['t_pos'] <= t_end)
    t = data['t_pos'][mask]
    x = data['x_pos'][mask]
    y = data['y_pos'][mask]
    z = data['z_pos'][mask]

    if len(t) < 10:
        return None

    # Interpolate setpoint ke timestamp position
    if len(data['t_sp']) < 2:
        return None
    f_x = interp1d(data['t_sp'], data['x_sp'], bounds_error=False, fill_value='extrapolate')
    f_y = interp1d(data['t_sp'], data['y_sp'], bounds_error=False, fill_value='extrapolate')
    f_z = interp1d(data['t_sp'], data['z_sp'], bounds_error=False, fill_value='extrapolate')
    x_sp = f_x(t); y_sp = f_y(t); z_sp = f_z(t)

    # Errors
    err_x = x - x_sp
    err_y = y - y_sp
    err_z = z - z_sp
    err_xy = np.sqrt(err_x**2 + err_y**2)
    err_3d = np.sqrt(err_x**2 + err_y**2 + err_z**2)

    return {
        't': t,
        'x': x, 'y': y, 'z': z,
        'x_sp': x_sp, 'y_sp': y_sp, 'z_sp': z_sp,
        'err_x': err_x, 'err_y': err_y, 'err_z': err_z,
        'err_xy': err_xy, 'err_3d': err_3d,
        'rmse_x': np.sqrt(np.mean(err_x**2)),
        'rmse_y': np.sqrt(np.mean(err_y**2)),
        'rmse_z': np.sqrt(np.mean(err_z**2)),
        'rmse_xy': np.sqrt(np.mean(err_xy**2)),
        'rmse_3d': np.sqrt(np.mean(err_3d**2)),
        'max_err_xy': np.max(err_xy),
        'max_err_3d': np.max(err_3d),
        'duration': t[-1] - t[0],
    }


# === PLOTTING ===

def plot_trajectory_xy(metadata, metrics, output_path):
    """2D top-down: actual vs setpoint."""
    fig, ax = plt.subplots(figsize=(10, 10))
    ax.plot(metrics['x_sp'], metrics['y_sp'], 'r--', linewidth=1.5,
            label='Setpoint (reference)', alpha=0.8)
    ax.plot(metrics['x'], metrics['y'], 'b-', linewidth=1.2,
            label='Actual', alpha=0.9)
    ax.plot(metrics['x'][0], metrics['y'][0], 'go', markersize=12, label='Start')
    ax.plot(metrics['x'][-1], metrics['y'][-1], 'r^', markersize=12, label='End')

    info = (f"Kp={metadata['Kp']}, Run {metadata['run']}\n"
            f"RMSE_XY: {metrics['rmse_xy']:.3f}m\n"
            f"Max err: {metrics['max_err_xy']:.3f}m\n"
            f"Duration: {metrics['duration']:.1f}s")
    ax.text(0.02, 0.98, info, transform=ax.transAxes, verticalalignment='top',
            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.85),
            fontsize=10, family='monospace')

    ax.set_xlabel('X (North) [m]')
    ax.set_ylabel('Y (East) [m]')
    ax.set_title(f'Trajectory XY — {metadata["trajectory"].title()} Kp={metadata["Kp"]}')
    ax.legend(loc='lower right')
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')
    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()


def plot_error_timeseries(metadata, metrics, output_path):
    """Error per axis over time."""
    fig, axes = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
    t_rel = metrics['t'] - metrics['t'][0]

    # Top: error per axis
    ax = axes[0]
    ax.plot(t_rel, metrics['err_x'], 'r-', linewidth=1.2, label='Error X', alpha=0.85)
    ax.plot(t_rel, metrics['err_y'], 'g-', linewidth=1.2, label='Error Y', alpha=0.85)
    ax.plot(t_rel, metrics['err_z'], 'b-', linewidth=1.2, label='Error Z', alpha=0.85)
    ax.axhline(y=0, color='k', linestyle=':', alpha=0.5)
    ax.set_ylabel('Error per axis (m)')
    ax.set_title(f'Tracking Error — {metadata["trajectory"].title()} Kp={metadata["Kp"]}')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)

    # Bottom: combined XY error magnitude
    ax = axes[1]
    ax.plot(t_rel, metrics['err_xy'], 'm-', linewidth=1.5, label='|Error_XY|')
    ax.axhline(y=metrics['rmse_xy'], color='r', linestyle='--', alpha=0.7,
               label=f'RMSE_XY = {metrics["rmse_xy"]:.3f}m')
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('|Error XY| (m)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()


def plot_rmse_comparison(summary_df, output_path):
    """Bar chart RMSE per gain × trajectory."""
    fig, ax = plt.subplots(figsize=(14, 6))
    pivot = summary_df.pivot_table(values='rmse_xy', index='trajectory',
                                    columns='Kp', aggfunc='mean')
    pivot.plot(kind='bar', ax=ax, width=0.7, edgecolor='black', linewidth=0.5)
    ax.set_xlabel('Trajectory')
    ax.set_ylabel('Mean RMSE_XY (m)')
    ax.set_title('Tracking RMSE Comparison — Phase B-Sim')
    ax.legend(title='MPC_XY_P', loc='upper left')
    ax.grid(True, alpha=0.3, axis='y')
    plt.xticks(rotation=0)
    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()


def plot_xy_overlay_per_trajectory(results, traj, output_path):
    """Overlay XY trajectory untuk satu trajectory type, multi-gain."""
    fig, ax = plt.subplots(figsize=(10, 10))
    cmap = plt.cm.viridis
    traj_results = [r for r in results if r['metadata']['trajectory'] == traj]
    if not traj_results:
        return False
    sorted_r = sorted(traj_results, key=lambda r: (r['metadata']['Kp'], r['metadata']['run']))
    unique_kps = sorted(set(r['metadata']['Kp'] for r in traj_results))
    n_kps = len(unique_kps)

    # Plot setpoint (dari trial pertama)
    first = sorted_r[0]
    ax.plot(first['metrics']['x_sp'], first['metrics']['y_sp'],
            'k--', linewidth=2, label='Setpoint (reference)', alpha=0.8, zorder=5)

    for r in sorted_r:
        kp = r['metadata']['Kp']
        run = r['metadata']['run']
        color = cmap(unique_kps.index(kp) / max(n_kps - 1, 1))
        rmse = r['metrics']['rmse_xy']
        ax.plot(r['metrics']['x'], r['metrics']['y'],
                color=color, linewidth=1.0, alpha=0.7,
                label=f'Kp={kp} run{run} (RMSE={rmse:.3f}m)')

    ax.set_xlabel('X (North) [m]')
    ax.set_ylabel('Y (East) [m]')
    ax.set_title(f'Trajectory Overlay — {traj.title()} (Multi-Gain Comparison)')
    ax.legend(loc='lower right', fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')
    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()
    return True


def generate_report(summary_df, output_path):
    with open(output_path, 'w') as f:
        f.write("=" * 75 + "\n")
        f.write("PHASE B-SIM TRAJECTORY TRACKING — ANALYSIS REPORT\n")
        f.write("=" * 75 + "\n\n")

        f.write("SUMMARY TABLE (per trial):\n")
        f.write("-" * 75 + "\n")
        cols = ['trajectory', 'Kp', 'run', 'rmse_x', 'rmse_y', 'rmse_z',
                'rmse_xy', 'max_err_xy', 'duration']
        df_disp = summary_df[cols].copy()
        for col in ['rmse_x', 'rmse_y', 'rmse_z', 'rmse_xy', 'max_err_xy', 'duration']:
            df_disp[col] = df_disp[col].apply(lambda v: f"{v:.3f}" if pd.notna(v) else "N/A")
        f.write(df_disp.to_string(index=False) + "\n\n")

        f.write("AGGREGATED MEAN ± STD (per gain × trajectory):\n")
        f.write("-" * 75 + "\n")
        agg = summary_df.groupby(['trajectory', 'Kp']).agg(
            rmse_xy_mean=('rmse_xy', 'mean'),
            rmse_xy_std=('rmse_xy', 'std'),
            max_err_mean=('max_err_xy', 'mean'),
            n_trials=('run', 'count')).round(4)
        f.write(agg.to_string() + "\n\n")

        f.write("=" * 75 + "\n")
        f.write("COMPARISON: GAIN PERFORMANCE\n")
        f.write("=" * 75 + "\n")
        for traj in summary_df['trajectory'].unique():
            sub = summary_df[summary_df['trajectory'] == traj]
            f.write(f"\n{traj.upper()}:\n")
            for kp in sorted(sub['Kp'].unique()):
                ssub = sub[sub['Kp'] == kp]
                mean_rmse = ssub['rmse_xy'].mean()
                std_rmse = ssub['rmse_xy'].std()
                f.write(f"  Kp={kp}: RMSE_XY = {mean_rmse:.4f} ± {std_rmse:.4f}m (n={len(ssub)})\n")


# === MAIN ===

def process_trial(folder, verbose=True):
    metadata = parse_trial_folder(folder)
    if metadata is None:
        if verbose: print(f"  SKIP: folder name tidak sesuai pattern")
        return None

    try:
        data = read_bag(folder)
    except Exception as e:
        if verbose: print(f"  ERROR reading bag: {e}")
        return None

    if data is None:
        if verbose: print(f"  ERROR: no position data")
        return None

    t_start, t_end = detect_trajectory_window(data)
    if t_start is None:
        if verbose: print(f"  ERROR: trajectory window tidak terdeteksi")
        return None

    metrics = compute_tracking_metrics(data, t_start, t_end)
    if metrics is None:
        if verbose: print(f"  ERROR: compute metrics gagal")
        return None

    # Plot
    folder = Path(folder)
    plot_trajectory_xy(metadata, metrics, folder / 'trajectory_xy.png')
    plot_error_timeseries(metadata, metrics, folder / 'error_timeseries.png')

    if verbose:
        print(f"  {metadata['trajectory']:>10} Kp={metadata['Kp']:.2f} run{metadata['run']} "
              f"RMSE_X={metrics['rmse_x']:.3f} Y={metrics['rmse_y']:.3f} "
              f"XY={metrics['rmse_xy']:.3f} max={metrics['max_err_xy']:.3f} "
              f"t={metrics['duration']:.1f}s")

    return {'metadata': metadata, 'metrics': metrics}


def main():
    parser = argparse.ArgumentParser(description='Trajectory tracking analyzer')
    parser.add_argument('path', help='Trial folder atau experiment parent folder')
    parser.add_argument('--single', action='store_true', help='Force single trial mode')
    args = parser.parse_args()

    base = Path(args.path).expanduser().resolve()
    if not base.exists():
        print(f"ERROR: {base} tidak ditemukan"); sys.exit(1)

    is_single = args.single or (parse_trial_folder(base) is not None and
                                 any(base.glob('*.mcap')))

    if is_single:
        print(f"=== Single trial: {base.name} ===")
        r = process_trial(base, verbose=True)
        if r is None: sys.exit(1)
        print(f"\nPlots: {base / 'trajectory_xy.png'}\n       {base / 'error_timeseries.png'}")
        return

    # Batch mode
    trial_folders = sorted([d for d in base.iterdir()
                            if d.is_dir() and parse_trial_folder(d) is not None])
    if not trial_folders:
        print(f"ERROR: Tidak ada trial folder valid di {base}")
        sys.exit(1)

    print(f"=== Batch mode: {len(trial_folders)} trial(s) ===\n")
    results = []
    for folder in trial_folders:
        print(f"[{folder.name}]")
        r = process_trial(folder, verbose=True)
        if r: results.append(r)

    if not results:
        print("\nERROR: Tidak ada trial berhasil"); sys.exit(1)

    rows = []
    for r in results:
        md, m = r['metadata'], r['metrics']
        rows.append({
            'trajectory': md['trajectory'], 'Kp': md['Kp'], 'run': md['run'],
            'rmse_x': m['rmse_x'], 'rmse_y': m['rmse_y'], 'rmse_z': m['rmse_z'],
            'rmse_xy': m['rmse_xy'], 'rmse_3d': m['rmse_3d'],
            'max_err_xy': m['max_err_xy'], 'duration': m['duration'],
        })
    summary_df = pd.DataFrame(rows).sort_values(['trajectory', 'Kp', 'run']).reset_index(drop=True)

    # Outputs
    csv_path = base / 'summary.csv'
    summary_df.to_csv(csv_path, index=False, float_format='%.4f')

    rmse_path = base / 'rmse_comparison.png'
    plot_rmse_comparison(summary_df, rmse_path)

    for traj in summary_df['trajectory'].unique():
        ovl_path = base / f'xy_overlay_{traj}.png'
        plot_xy_overlay_per_trajectory(results, traj, ovl_path)

    report_path = base / 'analysis_report.txt'
    generate_report(summary_df, report_path)

    print("\n" + "=" * 75)
    print("BATCH ANALYSIS COMPLETE")
    print("=" * 75)
    print(f"  Summary CSV       : {csv_path}")
    print(f"  RMSE comparison   : {rmse_path}")
    print(f"  Analysis report   : {report_path}")
    print("\nMEAN RMSE_XY per gain × trajectory:")
    pivot = summary_df.pivot_table(values='rmse_xy', index='trajectory',
                                    columns='Kp', aggfunc='mean').round(4)
    print(pivot.to_string())


if __name__ == '__main__':
    main()
