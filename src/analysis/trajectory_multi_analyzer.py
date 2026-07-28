"""
trajectory_multi_analyzer.py
============================
Analyzer untuk multi-drone (3-drone formation) trajectory experiments.
Baca ROS2 bag dengan 3 drone position streams, hitung per-drone tracking
RMSE + formation metrics (inter-drone distance, formation centroid tracking).

USAGE:
  # Single trial:
  python3 trajectory_multi_analyzer.py <trial_folder> --single

  # Batch:
  python3 trajectory_multi_analyzer.py ~/eksperimen/zn_sim_multi/

FOLDER NAMING:
  Pattern: <traj>_multi_Kp_<value>_run<R>_<timestamp>
  Example: circle_multi_Kp_1.25_run1_20260622_120000

OUTPUT (per trial):
  multi_drone_xy.png         2D top-down 3 drones + reference
  per_drone_error.png        tracking error per drone
  inter_drone_distance.png   inter-drone distance time series + formation deviation

OUTPUT (batch):
  summary.csv                tabel metrik per drone + formation
  formation_comparison.png   inter-drone metrics per Kp × trajectory
  rmse_per_drone.png         per-drone RMSE comparison
  analysis_report.txt        text summary

FORMATION TARGET (dari simple_swarm.py):
  Triangle V topology:
    - Master (px4_1) di leader position
    - Slave2 (px4_2) di body-frame (-3, +3) dari leader
    - Slave3 (px4_3) di body-frame (-3, -3) dari leader
  Target inter-drone distances:
    - Master-Slave2: sqrt(3^2 + 3^2) = 4.243 m
    - Master-Slave3: 4.243 m
    - Slave2-Slave3: 6.0 m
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
DRONES = ['px4_1', 'px4_2', 'px4_3']
DRONE_LABELS = {'px4_1': 'Master', 'px4_2': 'Slave 2', 'px4_3': 'Slave 3'}
DRONE_COLORS = {'px4_1': '#e74c3c', 'px4_2': '#3498db', 'px4_3': '#27ae60'}

# Target inter-drone distances (m) — from simple_swarm.py Triangle V formation
INTER_DRONE_TARGET = {
    ('px4_1', 'px4_2'): 4.243,
    ('px4_1', 'px4_3'): 4.243,
    ('px4_2', 'px4_3'): 6.0,
}

POSITION_MSG = 'px4_msgs/msg/VehicleLocalPosition'
SETPOINT_MSG = 'px4_msgs/msg/TrajectorySetpoint'

MIN_MOVEMENT_THRESHOLD = 1.0   # m, lebih besar untuk multi-drone (dimensi 25-50m)


# === HELPERS ===

def parse_trial_folder(folder_path):
    """Pattern: <traj>_multi_Kp_<value>_run<R>_<timestamp>"""
    name = Path(folder_path).name
    pattern = r'(square|circle|lemniscate|eight)_multi_Kp_([\d.]+)_run(\d+)_(\d+_\d+)'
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


def read_bag_multi(bag_dir):
    """Read mcap bag dengan 3 drone position streams + leader setpoint."""
    storage_opts = StorageOptions(uri=str(bag_dir), storage_id='mcap')
    converter_opts = ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr')

    reader = SequentialReader()
    reader.open(storage_opts, converter_opts)

    PosMsg = get_message(POSITION_MSG)
    SpMsg = get_message(SETPOINT_MSG)

    # Per drone storage
    data = {d: {'t': [], 'x': [], 'y': [], 'z': [], 'vx': [], 'vy': []} for d in DRONES}
    # Leader setpoint (px4_1 trajectory_setpoint)
    sp = {'t': [], 'x': [], 'y': [], 'z': []}

    while reader.has_next():
        topic, msg_data, ts = reader.read_next()
        ts_s = ts / 1e9

        for drone in DRONES:
            if topic == f'/{drone}/fmu/out/vehicle_local_position_v1':
                msg = deserialize_message(msg_data, PosMsg)
                data[drone]['t'].append(ts_s)
                data[drone]['x'].append(msg.x)
                data[drone]['y'].append(msg.y)
                data[drone]['z'].append(msg.z)
                data[drone]['vx'].append(msg.vx)
                data[drone]['vy'].append(msg.vy)
                break

        # Leader setpoint
        if topic == '/px4_1/fmu/in/trajectory_setpoint':
            msg = deserialize_message(msg_data, SpMsg)
            sp['t'].append(ts_s)
            sp['x'].append(msg.position[0])
            sp['y'].append(msg.position[1])
            sp['z'].append(msg.position[2])

    if not data['px4_1']['t']:
        return None

    # Normalize timestamps to first leader timestamp
    t0 = data['px4_1']['t'][0]

    result = {}
    for d in DRONES:
        if not data[d]['t']:
            result[d] = None
            continue
        result[d] = {
            't': np.array(data[d]['t']) - t0,
            'x': np.array(data[d]['x']),
            'y': np.array(data[d]['y']),
            'z': np.array(data[d]['z']),
            'vx': np.array(data[d]['vx']),
            'vy': np.array(data[d]['vy']),
        }
    if sp['t']:
        result['setpoint'] = {
            't': np.array(sp['t']) - t0,
            'x': np.array(sp['x']),
            'y': np.array(sp['y']),
            'z': np.array(sp['z']),
        }
    else:
        result['setpoint'] = None
    return result


def detect_trajectory_window(data):
    """Detect window aktif tracking via leader setpoint movement."""
    if data.get('setpoint') is None:
        return None, None
    sp = data['setpoint']
    if len(sp['x']) < 10:
        return None, None
    x0 = np.mean(sp['x'][:10])
    y0 = np.mean(sp['y'][:10])
    dist = np.sqrt((sp['x'] - x0)**2 + (sp['y'] - y0)**2)
    active = dist > MIN_MOVEMENT_THRESHOLD
    if not np.any(active):
        return None, None
    idx_start = np.argmax(active)
    idx_end_arr = np.where(active)[0]
    idx_end = idx_end_arr[-1] if len(idx_end_arr) > 0 else len(sp['t']) - 1
    return sp['t'][idx_start], sp['t'][idx_end]


def compute_per_drone_metrics(data, t_start, t_end):
    """Compute tracking RMSE per drone (vs leader setpoint + formation offset)."""
    if data.get('setpoint') is None:
        return None

    sp = data['setpoint']
    # Interpolate setpoint
    f_x = interp1d(sp['t'], sp['x'], bounds_error=False, fill_value='extrapolate')
    f_y = interp1d(sp['t'], sp['y'], bounds_error=False, fill_value='extrapolate')
    f_z = interp1d(sp['t'], sp['z'], bounds_error=False, fill_value='extrapolate')

    # Per drone: compute distance to expected position
    # px4_1 = leader, tracking setpoint langsung
    # px4_2, px4_3 = followers, tracking dengan body-frame offset
    # For simplicity, compute leader tracking only via setpoint;
    # followers' tracking error vs leader handled in formation metrics
    metrics = {}
    for d in DRONES:
        if data[d] is None:
            metrics[d] = None
            continue
        mask = (data[d]['t'] >= t_start) & (data[d]['t'] <= t_end)
        if np.sum(mask) < 5:
            metrics[d] = None
            continue
        t = data[d]['t'][mask]
        x = data[d]['x'][mask]
        y = data[d]['y'][mask]
        z = data[d]['z'][mask]

        if d == 'px4_1':
            # Leader: track setpoint
            sp_x = f_x(t); sp_y = f_y(t); sp_z = f_z(t)
            err_x = x - sp_x; err_y = y - sp_y; err_z = z - sp_z
        else:
            # Followers: track akan dihitung via formation metric saja
            err_x = np.zeros_like(x)
            err_y = np.zeros_like(y)
            err_z = np.zeros_like(z)

        err_xy = np.sqrt(err_x**2 + err_y**2)
        metrics[d] = {
            't': t, 'x': x, 'y': y, 'z': z,
            'err_x': err_x, 'err_y': err_y, 'err_z': err_z, 'err_xy': err_xy,
            'rmse_xy': np.sqrt(np.mean(err_xy**2)),
            'max_err_xy': np.max(err_xy),
            'duration': t[-1] - t[0],
        }

    return metrics


def compute_formation_metrics(data, t_start, t_end):
    """Compute inter-drone distance + formation deviation."""
    # Common time grid (leader as reference)
    if data['px4_1'] is None:
        return None
    mask = (data['px4_1']['t'] >= t_start) & (data['px4_1']['t'] <= t_end)
    if np.sum(mask) < 5:
        return None
    t_ref = data['px4_1']['t'][mask]

    # Interpolate slaves ke t_ref
    drone_pos = {}
    for d in DRONES:
        if data[d] is None or len(data[d]['t']) < 2:
            return None
        f_x = interp1d(data[d]['t'], data[d]['x'], bounds_error=False, fill_value='extrapolate')
        f_y = interp1d(data[d]['t'], data[d]['y'], bounds_error=False, fill_value='extrapolate')
        drone_pos[d] = {'x': f_x(t_ref), 'y': f_y(t_ref)}

    # Inter-drone distances
    inter_dist = {}
    formation_dev = {}
    pairs = [('px4_1', 'px4_2'), ('px4_1', 'px4_3'), ('px4_2', 'px4_3')]
    for d1, d2 in pairs:
        dx = drone_pos[d1]['x'] - drone_pos[d2]['x']
        dy = drone_pos[d1]['y'] - drone_pos[d2]['y']
        dist = np.sqrt(dx**2 + dy**2)
        target = INTER_DRONE_TARGET[(d1, d2)]
        deviation = dist - target
        inter_dist[(d1, d2)] = dist
        formation_dev[(d1, d2)] = deviation

    # Centroid tracking (avg of 3 drones)
    cx = np.mean([drone_pos[d]['x'] for d in DRONES], axis=0)
    cy = np.mean([drone_pos[d]['y'] for d in DRONES], axis=0)
    # Centroid target dari formasi: avg of (leader, leader+(-3,3), leader+(-3,-3)) = leader+(-2, 0)
    # Tracking centroid vs leader setpoint shifted by (-2, 0)
    if data.get('setpoint') is not None:
        sp = data['setpoint']
        f_sx = interp1d(sp['t'], sp['x'], bounds_error=False, fill_value='extrapolate')
        f_sy = interp1d(sp['t'], sp['y'], bounds_error=False, fill_value='extrapolate')
        sp_x_at_tref = f_sx(t_ref)
        sp_y_at_tref = f_sy(t_ref)
        target_cx = sp_x_at_tref - 2.0
        target_cy = sp_y_at_tref
        centroid_err = np.sqrt((cx - target_cx)**2 + (cy - target_cy)**2)
        rmse_centroid = np.sqrt(np.mean(centroid_err**2))
    else:
        rmse_centroid = None

    # Aggregate
    rmse_inter = {pair: np.sqrt(np.mean(formation_dev[pair]**2)) for pair in pairs}
    max_inter_dev = {pair: np.max(np.abs(formation_dev[pair])) for pair in pairs}

    return {
        't': t_ref,
        'drone_pos': drone_pos,
        'inter_dist': inter_dist,
        'formation_dev': formation_dev,
        'rmse_inter': rmse_inter,
        'max_inter_dev': max_inter_dev,
        'centroid_x': cx, 'centroid_y': cy,
        'rmse_centroid': rmse_centroid,
    }


# === PLOTTING ===

def plot_multi_drone_xy(metadata, data, t_start, t_end, output_path):
    fig, ax = plt.subplots(figsize=(11, 11))

    # Leader setpoint reference
    if data.get('setpoint') is not None:
        sp = data['setpoint']
        mask_sp = (sp['t'] >= t_start) & (sp['t'] <= t_end)
        ax.plot(sp['x'][mask_sp], sp['y'][mask_sp], 'k--', linewidth=2,
                label='Setpoint (leader ref)', alpha=0.7, zorder=5)

    # Per drone trajectory
    for d in DRONES:
        if data[d] is None:
            continue
        mask = (data[d]['t'] >= t_start) & (data[d]['t'] <= t_end)
        ax.plot(data[d]['x'][mask], data[d]['y'][mask],
                color=DRONE_COLORS[d], linewidth=1.5,
                label=f'{DRONE_LABELS[d]} ({d})', alpha=0.9)
        ax.plot(data[d]['x'][mask][0], data[d]['y'][mask][0],
                'o', color=DRONE_COLORS[d], markersize=10,
                markeredgecolor='black')

    ax.set_xlabel('X (North) [m]')
    ax.set_ylabel('Y (East) [m]')
    ax.set_title(f'Multi-Drone Trajectory — {metadata["trajectory"].title()} '
                 f'Kp={metadata["Kp"]} (Triangle V Formation)')
    ax.legend(loc='lower right')
    ax.grid(True, alpha=0.3)
    ax.set_aspect('equal')
    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()


def plot_inter_drone_distance(metadata, formation, output_path):
    fig, axes = plt.subplots(2, 1, figsize=(13, 9), sharex=True)
    t_rel = formation['t'] - formation['t'][0]

    # Top: inter-drone distance
    ax = axes[0]
    pairs = [('px4_1', 'px4_2'), ('px4_1', 'px4_3'), ('px4_2', 'px4_3')]
    pair_colors = ['#9b59b6', '#e67e22', '#16a085']
    for (d1, d2), col in zip(pairs, pair_colors):
        ax.plot(t_rel, formation['inter_dist'][(d1, d2)],
                color=col, linewidth=1.3,
                label=f'{DRONE_LABELS[d1]}-{DRONE_LABELS[d2]} '
                      f'(target {INTER_DRONE_TARGET[(d1,d2)]:.2f}m)')
        ax.axhline(y=INTER_DRONE_TARGET[(d1, d2)], color=col,
                   linestyle='--', alpha=0.4)

    ax.set_ylabel('Inter-drone distance (m)')
    ax.set_title(f'Inter-Drone Distance — {metadata["trajectory"].title()} '
                 f'Kp={metadata["Kp"]}')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)

    # Bottom: deviation from target
    ax = axes[1]
    for (d1, d2), col in zip(pairs, pair_colors):
        ax.plot(t_rel, formation['formation_dev'][(d1, d2)],
                color=col, linewidth=1.3,
                label=f'{DRONE_LABELS[d1]}-{DRONE_LABELS[d2]}')
    ax.axhline(y=0, color='k', linestyle=':', alpha=0.5)
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Deviation from target (m)')
    ax.set_title('Formation Rigidity Error (positive = drift further apart)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()


def plot_per_drone_error(metadata, per_drone, formation, output_path):
    fig, ax = plt.subplots(figsize=(13, 6))
    t_rel = formation['t'] - formation['t'][0]

    # Leader tracking error
    if per_drone['px4_1'] is not None:
        m = per_drone['px4_1']
        ax.plot(m['t'] - m['t'][0], m['err_xy'], color=DRONE_COLORS['px4_1'],
                linewidth=1.3, label=f'Master tracking error vs setpoint')

    # Formation deviation untuk followers
    for d_pair, label_short in [(('px4_1', 'px4_2'), 'Slave2'),
                                  (('px4_1', 'px4_3'), 'Slave3')]:
        ax.plot(t_rel, np.abs(formation['formation_dev'][d_pair]),
                color=DRONE_COLORS[d_pair[1]], linewidth=1.3,
                label=f'{label_short} formation |dev|')

    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Error (m)')
    ax.set_title(f'Tracking & Formation Error — {metadata["trajectory"].title()} '
                 f'Kp={metadata["Kp"]}')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()


def plot_batch_comparison(summary_df, output_path):
    fig, axes = plt.subplots(1, 2, figsize=(16, 6))

    # Plot 1: Leader RMSE per gain × trajectory
    ax = axes[0]
    pivot = summary_df.pivot_table(values='rmse_leader', index='trajectory',
                                    columns='Kp', aggfunc='mean')
    pivot.plot(kind='bar', ax=ax, width=0.7, edgecolor='black', linewidth=0.5)
    ax.set_ylabel('Master tracking RMSE_XY (m)')
    ax.set_title('Leader Tracking RMSE — Multi-Drone Eksperimen')
    ax.legend(title='MPC_XY_P')
    ax.grid(True, alpha=0.3, axis='y')
    plt.setp(ax.xaxis.get_majorticklabels(), rotation=0)

    # Plot 2: Formation RMSE (avg of all pairs)
    ax = axes[1]
    pivot2 = summary_df.pivot_table(values='rmse_formation_avg', index='trajectory',
                                     columns='Kp', aggfunc='mean')
    pivot2.plot(kind='bar', ax=ax, width=0.7, edgecolor='black', linewidth=0.5,
                colormap='plasma')
    ax.set_ylabel('Mean formation RMSE (m)')
    ax.set_title('Formation Rigidity (avg over 3 pairs)')
    ax.legend(title='MPC_XY_P')
    ax.grid(True, alpha=0.3, axis='y')
    plt.setp(ax.xaxis.get_majorticklabels(), rotation=0)

    plt.tight_layout()
    plt.savefig(output_path, dpi=120, bbox_inches='tight')
    plt.close()


# === MAIN ===

def process_trial(folder, verbose=True):
    metadata = parse_trial_folder(folder)
    if metadata is None:
        if verbose: print(f"  SKIP: nama folder tidak sesuai pattern multi")
        return None

    try:
        data = read_bag_multi(folder)
    except Exception as e:
        if verbose: print(f"  ERROR reading bag: {e}")
        return None

    if data is None or data.get('px4_1') is None:
        if verbose: print(f"  ERROR: data leader tidak ada")
        return None

    t_start, t_end = detect_trajectory_window(data)
    if t_start is None:
        if verbose: print(f"  ERROR: trajectory window tidak terdeteksi")
        return None

    per_drone = compute_per_drone_metrics(data, t_start, t_end)
    formation = compute_formation_metrics(data, t_start, t_end)

    if per_drone is None or formation is None:
        if verbose: print(f"  ERROR: compute metrics gagal")
        return None

    # Plots
    folder = Path(folder)
    plot_multi_drone_xy(metadata, data, t_start, t_end, folder / 'multi_drone_xy.png')
    plot_inter_drone_distance(metadata, formation, folder / 'inter_drone_distance.png')
    plot_per_drone_error(metadata, per_drone, formation, folder / 'per_drone_error.png')

    rmse_leader = per_drone['px4_1']['rmse_xy'] if per_drone['px4_1'] else None
    rmse_form = formation['rmse_inter']
    rmse_form_avg = np.mean(list(rmse_form.values()))
    max_dev = max(formation['max_inter_dev'].values())

    if verbose:
        print(f"  {metadata['trajectory']:>10} Kp={metadata['Kp']:.2f} "
              f"Master_RMSE={rmse_leader:.3f}m "
              f"Formation_avg={rmse_form_avg:.3f}m max_dev={max_dev:.3f}m")

    return {
        'metadata': metadata, 'data': data,
        'per_drone': per_drone, 'formation': formation,
        'summary': {
            'trajectory': metadata['trajectory'],
            'Kp': metadata['Kp'],
            'run': metadata['run'],
            'rmse_leader': rmse_leader,
            'rmse_master_slave2': rmse_form[('px4_1', 'px4_2')],
            'rmse_master_slave3': rmse_form[('px4_1', 'px4_3')],
            'rmse_slave2_slave3': rmse_form[('px4_2', 'px4_3')],
            'rmse_formation_avg': rmse_form_avg,
            'max_formation_dev': max_dev,
            'rmse_centroid': formation['rmse_centroid'],
            'duration': per_drone['px4_1']['duration'] if per_drone['px4_1'] else None,
        }
    }


def main():
    parser = argparse.ArgumentParser(description='Multi-drone trajectory analyzer')
    parser.add_argument('path')
    parser.add_argument('--single', action='store_true')
    args = parser.parse_args()

    base = Path(args.path).expanduser().resolve()
    if not base.exists():
        print(f"ERROR: {base} tidak ditemukan"); sys.exit(1)

    is_single = args.single or (parse_trial_folder(base) is not None and
                                 any(base.glob('*.mcap')))

    if is_single:
        print(f"=== Single trial multi-drone: {base.name} ===")
        r = process_trial(base, verbose=True)
        if r is None: sys.exit(1)
        print(f"\nPlots di: {base}/")
        return

    # Batch
    trial_folders = sorted([d for d in base.iterdir()
                            if d.is_dir() and parse_trial_folder(d) is not None])
    if not trial_folders:
        print(f"ERROR: Tidak ada folder multi-drone valid")
        print(f"Expected pattern: <traj>_multi_Kp_X.XX_run<R>_<timestamp>")
        sys.exit(1)

    print(f"=== Batch mode: {len(trial_folders)} multi-drone trial(s) ===\n")
    results = []
    for folder in trial_folders:
        print(f"[{folder.name}]")
        r = process_trial(folder, verbose=True)
        if r: results.append(r)

    if not results:
        print("\nERROR: Tidak ada trial berhasil"); sys.exit(1)

    summary_df = pd.DataFrame([r['summary'] for r in results])
    summary_df = summary_df.sort_values(['trajectory', 'Kp', 'run']).reset_index(drop=True)

    # Output
    csv_path = base / 'summary.csv'
    summary_df.to_csv(csv_path, index=False, float_format='%.4f')

    cmp_path = base / 'formation_comparison.png'
    plot_batch_comparison(summary_df, cmp_path)

    # Report
    report_path = base / 'analysis_report.txt'
    with open(report_path, 'w') as f:
        f.write("=" * 75 + "\n")
        f.write("MULTI-DRONE TRAJECTORY TRACKING — ANALYSIS REPORT\n")
        f.write("=" * 75 + "\n\n")
        f.write("SUMMARY TABLE:\n")
        f.write("-" * 75 + "\n")
        f.write(summary_df.to_string(index=False) + "\n\n")
        f.write("FORMATION TARGETS:\n")
        for (d1, d2), tgt in INTER_DRONE_TARGET.items():
            f.write(f"  {d1}-{d2}: {tgt} m\n")
        f.write("\nAGGREGATED (per gain × trajectory):\n")
        f.write("-" * 75 + "\n")
        agg = summary_df.groupby(['trajectory', 'Kp']).agg(
            leader_rmse=('rmse_leader', 'mean'),
            formation_avg=('rmse_formation_avg', 'mean'),
            max_dev=('max_formation_dev', 'mean'),
            n=('run', 'count')).round(4)
        f.write(agg.to_string() + "\n")

    print("\n" + "=" * 75)
    print("BATCH ANALYSIS COMPLETE")
    print("=" * 75)
    print(f"  Summary CSV          : {csv_path}")
    print(f"  Formation comparison : {cmp_path}")
    print(f"  Analysis report      : {report_path}")
    print("\nMEAN PER GAIN × TRAJECTORY:")
    print(summary_df.groupby(['trajectory', 'Kp'])[
        ['rmse_leader', 'rmse_formation_avg', 'max_formation_dev']
    ].mean().round(4).to_string())


if __name__ == '__main__':
    main()
