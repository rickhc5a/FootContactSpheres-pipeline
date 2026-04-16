"""
Torques.py
----------
Compares simulated joint moments against inverse dynamics (ID) reference for
all angle variants of a single sphere count. Reads from the Moco solution
(*_solution.sto) and scales the reserve actuator signals by optimal_force to
convert normalized controls to actual moments (N·m).

To switch sphere count: edit `cond` at the top.
To add/remove variants: edit the `variants` argument in the call at the bottom.

Run from the plots/ directory:
    python Torques.py
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import os

# Change this to "N6", "N12", etc. to switch which configuration is plotted.
cond = "N8"

def read_opensim_sto(file_path):
    with open(file_path, 'r') as f:
        lines = f.readlines()
    skip_rows = next(i for i, line in enumerate(lines) if 'endheader' in line) + 1
    return pd.read_csv(file_path, sep='\t', skiprows=skip_rows)


def plot_all_N_comparison(
    variants,
    results_base_dir,
    id_file,
    t_start=0.57,
    t_end=1.6,
    optimal_force=500,
    body_mass=72.60,
    save_path = f'comparison_{cond}_sweep.png'
):
    df_id = read_opensim_sto(id_file)
    df_id = df_id[(df_id['time'] >= t_start) & (df_id['time'] <= t_end)].copy()

    joints = [
        # (solution column, ID column, title, y-limits, mirror_sign)
        # mirror=True flips sign to match the ID convention for that joint
        ('/forceset/reserve_jointset_hip_r_hip_adduction_r', 'hip_adduction_r_moment', 'Hip adduc R', (-0.5, 1), True),
        ('/forceset/reserve_jointset_knee_r_knee_angle_r',   'knee_angle_r_moment',    'Knee — Right', (-1.2, 0.8), True),
        ('/forceset/reserve_jointset_hip_r_hip_flexion_r',   'hip_flexion_r_moment',   'Hip flex R',   (-1.0, 1.5), False),
        ('/forceset/reserve_jointset_ankle_r_ankle_angle_r', 'ankle_angle_r_moment',   'Ankle — Right', (-2.0, 0.5), False),
    ]

    fig, axes = plt.subplots(2, 2, figsize=(14, 10), sharex=True)
    axes = axes.flatten()

    # 7 colores distintos para las variantes
    colors_v = {
        0: '#6366f1', 1: '#f59e0b', 2: '#10b981', 3: '#dc2626',
        4: '#8b5cf6', 5: '#06b6d4', 11: '#ec4899'
    }
    color_id = '#1e293b'

    for i, (col_moco, col_id, title, ylim, mirror) in enumerate(joints):
        ax = axes[i]

        id_data = df_id[col_id] / body_mass
        if mirror: id_data = -id_data
        ax.plot(df_id['time'], id_data, color=color_id, linewidth=2.5,
                linestyle='--', label='ID Experimental', zorder=2, alpha=0.8)

        for v in variants:
            file_path = os.path.join(
                results_base_dir, f'{cond}_{v}',
                'example3DWalking_torque_driven_tracking_solution.sto')

            if not os.path.exists(file_path):
                print(f"Advertencia: No se encontró archivo para N6_{v}: {file_path}")
                continue

            df_moco = read_opensim_sto(file_path)
            df_moco = df_moco[(df_moco['time'] >= t_start) & (df_moco['time'] <= t_end)].copy()

            # Multiply normalized control by optimal_force to get actual moment,
            # then normalize by body mass for a body-weight-independent comparison.
            moco_data = (df_moco[col_moco] * optimal_force) / body_mass
            if mirror: moco_data = -moco_data

            ax.plot(df_moco['time'], moco_data, color=colors_v[v], linewidth=2,
                    label=f'{cond}_{v}', zorder=3)

        ax.axhline(y=0, color='black', linestyle='-', linewidth=0.5, alpha=0.3)
        ax.set_ylim(ylim)
        ax.set_xlim(t_start, t_end)
        ax.set_title(title, fontsize=12, fontweight='bold')
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)
        if i >= 2: ax.set_xlabel('Time (s)')
        if i % 2 == 0: ax.set_ylabel('Moment (N·m/kg)')
        if i == 0: ax.legend(fontsize=8, frameon=True, loc='best', ncol=2)

    plt.suptitle(f'Comparison of {cond} Sphere Variants vs Experimental ID\n(Normalized by {body_mass} kg)',
                 fontsize=14, fontweight='bold', y=0.98)
    plt.tight_layout(pad=3.0)

    if save_path:
        fig.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f'Guardado: {save_path}')
    plt.show()


# ─── Paths ────────────────────────────────────────────────────────────────────
# Este script debe correrse desde main/ (igual que sweep_N.py)
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

ID_FILE_PATH     = os.path.join(SCRIPT_DIR, '../main/input', 'id_original.sto')
BASE_RESULTS_DIR = os.path.join(SCRIPT_DIR, '../results')  # main/results/

print(f"ID:        {ID_FILE_PATH}")
print(f"Results:   {BASE_RESULTS_DIR}")

plot_all_N_comparison(
    variants         = [11],
    results_base_dir = BASE_RESULTS_DIR,
    id_file          = ID_FILE_PATH,
    optimal_force    = 500,
    body_mass        = 72.60,
    save_path        = f'torques_{cond}_grados.png'
)