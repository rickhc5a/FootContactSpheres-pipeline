"""
Joints.py
---------
Plots simulated joint kinematics vs. the experimental IK reference for all
angle variants of a single sphere count. X-axis is normalized to gait cycle (%).

To switch sphere count: edit `cond`.
To change which coordinates to plot: edit COORDS_TO_PLOT.

Run from the plots/ directory:
    python Joints.py
"""

import opensim as osim
import matplotlib.pyplot as plt
import numpy as np
import os

# Change to "N8", "N12", etc. to switch which configuration is plotted.
cond = "N6"

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

IK_FILE     = os.path.join(SCRIPT_DIR, '../main/input', 'coordinates.mot')
RESULTS_DIR = os.path.join(SCRIPT_DIR, '../results')

T_START = 0.58
T_END = 1.58

TOE_OFF_PCT = 70.0

VARIANTS = [0, 1, 2, 3, 4, 5, 6, 7]

COORDS_TO_PLOT = [
    'pelvis_ty', 'knee_angle_r', 'ankle_angle_r',
    'pelvis_list', 'pelvis_rotation', 'hip_flexion_r'
]

Y_LIMITS = {
    'pelvis_ty':       (0.87, 0.95),
    'knee_angle_r':    (0, 80),
    'ankle_angle_r':   (-30, 15),
    'pelvis_list':     (-10, 10),
    'pelvis_rotation': (-5, 10),
    'hip_flexion_r':   (-20, 50)
}

# Unidades para el eje Y
Y_LABELS = {
    'pelvis_ty':       'Position (m)',
    'knee_angle_r':    'Angle (deg)',
    'ankle_angle_r':   'Angle (deg)',
    'pelvis_list':     'Angle (deg)',
    'pelvis_rotation': 'Angle (deg)',
    'hip_flexion_r':   'Angle (deg)',
}

COLORS_V = {
    0: '#6366f1', 1: '#f59e0b', 2: '#10b981', 3: '#dc2626',
    4: '#ec4899', 5: '#06b6d4', 6: '#8b5cf6', 7: '#84cc16'
}

# ============================================================
# CARGA DE DATOS IK (REFERENCIA)
# ============================================================
print(f"Cargando IK desde: {IK_FILE}")
ik_table = osim.TimeSeriesTable(IK_FILE)
t_ik_full = np.array(ik_table.getIndependentColumn())

mask_ik = (t_ik_full >= T_START) & (t_ik_full <= T_END)
t_ik = t_ik_full[mask_ik]
pct_ik = (t_ik - T_START) / (T_END - T_START) * 100

# ============================================================
# VISUALIZACIÓN  –  estilo publicación
# ============================================================
num_plots = len(COORDS_TO_PLOT)
cols = 2
rows = (num_plots + 1) // cols

fig, axes = plt.subplots(rows, cols, figsize=(15, 4 * rows))
axes = axes.flatten()

for i, coord in enumerate(COORDS_TO_PLOT):
    ax = axes[i]

    # ---- SPINES: solo left + bottom ----
    ax.spines['top'].set_visible(False)
    ax.spines['right'].set_visible(False)
    ax.spines['left'].set_linewidth(1.2)
    ax.spines['bottom'].set_linewidth(1.2)

    # ---- línea horizontal en y=0 (punteada, sutil) ----
    ax.axhline(0, color='gray', linestyle='--', linewidth=0.8, alpha=0.5, zorder=0)

    # 1. IK referencia
    try:
        ik_data_full = ik_table.getDependentColumn(coord).to_numpy()
        ik_data = ik_data_full[mask_ik]
        if 'knee_angle' in coord:
            ik_data = ik_data * -1
        ax.plot(pct_ik, ik_data, label='IK (Ref)', color='black',
                linewidth=2, linestyle='--', zorder=5)
    except Exception:
        ax.set_title(f"{coord} (No encontrado en IK)")
        continue

    # 2. Moco solutions — search for the coordinate by path pattern
    for v in VARIANTS:
        sol_path = os.path.join(
            RESULTS_DIR, f'{cond}_{v}',
            'example3DWalking_torque_driven_tracking_solution.sto')
        if not os.path.exists(sol_path):
            continue

        sol_table = osim.TimeSeriesTable(sol_path)
        t_sol_full = np.array(sol_table.getIndependentColumn())
        sol_cols = list(sol_table.getColumnLabels())
        # Moco solution uses full joint paths like /jointset/knee_r/knee_angle_r/value
        moco_col_name = next((c for c in sol_cols if f'/{coord}/value' in c), None)

        if moco_col_name:
            mask_sol = (t_sol_full >= T_START) & (t_sol_full <= T_END)
            t_sol = t_sol_full[mask_sol]
            pct_sol = (t_sol - T_START) / (T_END - T_START) * 100

            sol_data_full = sol_table.getDependentColumn(moco_col_name).to_numpy()
            sol_data = sol_data_full[mask_sol]

            # Translational coordinates are already in meters; rotational are in radians.
            if not any(sub in coord for sub in ['_tx', '_ty', '_tz']):
                sol_data = np.rad2deg(sol_data)
            # Knee angle sign convention differs between IK and OpenSim internal state.
            if 'knee_angle' in coord:
                sol_data = sol_data * -1

            ax.plot(pct_sol, sol_data, label=f'{cond}_{v}', color=COLORS_V[v],
                    linewidth=1.8, alpha=0.9)

    # ---- EJE X: 0%, 50%, Toe-Off, 100% ----
    ax.set_xlim(0, 100)
    # Ticks normales (sin Toe-Off)
    ax.set_xticks([0, 50, 100])
    ax.set_xticklabels(['0', '50', '100'])
    ax.tick_params(axis='x', length=5, direction='out')

    # Toe-Off: label abajo + || sobre la línea del eje
    trans = ax.get_xaxis_transform()  # x=data, y=axes (0=bottom)
    for dx in [-0.5, 0.5]:
        ax.plot([TOE_OFF_PCT + dx, TOE_OFF_PCT + dx], [-0.05, 0.05],
                transform=trans, color='black', linewidth=0.7, clip_on=False)
    ax.text(TOE_OFF_PCT, -0.08, 'Toe-Off', transform=trans,
            ha='center', va='top', fontsize=9)

    # ---- EJE Y: límites como labels, con padding de 2 para que quepa ----
    if coord in Y_LIMITS:
        ymin, ymax = Y_LIMITS[coord]
        pad = 2 if coord != 'pelvis_ty' else 0.02  # metros vs grados
        ax.set_ylim(ymin - pad, ymax + pad)
        # Ticks: solo ymin, 0 (si cabe), ymax
        if ymin < 0 < ymax:
            ax.set_yticks([ymin, 0, ymax])
        else:
            ax.set_yticks([ymin, ymax])
    ax.tick_params(axis='y', length=5, direction='out')

    # ---- GRID OFF ----
    ax.grid(False)

    # ---- LABELS ----
    ax.set_title(coord, fontweight='bold', fontsize=12)
    ax.set_xlabel('Gait Cycle (%)')
    ax.set_ylabel(Y_LABELS.get(coord, 'Value'))

    if i == 0:
        ax.legend(fontsize=8, ncol=2, frameon=False)

# Quitar subplots vacíos
for j in range(i + 1, len(axes)):
    fig.delaxes(axes[j])

plt.tight_layout(rect=[0, 0, 1, 0.96])
plt.suptitle(f'Kinematic Tracking: {cond} Sphere Variants (Gait Cycle)',
             fontsize=16, fontweight='bold', y=0.98)

save_path = os.path.join(SCRIPT_DIR, f'Joints_{cond}_GaitCycle.png')
plt.savefig(save_path, dpi=300, bbox_inches='tight')
print(f"Guardado: {save_path}")
plt.show()