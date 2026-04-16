"""
joints_0.py
-----------
Cross-N comparison of joint kinematics (N=6, N=8, N=12 at angle 0) vs.
experimental IK reference. Time axis is normalized to gait cycle (%).

To change which models or coordinates to compare, edit MODELS and coords_to_plot.

Run from the plots/ directory:
    python joints_0.py
"""

import opensim as osim
import matplotlib.pyplot as plt
import numpy as np
import os

plt.rcParams['font.family'] = 'sans-serif'
plt.rcParams['font.sans-serif'] = ['Roboto', 'Arial', 'Helvetica']
plt.rcParams['mathtext.fontset'] = 'stixsans'

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

IK_FILE     = os.path.join(SCRIPT_DIR, '../main/input', 'coordinates.mot')
RESULTS_DIR = os.path.join(SCRIPT_DIR, '../results')

MODELS = ['N6_0', 'N8_0', 'N12_0']

COLORS_M = {
    'N6_0': '#6366f1',  # Indigo
    'N8_0': '#10b981',  # Verde
    'N12_0': '#dc2626'  # Rojo
}

COLOR_ID = '#1e293b'

T_START = 0.57
T_END = 1.60

# ============================================================
# ESTRUCTURA DE ARTICULACIONES
# ============================================================
coords_to_plot = [
    ('pelvis_ty', 'Pelvis ty', (0.88, 0.95), '', '', False, 'Pelvic height (m)'),
    ('pelvis_list', 'Pelvic list', (-10, 10), '', '', False, 'Pelvic list (deg)'),
    ('pelvis_rotation', 'Pelvic rotation', (-7, 10), '', '', False, 'Pelvic rotation (deg)'),
    ('hip_flexion_r', 'Hip flexion', (-20, 40), 'Extension', 'Flexion', False, 'Angle (deg)'),
    ('knee_angle_r', 'Knee angle r', (0, 80), 'Extension', 'Flexion', True, 'Angle (deg)'),
    ('ankle_angle_r', 'Ankle angle r', (-20, 15), 'Plantarflexion', 'Dorsiflexion', False, 'Angle (deg)')
]

# ============================================================
# CARGA DE DATOS IK
# ============================================================
ik_table = osim.TimeSeriesTable(IK_FILE)
t_ik_raw = np.array(ik_table.getIndependentColumn())

# ============================================================
# VISUALIZACIÓN
# ============================================================
num_plots = len(coords_to_plot)
cols = 2
rows = (num_plots + 1) // cols

fig, axes = plt.subplots(rows, cols, figsize=(16, 4 * rows))
axes = axes.flatten()

for i, (coord, title, ylim, label_neg, label_pos, mirror, y_label) in enumerate(coords_to_plot):
    ax = axes[i]
    
    # 1. Plot IK de referencia
    try:
        ik_data_raw = ik_table.getDependentColumn(coord).to_numpy()
        mask_ik = (t_ik_raw >= T_START) & (t_ik_raw <= T_END)
        gc_ik = (t_ik_raw[mask_ik] - T_START) / (T_END - T_START) * 100
        ik_data = ik_data_raw[mask_ik]
        
        if mirror: ik_data = -ik_data
        ax.plot(gc_ik, ik_data, label='IK Experimental', color=COLOR_ID,
                linewidth=1.5, linestyle='--', zorder=3, alpha=0.8)
    except Exception:
        ax.set_title(f"{coord} (No encontrado en IK)")
        continue

    # 2. Iterar sobre los modelos (Moco)
    for model in MODELS:
        sol_path = os.path.join(RESULTS_DIR, model, 'example3DWalking_torque_driven_tracking_solution.sto')
        if not os.path.exists(sol_path):
            continue

        sol_table = osim.TimeSeriesTable(sol_path)
        t_sol_raw = np.array(sol_table.getIndependentColumn())
        sol_cols = list(sol_table.getColumnLabels())

        moco_col_name = next((c for c in sol_cols if f'/{coord}/value' in c), None)

        if moco_col_name:
            sol_data_raw = sol_table.getDependentColumn(moco_col_name).to_numpy()
            
            mask_sol = (t_sol_raw >= T_START) & (t_sol_raw <= T_END)
            gc_sol = (t_sol_raw[mask_sol] - T_START) / (T_END - T_START) * 100
            sol_data = sol_data_raw[mask_sol]

            if 'pelvis_t' not in coord:
                sol_data = np.rad2deg(sol_data)

            if mirror: sol_data = -sol_data

            # LIMPIEZA DEL LABEL: .replace('_0', '')
            ax.plot(gc_sol, sol_data, label=model.replace('_0', ''), color=COLORS_M[model],
                    linewidth=2, zorder=4)

    # --- Estética ---
    if 'pelvis_ty' not in coord:        
        ax.axhline(y=0, color='#9ca3af', linestyle=(0, (5, 5)), linewidth=1.2, zorder=1, alpha=0.7)
    
    ax.axvline(x=63, color='#9ca3af', linestyle=(0, (5, 5)), linewidth=1.2, zorder=1, alpha=0.7)

    ax.set_ylim(ylim)
    y_ticks_vals = [ylim[0], ylim[1]] if 'pelvis' in coord else [ylim[0], 0, ylim[1]]
    ax.set_yticks(y_ticks_vals)
    ax.set_yticklabels([f"{v:g}" for v in y_ticks_vals]) 

    if label_pos != '':
        ax.text(-0.06, ylim[1]/2, label_pos, rotation=90, va='center', ha='center', 
                transform=ax.get_yaxis_transform(), fontsize=12)
    if label_neg != '':
        ax.text(-0.06, ylim[0]/2, label_neg, rotation=90, va='center', ha='center', 
                transform=ax.get_yaxis_transform(), fontsize=12)

    ax.set_ylabel(y_label, fontsize=12, labelpad=15)
    ax.set_xlim(0, 100)
    ax.set_xticks([0, 50, 63, 100])
    ax.set_xticklabels(['0%', '50%', 'Toe off', '100%'], fontsize=11)
    
    if i >= num_plots - 2: 
        ax.set_xlabel('Gait Cycle (%)', fontsize=12)

    ax.set_title(title, loc='left', fontsize=14, fontweight='normal', pad=10)
    ax.spines['top'].set_visible(False)
    ax.spines['right'].set_visible(False)

# Limpiar ejes vacíos
for j in range(i + 1, len(axes)):
    fig.delaxes(axes[j])

# ============================================================
# LEYENDA GLOBAL (FUERA Y GRANDE)
# ============================================================
handles, labels = axes[3].get_legend_handles_labels() # Tomamos labels de un eje con datos
fig.legend(
    handles, 
    labels, 
    loc='center left', 
    bbox_to_anchor=(0.92, 0.5), 
    fontsize=14, 
    frameon=False,
    title="Simulations",
    title_fontsize=15
)

# rect=[0, 0, 0.9, 1] asegura espacio para la leyenda a la derecha
plt.tight_layout(pad=3.0, w_pad=4.0, rect=[0, 0, 0.9, 1])

save_path = os.path.join(SCRIPT_DIR, 'cjoints_N6_N8_N12_gait_cycle.png')
plt.savefig(save_path, dpi=300, bbox_inches='tight')
print(f"Guardado: {save_path}")
plt.show()