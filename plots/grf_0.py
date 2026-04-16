"""
grf_0.py
--------
Cross-N comparison of ground reaction forces, overlaying N=6, N=8, and N=12
(all at wedge angle 0) against the experimental reference. Forces are normalized
by bodyweight (BW = mass × g) for a subject-independent comparison.

To change which models to compare: edit the MODELS list.

Run from the plots/ directory:
    python grf_0.py
"""

import opensim as osim
import matplotlib.pyplot as plt
import numpy as np
import os

plt.rcParams['font.family'] = 'sans-serif'
plt.rcParams['font.sans-serif'] = ['Roboto', 'Arial', 'Helvetica']
plt.rcParams['mathtext.fontset'] = 'stixsans'

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

EXP_GRF_FILE = os.path.join(SCRIPT_DIR, '../main/input', 'grf_original.mot')
RESULTS_DIR  = os.path.join(SCRIPT_DIR, '../results')

MODELS = ['N6_0', 'N8_0', 'N12_0']

COLORS_M = {
    'N6_0': '#6366f1',  # Indigo
    'N8_0': '#10b981',  # Verde
    'N12_0': '#dc2626'  # Rojo
}

COLOR_ID = '#1e293b'

T_START = 0.57
T_END = 1.60

# Masa y Gravedad para normalizar a Bodyweight (BW)
MASS = 72.60
GRAVITY = 9.81
BW = MASS * GRAVITY

# ============================================================
# CARGA DE DATOS EXPERIMENTALES
# ============================================================
print(f"Cargando datos experimentales: {EXP_GRF_FILE}")
try:
    exp_table = osim.TimeSeriesTable(EXP_GRF_FILE)
    t_exp_raw = np.array(exp_table.getIndependentColumn())
except Exception as e:
    print(f"Error cargando archivo experimental: {e}")
    exit()

sides = [
    ('l', 'Left'), 
    ('r', 'Right')
]

# ============================================================
# VISUALIZACIÓN (Grid 1x2 - Superpuesto)
# ============================================================
# Aumentamos un poco el ancho (figsize) para dar espacio a la leyenda a la derecha
fig, axes = plt.subplots(1, 2, figsize=(16, 6), sharey=True)

for col, (side, side_label) in enumerate(sides):
    ax = axes[col]
    
    col_vy = f'ground_force_{side}_vy'
    col_vx = f'ground_force_{side}_vx'

    # 1. Plot Experimental
    try:
        exp_vy_raw = exp_table.getDependentColumn(col_vy).to_numpy()
        exp_vx_raw = exp_table.getDependentColumn(col_vx).to_numpy()
        
        mask_exp = (t_exp_raw >= T_START) & (t_exp_raw <= T_END)
        gc_exp = (t_exp_raw[mask_exp] - T_START) / (T_END - T_START) * 100
        
        exp_vy = exp_vy_raw[mask_exp] / BW
        exp_vx = exp_vx_raw[mask_exp] / BW
        
        ax.plot(gc_exp, exp_vy, label='Experimental', color=COLOR_ID,
                linestyle='--', linewidth=2.5, zorder=3, alpha=0.8)
        ax.plot(gc_exp, exp_vx, color=COLOR_ID,
                linestyle='--', linewidth=2.5, zorder=3, alpha=0.8)
    except Exception:
        pass

    # 2. Iterar sobre las simulaciones
    for idx, model in enumerate(MODELS):
        sim_path = os.path.join(RESULTS_DIR, model, 'example3DWalking_torque_driven_tracking_ground_reactions.sto')
        if not os.path.exists(sim_path):
            continue
        
        try:
            sim_table = osim.TimeSeriesTable(sim_path)
            t_sim_raw = np.array(sim_table.getIndependentColumn())
            
            sim_vy_raw = sim_table.getDependentColumn(col_vy).to_numpy()
            sim_vx_raw = sim_table.getDependentColumn(col_vx).to_numpy()
            
            mask_sim = (t_sim_raw >= T_START) & (t_sim_raw <= T_END)
            gc_sim = (t_sim_raw[mask_sim] - T_START) / (T_END - T_START) * 100
            
            sim_vy = sim_vy_raw[mask_sim] / BW
            sim_vx = sim_vx_raw[mask_sim] / BW

            # Usamos model.replace('_0', '') para que el label salga limpio
            ax.plot(gc_sim, sim_vy, label=model.replace('_0', ''), color=COLORS_M[model],
                    linewidth=2, zorder=4)
            ax.plot(gc_sim, sim_vx, color=COLORS_M[model],
                    linewidth=2, zorder=4)
        except Exception:
            continue

    # --- Estética de cada eje ---
    ax.axhline(y=0, color='#9ca3af', linestyle='--', linewidth=1.2, zorder=1, alpha=0.7)
    ax.axhline(y=1, color='#9ca3af', linestyle='--', linewidth=1.2, zorder=1, alpha=0.7)
    ax.axvline(x=63, color='#9ca3af', linestyle=(0, (5, 5)), linewidth=1.2, zorder=1, alpha=0.7)

    ax.set_ylim(-0.5, 1.5)
    ax.set_yticks([-0.5, 0, 1, 1.5])
    ax.set_xlim(0, 100)
    ax.set_xticks([0, 50, 63, 100])
    ax.set_xticklabels(['0%', '50%', 'Toe off', '100%'], fontsize=11)
    ax.set_xlabel('Gait Cycle (%)', fontsize=12)

    if col == 0:
        ax.set_ylabel('Ground reaction forces / bodyweight', fontsize=12, labelpad=15)

    ax.text(25, 1.05, f'{side_label} leg\nVertical', fontsize=12, fontweight='normal', color='#1f2937')
    ax.text(25, 0.1, f'{side_label} leg\nHorizontal', fontsize=12, fontweight='normal', color='#1f2937')

    ax.spines['top'].set_visible(False)
    ax.spines['right'].set_visible(False)

# ============================================================
# LEYENDA GLOBAL (FUERA Y GRANDE)
# ============================================================
# Extraemos los handles y labels del primer eje
handles, labels = axes[0].get_legend_handles_labels()

fig.legend(
    handles, 
    labels, 
    loc='center left', 
    bbox_to_anchor=(0.92, 0.5), # Posición X, Y (X > 0.9 suele estar fuera del gráfico)
    fontsize=14,                # Fuente grande
    title="Simulations", 
    title_fontsize=15,
    frameon=False
)

# Ajustamos el layout dejando un margen a la derecha (rect) para que quepa la leyenda
plt.tight_layout(rect=[0, 0, 0.9, 1])

# Guardar con bbox_inches='tight' para que no corte la leyenda externa
save_path = os.path.join(SCRIPT_DIR, 'cGRF_N6_N8_N12_superposed_BW.png')
plt.savefig(save_path, dpi=300, bbox_inches='tight')

print(f"Gráfico guardado exitosamente en: {save_path}")
plt.show()