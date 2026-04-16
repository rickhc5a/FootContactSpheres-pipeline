"""
GRFs.py
-------
Plots simulated vs. experimental ground reaction forces for all angle variants
of a single sphere count. Produces a 3×2 grid (Vy, Vx, Vz × right/left foot).

To change which sphere count to analyze, edit `cond` below.
To compare only specific angle variants, edit the VARIANTS list.

Run from the plots/ directory:
    python GRFs.py
"""

import opensim as osim
import matplotlib.pyplot as plt
import numpy as np
import os

# Change this to "N8", "N12", etc. to switch which configuration is plotted.
cond = "N6"

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

EXP_GRF_FILE = os.path.join(SCRIPT_DIR, '../main/input', 'grf_original.mot')
RESULTS_DIR  = os.path.join(SCRIPT_DIR, '../results')

T_START = 0.58
T_END = 1.66

VARIANTS = [0, 1, 2, 3, 4, 5, 6, 7]

COLORS_V = {
    0: '#6366f1', 1: '#f59e0b', 2: '#10b981', 3: '#dc2626',
    4: '#8b5cf6', 5: '#06b6d4', 6: '#ec4899', 7: '#84cc16'
}

# ============================================================
# CARGA DE DATOS EXPERIMENTALES
# ============================================================
print(f"Cargando datos experimentales: {EXP_GRF_FILE}")
try:
    exp_table = osim.TimeSeriesTable(EXP_GRF_FILE)
    t_exp_full = np.array(exp_table.getIndependentColumn())
    
    # Crear máscara y recortar el tiempo experimental
    mask_exp = (t_exp_full >= T_START) & (t_exp_full <= T_END)
    t_exp = t_exp_full[mask_exp]
    
except Exception as e:
    print(f"Error cargando archivo experimental: {e}")
    exit()

directions = [('vy', 'Vertical (Y)'), ('vx', 'Anteroposterior (X)'), ('vz', 'Mediolateral (Z)')]
sides = [('r', 'Pie Derecho'), ('l', 'Pie Izquierdo')]

# ============================================================
# VISUALIZACIÓN (Grid 3x2)
# ============================================================
fig, axes = plt.subplots(3, 2, figsize=(15, 12), sharex=True)
fig.suptitle(f'Comparativa GRF: {cond} Sphere Variants ({T_START}s - {T_END}s)', fontsize=16, fontweight='bold')

for row, (axis, axis_name) in enumerate(directions):
    for col, (side, side_name) in enumerate(sides):
        ax = axes[row, col]
        col_name = f'ground_force_{side}_{axis}'

        # 1. Graficar Experimental (con máscara)
        try:
            exp_data_full = exp_table.getDependentColumn(col_name).to_numpy()
            exp_data = exp_data_full[mask_exp] # Aplicar recorte
            ax.plot(t_exp, exp_data, label='Experimental', color='black',
                    linestyle='--', linewidth=2, zorder=1)
        except Exception:
            pass

        # 2. Graficar Simulaciones
        for v in VARIANTS:
            sim_path = os.path.join(
                RESULTS_DIR, f'{cond}_{v}',
                'example3DWalking_torque_driven_tracking_ground_reactions.sto')

            if not os.path.exists(sim_path):
                continue

            try:
                sim_table = osim.TimeSeriesTable(sim_path)
                t_sim_full = np.array(sim_table.getIndependentColumn())
                
                # Crear máscara para esta simulación específica y recortar
                mask_sim = (t_sim_full >= T_START) & (t_sim_full <= T_END)
                t_sim = t_sim_full[mask_sim]
                
                sim_data_full = sim_table.getDependentColumn(col_name).to_numpy()
                sim_data = sim_data_full[mask_sim] # Aplicar recorte

                ax.plot(t_sim, sim_data, label=f'{cond}_{v}', color=COLORS_V[v],
                        linewidth=1.8, alpha=0.8, zorder=v + 1)

            except Exception:
                continue
        
        # Fijar los límites del eje X estrictamente al rango deseado
        ax.set_xlim(T_START, T_END)

        if row == 0: ax.set_title(side_name, fontsize=14, fontweight='bold')
        if col == 0: ax.set_ylabel(f'{axis_name}\nFuerza (N)', fontweight='bold')
        if row == 2: ax.set_xlabel('Tiempo (s)')

        ax.grid(True, alpha=0.3)
        if row == 0 and col == 0:
            ax.legend(loc='upper right', fontsize=8, ncol=2)

plt.tight_layout(rect=[0, 0.03, 1, 0.95])
save_path = os.path.join(SCRIPT_DIR, f'GRF_{cond}_grados_recortado.png')
plt.savefig(save_path, dpi=300)
print(f"Guardado: {save_path}")
plt.show()