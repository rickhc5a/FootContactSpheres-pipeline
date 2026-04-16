"""
Torque_0.py
-----------
Cross-N comparison of joint moments, overlaying N=6, N=8, and N=12 (angle 0)
against the inverse dynamics reference. Reads from *_joint_moments.sto (computed
by calcGeneralizedForces in the sweep scripts), not from the solution directly.

Time axis is normalized to gait cycle (%). Toe-off is marked at 63%.

To change which models to compare: edit the `models` argument in the call at bottom.

Run from the plots/ directory:
    python Torque_0.py
"""

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import os

plt.rcParams['font.family'] = 'sans-serif'
plt.rcParams['font.sans-serif'] = ['Roboto', 'Arial', 'Helvetica']
plt.rcParams['mathtext.fontset'] = 'stixsans'

def read_opensim_sto(file_path):
    with open(file_path, 'r') as f:
        lines = f.readlines()
    skip_rows = next(i for i, line in enumerate(lines) if 'endheader' in line) + 1
    return pd.read_csv(file_path, sep='\t', skiprows=skip_rows)


def plot_all_N_comparison(
    models,
    results_base_dir,
    id_file,
    t_start=0.57,
    t_end=1.62,
    body_mass=72.60,
    save_path='comparison_N6_N8_N12.png'
):
    df_id = read_opensim_sto(id_file)
    df_id = df_id[(df_id['time'] >= t_start) & (df_id['time'] <= t_end)].copy()
    
    # Normalizar tiempo ID a Ciclo de Marcha (0% - 100%)
    gc_id = (df_id['time'] - t_start) / (t_end - t_start) * 100

    # Estructura: (columna, titulo, (y_min, y_max), etiqueta_negativa, etiqueta_positiva, invertir_datos)
    joints = [
        ('hip_adduction_r_moment', 'Hip Moment', (-1.0, 0.5), 'Abduction', 'Adduction', False),
        ('knee_angle_r_moment', 'Knee moment', (-1.0, 1.0), 'Extension', 'Flexion', True),
        ('hip_flexion_r_moment', 'Hip Moment', (-1.5, 1.0), 'Extension', 'Flexion', False),
        ('ankle_angle_r_moment', 'Ankle moment', (-2.0, 0.5), 'Plantarflexion', 'Dorsiflexion', False),
    ]

    # Aumentamos ligeramente el ancho de figsize para la leyenda externa
    fig, axes = plt.subplots(2, 2, figsize=(15, 10))
    axes = axes.flatten()

    colors_m = {
        'N6_0': '#6366f1',  # Indigo
        'N8_0': '#10b981',  # Verde
        'N12_0': '#dc2626'  # Rojo
    }
    color_id = '#1e293b'

    for i, (col_name, title, ylim, label_neg, label_pos, mirror) in enumerate(joints):
        ax = axes[i]

        # Data ID Experimental
        id_data = df_id[col_name] / body_mass
        if mirror: id_data = -id_data
        ax.plot(gc_id, id_data, color=color_id, linewidth=1.5,
                linestyle='--', label='ID Experimental', zorder=3, alpha=0.8)

        # Data Moco
        for model in models:
            file_path = os.path.join(
                results_base_dir, model,
                'example3DWalking_torque_driven_tracking_joint_moments.sto')

            if not os.path.exists(file_path):
                continue

            df_moco = read_opensim_sto(file_path)
            df_moco = df_moco[(df_moco['time'] >= t_start) & (df_moco['time'] <= t_end)].copy()
            
            gc_moco = (df_moco['time'] - t_start) / (t_end - t_start) * 100

            moco_data = df_moco[col_name] / body_mass
            if mirror: moco_data = -moco_data

            # Limpiamos el label con replace('_0', '') para la leyenda
            ax.plot(gc_moco, moco_data, color=colors_m.get(model, '#000000'), linewidth=2,
                    label=model.replace('_0', ''), zorder=4)

        # --- LÍNEAS DE REFERENCIA ---
        ax.axhline(y=0, color='#9ca3af', linestyle=(0, (5, 5)), linewidth=1.2, zorder=1, alpha=0.7)
        ax.axvline(x=63, color='#9ca3af', linestyle=(0, (5, 5)), linewidth=1.2, zorder=1, alpha=0.7)

        # Configuración de ejes
        ax.set_ylim(ylim)
        y_ticks_vals = [ylim[0], 0, ylim[1]]
        ax.set_yticks(y_ticks_vals)
        ax.set_yticklabels([f"{v:g}" for v in y_ticks_vals]) 

        ax.text(-0.06, ylim[1]/2, label_pos, rotation=90, va='center', ha='center', 
                transform=ax.get_yaxis_transform(), fontsize=12)
        ax.text(-0.06, ylim[0]/2, label_neg, rotation=90, va='center', ha='center', 
                transform=ax.get_yaxis_transform(), fontsize=12)

        if i % 2 == 0: 
            ax.set_ylabel('Moment (N.m/Kg)', fontsize=12, labelpad=25)

        ax.set_xlim(0, 100)
        ax.set_xticks([0, 50, 63, 100])
        ax.set_xticklabels(['0%', '50%', 'Toe off', '100%'], fontsize=11)
        ax.set_title(title, loc='left', fontsize=14, fontweight='normal', pad=10)

        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)
        
        if i >= 2: ax.set_xlabel('Gait Cycle (%)', fontsize=12)

    # --- LEYENDA GLOBAL, GRANDE Y FUERA ---
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(
        handles, 
        labels, 
        loc='center left', 
        bbox_to_anchor=(0.92, 0.5), # Fuera a la derecha
        fontsize=14,                # Tamaño grande
        frameon=False,              # Sin recuadro
        title="Simulations",
        title_fontsize=15
    )
    
    # rect=[0, 0, 0.9, 1] reserva el 10% derecho para que la leyenda no se corte
    plt.tight_layout(pad=3.0, w_pad=4.0, rect=[0, 0, 0.9, 1])

    if save_path:
        fig.savefig(save_path, dpi=300, bbox_inches='tight')
        print(f'Guardado: {save_path}')
    plt.show()


# ─── Paths ────────────────────────────────────────────────────────────────────
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ID_FILE_PATH     = os.path.join(SCRIPT_DIR, '../main/input', 'id_original.sto')
BASE_RESULTS_DIR = os.path.join(SCRIPT_DIR, '../results') 

plot_all_N_comparison(
    models           = ['N6_0', 'N8_0', 'N12_0'],
    results_base_dir = BASE_RESULTS_DIR,
    id_file          = ID_FILE_PATH,
    body_mass        = 72.60,
    save_path        = 'cTorques_N6_N8_N12_0_gait_cycle.png'
)