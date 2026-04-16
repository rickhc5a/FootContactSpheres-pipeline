"""
cop_0.py
--------
Cross-N comparison of center of pressure trajectories (right foot only),
overlaying N=6, N=8, and N=12 at angle 0. AP displacement is in cm,
ML displacement is in mm — different units because ML excursion is much smaller.

CoP is expressed relative to the calcaneus, masking swing phase below fy_thresh.

To compare different models: pass --models on the command line.

Run from the plots/ directory:
    python cop_0.py
    python cop_0.py --models N6_0 N8_0
    python cop_0.py --fy_thresh 50.0
"""

import os, argparse
import numpy as np
import matplotlib.pyplot as plt
import opensim as osim
from scipy.interpolate import interp1d

plt.rcParams['font.family'] = 'sans-serif'
plt.rcParams['font.sans-serif'] = ['Roboto', 'Arial', 'Helvetica']
plt.rcParams['mathtext.fontset'] = 'stixsans'

parser = argparse.ArgumentParser()
parser.add_argument('--models', type=str, nargs='+', default=['N6_0', 'N8_0', 'N12_0'],
                    help='Result folder names to compare')
parser.add_argument('--fy_thresh', type=float, default=30.0,
                    help='Vertical GRF threshold below which CoP is masked (N)')
args, _ = parser.parse_known_args()

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
INPUT_DIR   = os.path.join(SCRIPT_DIR, '../main/input')
RESULTS_DIR = os.path.join(SCRIPT_DIR, '../results')

T_START = 0.57
T_END = 1.60

BASE_MODEL = os.path.join(INPUT_DIR, '1_scaledH_hammer2010_UL.osim')
IK_FILE    = os.path.join(INPUT_DIR, 'coordinates.mot')
GRF_MOT    = os.path.join(INPUT_DIR, 'grf_original.mot')

COLORS_M = {
    'N6_0': '#6366f1',  # Indigo
    'N8_0': '#10b981',  # Verde
    'N12_0': '#dc2626'  # Rojo
}
COLOR_ID = '#1e293b'

# ─── Lector genérico de .sto/.mot ────────────────────────────────────────────
def read_sto(path):
    with open(path) as f:
        lines = f.readlines()
    for i, L in enumerate(lines):
        if 'endheader' in L.lower():
            hdr = i + 1
            break
    names = lines[hdr].strip().split('\t')
    try:
        float(names[0])
        names = lines[hdr-1].strip().split('\t')
        data_start = hdr
    except ValueError:
        data_start = hdr + 1

    data = np.genfromtxt(path, skip_header=data_start, delimiter='\t', filling_values=np.nan)
    if data.ndim == 1: data = data.reshape(1, -1)
    cols = {names[j].strip(): data[:, j] for j in range(min(len(names), data.shape[1]))}
    return data[:, 0], cols

# ─── FK helpers ───────────────────────────────────────────────────────────────
def get_sim_foot_pos(model_path, solution_path, body_name):
    model = osim.Model(model_path)
    model.initSystem()
    traj = osim.MocoTrajectory(solution_path)
    st = osim.StatesTrajectory.createFromStatesTable(model, traj.exportToStatesTable())
    times = np.array([st.get(i).getTime() for i in range(st.getSize())])
    body = model.getBodySet().get(body_name)
    n = st.getSize()
    px, pz = np.zeros(n), np.zeros(n)
    for i in range(n):
        s = st.get(i); model.realizePosition(s)
        p = body.getPositionInGround(s)
        px[i], pz[i] = p.get(0), p.get(2)
    return times, px, pz

def get_exp_foot_pos(model_path, ik_path, body_name, t0, tf):
    mp = osim.ModelProcessor(model_path)
    mp.append(osim.ModOpRemoveMuscles())
    model = mp.process(); model.initSystem()
    tp = osim.TableProcessor(ik_path)
    tp.append(osim.TabOpUseAbsoluteStateNames())
    tp.append(osim.TabOpConvertDegreesToRadians())
    tp.append(osim.TabOpAppendCoupledCoordinateValues())
    tp.append(osim.TabOpAppendCoordinateValueDerivativesAsSpeeds())
    table = tp.process(model)
    st = osim.StatesTrajectory.createFromStatesTable(model, table, True, True, True)
    times = np.array([st.get(i).getTime() for i in range(st.getSize())])
    mask = (times >= t0 - 0.05) & (times <= tf + 0.05)
    idx = np.where(mask)[0]
    body = model.getBodySet().get(body_name)
    px, pz = np.zeros(len(idx)), np.zeros(len(idx))
    for j, i in enumerate(idx):
        s = st.get(int(i)); model.realizePosition(s)
        p = body.getPositionInGround(s)
        px[j], pz[j] = p.get(0), p.get(2)
    return times[mask], px, pz

def find(cols, patterns):
    for p in patterns:
        for k in cols:
            if p.lower() in k.lower(): return k
    return None

# ─── MAIN ─────────────────────────────────────────────────────────────────────

# Configuración: 1 fila, 2 columnas (AP y ML)
fig, axes = plt.subplots(1, 2, figsize=(16, 6))

side = 'r'
side_name = 'Right leg'
S = 'Right'
exp_done = False

for model_name in args.models:
    rdir = os.path.join(RESULTS_DIR, model_name)
    mf = os.path.join(rdir, 'example3DWalking_torque_driven_tracking_model.osim')
    sf = os.path.join(rdir, 'example3DWalking_torque_driven_tracking_solution.sto')
    gf = os.path.join(rdir, 'example3DWalking_torque_driven_tracking_ground_reactions.sto')

    if not all(os.path.exists(p) for p in [mf, sf, gf]): continue

    c_color = COLORS_M.get(model_name, '#000000')

    # CoP simulado
    t_grf, c_grf = read_sto(gf)
    fy_k = find(c_grf, [f'ground_force_{side}_vy', f'{S}_GRF_ground_force_vy'])
    px_k = find(c_grf, [f'ground_force_{side}_px', f'{S}_GRF_ground_force_px'])
    pz_k = find(c_grf, [f'ground_force_{side}_pz', f'{S}_GRF_ground_force_pz'])

    if None in (fy_k, px_k, pz_k): continue

    t_foot, fx_sim, fz_sim = get_sim_foot_pos(mf, sf, f'calcn_{side}')
    fx_i = interp1d(t_foot, fx_sim, fill_value='extrapolate')(t_grf)
    fz_i = interp1d(t_foot, fz_sim, fill_value='extrapolate')(t_grf)

    cop_rx = (c_grf[px_k] - fx_i) * 100
    cop_rz = (c_grf[pz_k] - fz_i) * 1000
    
    low = np.abs(c_grf[fy_k]) < args.fy_thresh
    cop_rx[low], cop_rz[low] = np.nan, np.nan

    mask_sim = (t_grf >= T_START) & (t_grf <= T_END)
    gc_sim = (t_grf[mask_sim] - T_START) / (T_END - T_START) * 100

    # Plot simulaciones (limpiando nombre)
    axes[0].plot(gc_sim, cop_rx[mask_sim], color=c_color, lw=2, zorder=4, label=model_name.replace('_0', ''))
    axes[1].plot(gc_sim, cop_rz[mask_sim], color=c_color, lw=2, zorder=4)

    # CoP experimental (solo una vez)
    if not exp_done:
        t_exp, c_exp = read_sto(GRF_MOT)
        fy_ek = find(c_exp, [f'{S}_GRF_ground_force_vy', f'ground_force_{side}_vy'])
        px_ek = find(c_exp, [f'{S}_GRF_ground_force_px', f'ground_force_{side}_px'])
        pz_ek = find(c_exp, [f'{S}_GRF_ground_force_pz', f'ground_force_{side}_pz'])

        if None not in (fy_ek, px_ek, pz_ek):
            t_fexp, fx_exp, fz_exp = get_exp_foot_pos(BASE_MODEL, IK_FILE, f'calcn_{side}', T_START, T_END)
            mask_t = (t_exp >= T_START) & (t_exp <= T_END)
            t_e = t_exp[mask_t]
            gc_e = (t_e - T_START) / (T_END - T_START) * 100
            
            fx_ei = interp1d(t_fexp, fx_exp, fill_value='extrapolate')(t_e)
            fz_ei = interp1d(t_fexp, fz_exp, fill_value='extrapolate')(t_e)

            cop_rex = (c_exp[px_ek][mask_t] - fx_ei) * 100
            cop_rez = (c_exp[pz_ek][mask_t] - fz_ei) * 1000
            
            low_e = np.abs(c_exp[fy_ek][mask_t]) < args.fy_thresh
            cop_rex[low_e], cop_rez[low_e] = np.nan, np.nan

            axes[0].plot(gc_e, cop_rex, color=COLOR_ID, ls='--', lw=2.5, zorder=3, alpha=0.8, label='Experimental')
            axes[1].plot(gc_e, cop_rez, color=COLOR_ID, ls='--', lw=2.5, zorder=3, alpha=0.8)
            exp_done = True

# ============================================================
# ESTÉTICA FINAL
# ============================================================
titles = ['Right leg AP', 'Right leg ML']
y_labels = ['Relative CoP AP (cm)', 'Relative CoP ML (mm)']

for i in range(2):
    ax = axes[i]
    ax.axhline(0, color='#9ca3af', linestyle='--', linewidth=1.2, zorder=1, alpha=0.7)
    ax.axvline(63, color='#9ca3af', linestyle=(0, (5, 5)), linewidth=1.2, zorder=1, alpha=0.7)
    ax.set_xlim(0, 100)
    ax.set_xticks([0, 50, 63, 100])
    ax.set_xticklabels(['0%', '50%', 'Toe off', '100%'], fontsize=11)
    ax.set_xlabel('Gait Cycle (%)', fontsize=12)
    ax.set_ylabel(y_labels[i], fontsize=12, labelpad=15)
    ax.set_title(titles[i], loc='left', fontsize=14, fontweight='normal', pad=10)
    
    # Formatear ticks Y
    ticks = ax.get_yticks()
    ax.set_yticks(ticks)
    ax.set_yticklabels([f"{t:g}" for t in ticks])
    
    ax.spines['top'].set_visible(False)
    ax.spines['right'].set_visible(False)

# LEYENDA GLOBAL
handles, labels = axes[0].get_legend_handles_labels()
fig.legend(handles, labels, loc='center left', bbox_to_anchor=(0.92, 0.5), 
           fontsize=14, frameon=False, title="Simulations", title_fontsize=15)

plt.tight_layout(rect=[0, 0, 0.9, 1])
out = os.path.join(RESULTS_DIR, 'cCoP_Right_Row.png')
plt.savefig(out, dpi=300, bbox_inches='tight')
print(f'\n → {out}')
plt.show()