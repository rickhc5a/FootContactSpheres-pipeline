"""
CoP.py
------
Compares experimental vs. simulated center of pressure (CoP) trajectories,
expressed relative to the calcaneus position. Using relative coordinates removes
the forward progression of the foot during the gait cycle, making the AP/ML
excursion patterns directly comparable across configurations.

The CoP is masked when the vertical GRF (Fy) drops below fy_thresh — below
that threshold the CoP signal is dominated by numerical noise.

To switch sphere count: edit `cond` at the top.
To compare specific variants: pass --variants on the command line.

Usage (from the plots/ directory):
    python CoP.py
    python CoP.py --variants 0 1 2
    python CoP.py --fy_thresh 50.0
"""

import os, argparse
import numpy as np
import matplotlib.pyplot as plt
import opensim as osim
from scipy.interpolate import interp1d


cond = "N8"

# ─── Args ─────────────────────────────────────────────────────────────────────
parser = argparse.ArgumentParser()
parser.add_argument('--variants', type=int, nargs='+', default=[1,11])
parser.add_argument('--fy_thresh', type=float, default=30.0,
                    help='Umbral Fy para enmascarar CoP ruidoso (N)')
args = parser.parse_args()

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

# Script vive en main/
INPUT_DIR   = os.path.join(SCRIPT_DIR, '../main/input')
RESULTS_DIR = os.path.join(SCRIPT_DIR, '../results')   # main/results/

T0, TF = 0.2, 1.6

print(f'  SCRIPT_DIR  = {SCRIPT_DIR}')
print(f'  INPUT_DIR   = {INPUT_DIR}')
print(f'  RESULTS_DIR = {RESULTS_DIR}')

BASE_MODEL = os.path.join(INPUT_DIR, '1_scaledH_hammer2010_UL.osim')
IK_FILE    = os.path.join(INPUT_DIR, 'coordinates.mot')
GRF_MOT    = os.path.join(INPUT_DIR, 'grf_original.mot')

# ─── Lector genérico de .sto/.mot ────────────────────────────────────────────

def read_sto(path):
    """Reads an OpenSim .sto or .mot file into a time array and column dict.
    Handles both header formats (column names on last header line vs first data line).
    """
    with open(path) as f:
        lines = f.readlines()
    for i, L in enumerate(lines):
        if 'endheader' in L.lower():
            hdr = i + 1
            break
    names = lines[hdr].strip().split('\t')
    try:
        float(names[0])   # if the first "name" is a number, headers are one line up
        names = lines[hdr-1].strip().split('\t')
        data_start = hdr
    except ValueError:
        data_start = hdr + 1

    data = np.genfromtxt(path, skip_header=data_start, delimiter='\t',
                          filling_values=np.nan)
    if data.ndim == 1:
        data = data.reshape(1, -1)
    cols = {names[j].strip(): data[:, j] for j in range(min(len(names), data.shape[1]))}
    return data[:, 0], cols

# ─── FK helpers ───────────────────────────────────────────────────────────────

def body_pos_from_states(model, states_traj, body_name):
    body = model.getBodySet().get(body_name)
    n = states_traj.getSize()
    px, py, pz = np.zeros(n), np.zeros(n), np.zeros(n)
    for i in range(n):
        s = states_traj.get(i)
        model.realizePosition(s)
        p = body.getPositionInGround(s)
        px[i], py[i], pz[i] = p.get(0), p.get(1), p.get(2)
    return px, py, pz


def get_sim_foot_pos(model_path, solution_path, body_name):
    model = osim.Model(model_path)
    model.initSystem()
    traj = osim.MocoTrajectory(solution_path)
    st = osim.StatesTrajectory.createFromStatesTable(model,
                                                      traj.exportToStatesTable())
    times = np.array([st.get(i).getTime() for i in range(st.getSize())])
    px, py, pz = body_pos_from_states(model, st, body_name)
    return times, px, pz


def get_exp_foot_pos(model_path, ik_path, body_name, t0, tf):
    mp = osim.ModelProcessor(model_path)
    mp.append(osim.ModOpRemoveMuscles())
    model = mp.process()
    model.initSystem()

    tp = osim.TableProcessor(ik_path)
    tp.append(osim.TabOpUseAbsoluteStateNames())
    tp.append(osim.TabOpConvertDegreesToRadians())
    tp.append(osim.TabOpAppendCoupledCoordinateValues())
    tp.append(osim.TabOpAppendCoordinateValueDerivativesAsSpeeds())
    table = tp.process(model)

    st = osim.StatesTrajectory.createFromStatesTable(model, table, True, True, True)
    n = st.getSize()
    times = np.array([st.get(i).getTime() for i in range(n)])

    mask = (times >= t0 - 0.05) & (times <= tf + 0.05)
    idx = np.where(mask)[0]

    body = model.getBodySet().get(body_name)
    px, pz = np.zeros(len(idx)), np.zeros(len(idx))
    for j, i in enumerate(idx):
        s = st.get(int(i))
        model.realizePosition(s)
        p = body.getPositionInGround(s)
        px[j], pz[j] = p.get(0), p.get(2)

    return times[mask], px, pz


def find(cols, patterns):
    for p in patterns:
        for k in cols:
            if p.lower() in k.lower():
                return k
    return None

# ─── MAIN ─────────────────────────────────────────────────────────────────────

colors = {
        0: '#6366f1', 1: '#f59e0b', 2: '#10b981', 3: '#dc2626',
        4: '#8b5cf6', 5: '#06b6d4', 11: '#ec4899'
    }
fig, axes = plt.subplots(2, 2, figsize=(14, 10), sharex=True)

for si, side in enumerate(['r', 'l']):
    label = 'Pie Derecho' if side == 'r' else 'Pie Izquierdo'
    S = 'Right' if side == 'r' else 'Left'
    exp_done = False

    for v in args.variants:
        rdir = os.path.join(RESULTS_DIR, f'{cond}_{v}')
        mf = os.path.join(rdir, 'example3DWalking_torque_driven_tracking_model.osim')
        sf = os.path.join(rdir, 'example3DWalking_torque_driven_tracking_solution.sto')
        gf = os.path.join(rdir, 'example3DWalking_torque_driven_tracking_ground_reactions.sto')

        if not all(os.path.exists(p) for p in [mf, sf, gf]):
            print(f'  [{cond}_{v}] archivos faltantes, saltando...')
            continue

        print(f'  Procesando {cond}_{v} lado={side} ...')

        # ── 1) CoP simulado absoluto ──
        t_grf, c_grf = read_sto(gf)
        fy_k = find(c_grf, [f'ground_force_{side}_vy', f'ground_force_{"1" if side=="r" else "2"}_vy',
                             f'{S}_GRF_ground_force_vy'])
        px_k = find(c_grf, [f'ground_force_{side}_px', f'ground_force_{"1" if side=="r" else "2"}_px',
                             f'{S}_GRF_ground_force_px'])
        pz_k = find(c_grf, [f'ground_force_{side}_pz', f'ground_force_{"1" if side=="r" else "2"}_pz',
                             f'{S}_GRF_ground_force_pz'])

        if None in (fy_k, px_k, pz_k):
            print(f'    ⚠ columnas no encontradas: {list(c_grf.keys())[:8]}...')
            continue

        fy_sim  = c_grf[fy_k]
        cpx_sim = c_grf[px_k]
        cpz_sim = c_grf[pz_k]

        # ── 2) Posición del calcn desde la solución ──
        t_foot, fx_sim, fz_sim = get_sim_foot_pos(mf, sf, f'calcn_{side}')

        fx_i = interp1d(t_foot, fx_sim, fill_value='extrapolate')(t_grf)
        fz_i = interp1d(t_foot, fz_sim, fill_value='extrapolate')(t_grf)

        # Subtract calcaneus position to get CoP relative to the foot,
        # not the lab frame. This removes the forward walking progression.
        cop_rx = cpx_sim - fx_i
        cop_rz = cpz_sim - fz_i

        # Mask out swing phase — CoP is undefined when the foot is in the air.
        low = np.abs(fy_sim) < args.fy_thresh
        cop_rx[low] = np.nan
        cop_rz[low] = np.nan

        axes[0, si].plot(t_grf, cop_rx, color=colors[v], lw=1.5, label=f'{cond}_{v}')
        axes[1, si].plot(t_grf, cop_rz, color=colors[v], lw=1.5, label=f'{cond}_{v}')

        # ── 4) CoP experimental (una sola vez) ──
        if not exp_done:
            t_exp, c_exp = read_sto(GRF_MOT)
            fy_ek = find(c_exp, [f'{S}_GRF_ground_force_vy', f'ground_force_{side}_vy',
                                  f'{S.lower()}_ground_force_vy'])
            px_ek = find(c_exp, [f'{S}_GRF_ground_force_px', f'ground_force_{side}_px'])
            pz_ek = find(c_exp, [f'{S}_GRF_ground_force_pz', f'ground_force_{side}_pz'])

            if None not in (fy_ek, px_ek, pz_ek):
                fy_e  = c_exp[fy_ek]
                cpx_e = c_exp[px_ek]
                cpz_e = c_exp[pz_ek]

                t_fexp, fx_exp, fz_exp = get_exp_foot_pos(
                    BASE_MODEL, IK_FILE, f'calcn_{side}', T0, TF)

                mask_t = (t_exp >= T0) & (t_exp <= TF)
                t_e = t_exp[mask_t]
                fx_ei = interp1d(t_fexp, fx_exp, fill_value='extrapolate')(t_e)
                fz_ei = interp1d(t_fexp, fz_exp, fill_value='extrapolate')(t_e)

                cop_rex = cpx_e[mask_t] - fx_ei
                cop_rez = cpz_e[mask_t] - fz_ei

                low_e = np.abs(fy_e[mask_t]) < args.fy_thresh
                cop_rex[low_e] = np.nan
                cop_rez[low_e] = np.nan

                axes[0, si].plot(t_e, cop_rex, 'k--', lw=2, label='Experimental')
                axes[1, si].plot(t_e, cop_rez, 'k--', lw=2, label='Experimental')
                exp_done = True
            else:
                print(f'    ⚠ columnas exp no encontradas: {list(c_exp.keys())[:8]}')

    axes[0, si].set_title(label, fontsize=13, fontweight='bold')
    axes[0, si].set_ylabel('CoP AP (X) relativo al calcáneo [m]')
    axes[1, si].set_ylabel('CoP ML (Z) relativo al calcáneo [m]')
    axes[1, si].set_xlabel('Tiempo (s)')
    axes[0, si].legend(fontsize=8, loc='best')
    for ax in [axes[0, si], axes[1, si]]:
        ax.grid(True, alpha=0.3)
        ax.axhline(0, color='gray', lw=0.5, ls=':')

fig.suptitle(f'CoP Relativo al Calcáneo {cond}\n'
             f'(enmascarado |Fy| < {args.fy_thresh} N)',
             fontsize=14, fontweight='bold')
plt.tight_layout()
out = os.path.join(SCRIPT_DIR, f'CoP_relativo_{cond}_grados.png')
plt.savefig(out, dpi=300, bbox_inches='tight')
print(f'\n  → {out}')
plt.show()