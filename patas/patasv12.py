"""
patasv12.py
-----------
Generates foot-ground contact sphere configurations for OpenSim, sweeping over
wedge angles (0–8°) for a given number of spheres per foot.

For each combination of N spheres × wedge angle, it creates a folder N{n}_{angle}/
containing:
    contactGeometrySet_{n}_{angle}.xml  — sphere positions in calcn/toes body frame
    contactForceSet_{n}_{angle}.xml     — Hertz stiffness, dissipation, friction
    foot_spheres_N{n}_{angle}.png       — plantar view showing sphere placement
    1_scaledH_hammer2010_UL_contact*.osim — model with contacts injected (optional)

Sphere placement strategy:
    N=6, 8, 12 — manually tuned positions based on anatomy (hardcoded below)
    N=10       — K-means clustering on the plantar surface point cloud

The wedge angle tilts spheres forward along the AP axis, simulating different
assumptions about the foot's inclination during early stance. Angle 0° means
all sphere centers sit at the same height as the lowest point of the bone mesh.

Usage (from the patas/ directory):
    python patasv12.py 8                        # N=8, all angles 1–8°
    python patasv12.py 12 --angles 0 1 2 3      # N=12, angles 0–3°
    python patasv12.py 6 --method matematica    # use van Bijlert formula instead of Falisse scaling
"""

import os, sys, argparse
os.environ["OMP_NUM_THREADS"] = "1"

import vtk
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.colors as mcolors
from matplotlib.patches import PathPatch, Circle
from matplotlib.path import Path as MplPath
from sklearn.cluster import KMeans
from scipy.spatial import Delaunay
from scipy.stats import gaussian_kde
import opensim as osim

# ══════════════════════════════════════════════
# 0. ARGUMENTOS
# ══════════════════════════════════════════════
parser = argparse.ArgumentParser(description="Genera esferas de contacto para modelo OpenSim (sweep de ángulos).")
parser.add_argument("n_spheres", type=int, default=10, nargs="?",
                    help="Numero de esferas por pie (min 3, default 10)")
parser.add_argument("--method", type=str, default="falisse",
                    choices=["falisse", "matematica"],
                    help="Metodo de parametros de contacto")
parser.add_argument("--angles", type=int, nargs="+", default=list(range(1, 9)),
                    help="Lista de ángulos de cuña en grados (default: 1 2 3 4 5 6 7 8)")
args = parser.parse_args()

N_SPHERES = max(3, args.n_spheres)
METHOD    = args.method
ANGLES    = args.angles

MAX_RADIUS = 0.032   # N=6 sphere radius
MIN_RADIUS = 0.020   # N=12 sphere radius (smaller to fit more spheres without overlap)
ALPHA      = 0.04    # alpha-shape parameter — smaller = tighter boundary around the foot
M_BODY     = 72.6    # subject body mass (kg)

# Anatomical zone boundaries (meters, calcn frame, anterior = +X).
# These divide the plantar surface into heel, arch, and toe regions.
X_HEEL_END   = 0.06
X_TOES_START = 0.179

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
OSIM_IN    = os.path.join(SCRIPT_DIR, "1_scaledH_hammer2010_UL.osim")

# ══════════════════════════════════════════════
# 1. CARGA DE GEOMETRIA (una sola vez)
# ══════════════════════════════════════════════
def load_vtp(path, scale_factors):
    abs_path = os.path.join(SCRIPT_DIR, path)
    reader = vtk.vtkXMLPolyDataReader()
    reader.SetFileName(abs_path)
    reader.Update()
    output = reader.GetOutput()
    if output is None or output.GetPoints() is None:
        raise FileNotFoundError(f"Could not load VTP file at {abs_path}.")
    pts = output.GetPoints()
    points = np.array([pts.GetPoint(i) for i in range(pts.GetNumberOfPoints())])
    return points * np.array(scale_factors)

# Scale factors match the OpenSim model's scaling for this subject.
# Taken directly from the ScaleSet applied to the Hammer2010 template.
scales     = np.array([1.099703478852327, 1.1268172390232305, 0.82221575850182149])
# mtp_offset is the calcaneus→toes translation in the model (meters).
# Adding it brings the toes mesh into the same coordinate frame as the calcaneus.
mtp_offset = np.array([0.19662698201879605, -0.0022536344780464609, 0.00088799301918196722])

foot_pts = load_vtp("Geometry/foot.vtp",   scales)
toes_pts = load_vtp("Geometry/bofoot.vtp", scales) + mtp_offset
all_pts  = np.vstack((foot_pts, toes_pts))
all_2d   = all_pts[:, [0, 2]]   # plantar view: X = AP direction, Z = ML direction

# Y_BOTTOM is the lowest point of the bone geometry (the plantar surface).
# We use the 2nd percentile rather than min() to ignore stray vertices at
# the mesh edges, which would push spheres too low.
min_y_calcn = np.percentile(foot_pts[:, 1], 2)
min_y_toes  = np.percentile(toes_pts[:, 1] - mtp_offset[1], 2)
Y_BOTTOM    = min(min_y_calcn, min_y_toes)

print(f"DEBUG: Suelo detectado en Y = {Y_BOTTOM:.6f} m (Calcn: {min_y_calcn:.6f}, Toes: {min_y_toes:.6f})")

# Sphere radius decreases with N to avoid overlaps on the plantar surface.
# These values were chosen so adjacent spheres just touch at the boundary.
if N_SPHERES == 6:    r = 0.032
elif N_SPHERES == 8:  r = 0.028
elif N_SPHERES == 10: r = 0.024
elif N_SPHERES == 12: r = 0.020
else: r = max(MIN_RADIUS, min(MAX_RADIUS, MAX_RADIUS * (6.0 / N_SPHERES) ** 0.25))

# ══════════════════════════════════════════════
# 2. ALPHA-SHAPE (una sola vez)
# ══════════════════════════════════════════════
def alpha_shape_edges(pts2d, alpha):
    tri = Delaunay(pts2d)
    edges = set()
    for simplex in tri.simplices:
        pa, pb, pc = pts2d[simplex]
        ax, ay = pb-pa; bx, by = pc-pa
        D = 2*(ax*by - ay*bx)
        if abs(D) < 1e-10: continue
        ux = (by*(ax*ax+ay*ay) - ay*(bx*bx+by*by)) / D
        uy = (ax*(bx*bx+by*by) - bx*(ax*ax+ay*ay)) / D
        if np.sqrt(ux*ux+uy*uy) < alpha:
            for i, j in [(0,1),(1,2),(0,2)]:
                e = tuple(sorted((simplex[i], simplex[j])))
                edges ^= {e}
    return edges

def edges_to_polygon(edges, pts2d):
    adj = {}
    for a, b in edges:
        adj.setdefault(a,[]).append(b)
        adj.setdefault(b,[]).append(a)
    start = next(iter(adj))
    poly, prev, cur = [start], None, start
    while True:
        nbrs = [n for n in adj[cur] if n != prev]
        if not nbrs or nbrs[0] == start: break
        poly.append(nbrs[0]); prev, cur = cur, nbrs[0]
    return pts2d[poly]

sil_pts   = edges_to_polygon(alpha_shape_edges(all_2d, ALPHA), all_2d)
sil_codes = [MplPath.MOVETO] + [MplPath.LINETO]*(len(sil_pts)-1) + [MplPath.CLOSEPOLY]
sil_verts = np.vstack([sil_pts, sil_pts[0]])
sil_path  = MplPath(sil_verts, sil_codes)
interior_2d = all_2d[sil_path.contains_points(all_2d)]

# ══════════════════════════════════════════════
# 3. ZONAS ANATOMICAS Y DISTRIBUCION (una sola vez)
# ══════════════════════════════════════════════
ZONE_NAMES = ['Heel', 'Arch', 'Toes']
ZONE_BODY = {'Heel': 'calcn', 'Arch': 'calcn', 'Toes': 'toes'}

def get_zone(x):
    if x <= X_HEEL_END: return 'Heel'
    elif x < X_TOES_START: return 'Arch'
    else: return 'Toes'

def sphere_label(x, z):
    zone = get_zone(x)
    sub = "Lateral" if z > 0.005 else ("Medial" if z < -0.005 else "Center")
    return zone, sub

def get_zone_pts(pts2d, zone):
    if zone == 'Heel': mask = pts2d[:, 0] <= X_HEEL_END
    elif zone == 'Arch': mask = (pts2d[:, 0] > X_HEEL_END) & (pts2d[:, 0] < X_TOES_START)
    else: mask = pts2d[:, 0] >= X_TOES_START
    return pts2d[mask]

def compute_zone_counts(n):
    if n == 10: return {'Heel': 1, 'Arch': 5, 'Toes': 4}
    elif n == 12: return {'Heel': 1, 'Arch': 6, 'Toes': 5}
    else:
        remaining = n - 1
        arch_count = int(np.ceil(remaining * 0.55))
        return {'Heel': 1, 'Arch': arch_count, 'Toes': remaining - arch_count}

def snap_to_interior(pt, pts2d, path):
    if path.contains_point(pt): return pt
    return pts2d[np.linalg.norm(pts2d - pt, axis=1).argmin()]

def place_spheres_kmeans_per_zone(pts_2d, path, n):
    counts = compute_zone_counts(n)
    centers = []
    for zname in ZONE_NAMES:
        nz = counts[zname]
        if nz == 0: continue
        zone_pts = get_zone_pts(pts_2d, zname)
        if len(zone_pts) < nz: zone_pts = pts_2d
        if zname == 'Heel':
            # The heel sphere goes in the posterior 40% of the heel region,
            # centered in ML. This avoids placing it too far forward (arch).
            x_p40 = np.percentile(zone_pts[:, 0], 40)
            posterior_pts = zone_pts[zone_pts[:, 0] <= x_p40]
            if len(posterior_pts) == 0: posterior_pts = zone_pts
            heel_pos = np.array([np.mean(posterior_pts[:, 0]), np.mean(posterior_pts[:, 1])])
            centers.append(snap_to_interior(heel_pos, zone_pts, path))
        else:
            # Seeds are spaced along AP strips and alternated lateral/medial.
            # Without this, K-means tends to cluster all centers near the centroid.
            x_lo, x_hi = zone_pts[:,0].min(), zone_pts[:,0].max()
            xs = np.linspace(x_lo + 0.005, x_hi - 0.005, nz)
            seeds = []
            for i, xi in enumerate(xs):
                sub = zone_pts[np.abs(zone_pts[:,0] - xi) < 0.015]
                if len(sub) == 0: sub = zone_pts
                pt = sub[np.argmax(sub[:,1])] if i % 2 == 0 else sub[np.argmin(sub[:,1])]
                seeds.append(pt)
            km = KMeans(n_clusters=nz, n_init=1, init=np.array(seeds), random_state=42, max_iter=500)
            km.fit(zone_pts)
            for c in km.cluster_centers_:
                centers.append(snap_to_interior(c, zone_pts, path))
    return np.array(centers)

# Hardcoded positions for N=6, 8, 12 — these were tuned manually to match
# published sphere placements (Falisse 2022) and anatomical landmarks.
# K-means is only used as fallback for other N values.
if N_SPHERES == 6:
    special_data_original = [
        (-0.005, -0.005,  "heel_r",            "calcn_r"),
        (0.055,  -0.005, "lateralRearfoot_r", "calcn_r"),
        (0.12,   -0.005, "lateralMidfoot_r",  "calcn_r"),
        (0.015,   0.035, "lateralToe_r",      "toes_r"),
        (0.05,   -0.015, "medialToe_r",       "toes_r"),
        (0.17,   -0.005, "medialMidfoot_r",   "calcn_r")
    ]
elif N_SPHERES == 8:
    # Coordenadas definidas para el PIE DERECHO (Z invertido respecto al input original del pie izquierdo)
    # Se aplicó corrección para convertir coordenadas globales de los dedos (0.20 y 0.225) a locales restando mtp_offset[0]
    special_data_original = [
        (-0.005, -0.005, "Center_Heel_r",   "calcn_r"),
        (0.035,   0.009,  "Lateral_Arch_r",  "calcn_r"),
        (0.042,   -0.018, "MedialArch_r",    "calcn_r"),
        (0.11,   0.02, "LateralArch_2_r", "calcn_r"),
        (0.12,   -0.0, "MedialArch_2_r",  "calcn_r"),
        (0.13 , -0.02, "LateralToes_r",   "calcn_r"),
        (0.19 - mtp_offset[0],  0.025,   "MedialToes_r",    "toes_r"),
        (0.21 - mtp_offset[0], -0.01,  "LateralToes_2_r", "toes_r")  # Corregido typo de Z=-0.2 a 0.02
    ]

elif N_SPHERES == 12:
    # Coordenadas proporcionadas para 12 esferas
    special_data_original = [
        (0.002, -0.005, "CenterHeel_r",    "calcn_r"),
        (0.04,   0.007,  "LateralHeel_r", "calcn_r"),
        (0.037,   -0.016, "MedialHeel_r",   "calcn_r"),
        (0.10,   0.02, "LateralArch_r",  "calcn_r"),
        (0.11,   -0.0, "MedialArch_r",   "calcn_r"),
        (0.12,   -0.02, "LateralArch_2_r",  "calcn_r"),
        (0.16,   -0.0, "MedialArch_2_r",   "calcn_r"),
        (0.19  - mtp_offset[0],  0.025, "LateralToes_r", "toes_r"),
        (0.20  - mtp_offset[0],  0.01,  "MedialToes_r", "toes_r"),
        (0.21 - mtp_offset[0],   -0.015, "LateralToes_2_r", "toes_r"),
        (0.25  - mtp_offset[0],   0.013, "LateralToes_3_r", "toes_r"),
        (0.26  - mtp_offset[0],   -0.012, "MedialToes_2_r", "toes_r")
    ]



if special_data_original is not None:
    centers = []
    for lx, lz, name, body in special_data_original:
        gx = lx + mtp_offset[0] if "toes" in body else lx
        gz = lz + mtp_offset[2] if "toes" in body else lz
        centers.append([gx, gz])
    centers = np.array(centers)
else:
    centers = place_spheres_kmeans_per_zone(all_2d, sil_path, N_SPHERES)

# --- Correcciones manuales (solo si no se hardcodeó) ---
MANUAL_CORRECTIONS_10 = [
    (np.array([0.015, 0.00]),   np.array([0.01, 0.00])),
    (np.array([0.25, 0.0]),     np.array([0.27, -0.01])),
]

corrections = []
if N_SPHERES == 10: corrections = MANUAL_CORRECTIONS_10

if corrections:
    used = set()
    for approx, target in corrections:
        dists = np.linalg.norm(centers - approx, axis=1)
        for idx in np.argsort(dists):
            if idx not in used:
                print(f"  Correccion N={N_SPHERES}: ({centers[idx][0]*100:.1f}, {centers[idx][1]*100:.1f}) → ({target[0]*100:.1f}, {target[1]*100:.1f}) cm")
                centers[idx] = target
                used.add(idx)
                break

# Ordenar centros por X
sort_idx = np.argsort(centers[:, 0])
centers  = centers[sort_idx]

if N_SPHERES in [6, 8]:
    special_data_original = [special_data_original[i] for i in sort_idx]

# ══════════════════════════════════════════════
# 4. PARAMETROS DE CONTACTO (una sola vez)
# ══════════════════════════════════════════════
def contact_params_falisse(M_b, R_b, n_b):
    """
    Scales contact parameters from the Falisse 2022 reference configuration
    (62 kg subject, N=6, R=0.032 m) to the current subject and sphere size.
    Use this method when you want results comparable to the Falisse dataset.
    """
    M_a, R_a, n_a = 62.0, 0.032, 6   # reference values (Falisse 2022)
    E1_a = 1.0e6; alpha_a = 2.0
    bd_a = 300.0; bv_a = 50.0
    return dict(
        stiffness               = (M_b/M_a) * (n_a/n_b) * ((R_a/R_b)**2) * E1_a,
        dissipation             = alpha_a * ((R_a/R_b)**0.5),
        static_friction         = 0.8,
        dynamic_friction        = 0.8,
        viscous_friction        = 0.5,
        transition_velocity     = 0.2,
        constant_contact_force  = (R_b * 0.05)**2,
        hertz_smoothing         = bd_a * (R_a / R_b),
        hunt_crossley_smoothing = bv_a * ((R_a / R_b)**0.5),
    )

def contact_params_matematica(M, R, n_spheres_per_foot, gamma=1.2):
    """
    Derives contact parameters analytically from body mass and sphere radius,
    following the van Bijlert 2025 method. Use this for a physics-based derivation
    rather than scaling from a reference subject.
    """
    x_hat  = 0.16
    e_star = (3 * M * 9.81 * gamma) / (4 * (R**2) * (x_hat**1.5) * n_spheres_per_foot)
    alpha  = 2.0 * ((0.032 / R)**0.5)
    return dict(
        stiffness               = e_star * (2**1.5),
        dissipation             = alpha,
        static_friction         = 0.8,
        dynamic_friction        = 0.8,
        viscous_friction        = 0.5,
        transition_velocity     = 0.2,
        constant_contact_force  = (R * 0.05)**2,
        hertz_smoothing         = 10.0 / R,
        hunt_crossley_smoothing = 9.0 / (R**0.5),
    )

params = contact_params_falisse(M_BODY, r, N_SPHERES) if METHOD == "falisse" else contact_params_matematica(M_BODY, r, N_SPHERES)

# ══════════════════════════════════════════════
# Funciones auxiliares para generación XML/OSIM
# ══════════════════════════════════════════════
INDENT = "            "

def appearance_block():
    return (f"{INDENT}    <Appearance>\n"
            f"{INDENT}        <visible>true</visible>\n"
            f"{INDENT}        <color>0 1 1</color>\n"
            f"{INDENT}        <SurfaceProperties>\n"
            f"{INDENT}            <representation>2</representation>\n"
            f"{INDENT}        </SurfaceProperties>\n"
            f"{INDENT}    </Appearance>\n")

def sphere_block(name, body, loc, radius):
    x, y, z = loc
    return (f"{INDENT}<ContactSphere name=\"{name}\">\n"
            f"{INDENT}    <socket_frame>/bodyset/{body}</socket_frame>\n"
            f"{INDENT}    <location>{x:.10g} {y:.10g} {z:.10g}</location>\n"
            + appearance_block() +
            f"{INDENT}    <radius>{radius:.15g}</radius>\n"
            f"{INDENT}</ContactSphere>")

def force_block(name, sphere_name, params):
    return (f"\t\t\t<SmoothSphereHalfSpaceForce name=\"contact_{name}\">\n"
            f"\t\t\t\t<socket_sphere>/contactgeometryset/{sphere_name}</socket_sphere>\n"
            f"\t\t\t\t<socket_half_space>/contactgeometryset/floor</socket_half_space>\n"
            f"\t\t\t\t<stiffness>{params['stiffness']:.10g}</stiffness>\n"
            f"\t\t\t\t<dissipation>{params['dissipation']:.10g}</dissipation>\n"
            f"\t\t\t\t<static_friction>{params['static_friction']:.10g}</static_friction>\n"
            f"\t\t\t\t<dynamic_friction>{params['dynamic_friction']:.10g}</dynamic_friction>\n"
            f"\t\t\t\t<viscous_friction>{params['viscous_friction']:.10g}</viscous_friction>\n"
            f"\t\t\t\t<transition_velocity>{params['transition_velocity']:.10g}</transition_velocity>\n"
            f"\t\t\t\t<hertz_smoothing>{params['hertz_smoothing']:.10g}</hertz_smoothing>\n"
            f"\t\t\t\t<hunt_crossley_smoothing>{params['hunt_crossley_smoothing']:.10g}</hunt_crossley_smoothing>\n"
            f"\t\t\t</SmoothSphereHalfSpaceForce>")

# ══════════════════════════════════════════════
# 5. LOOP PRINCIPAL: ITERAR SOBRE ANGULOS
# ══════════════════════════════════════════════
# Pre-calcular datos de visualización (no dependen del ángulo)
sole_2d = all_2d[all_pts[:, 1] < np.percentile(all_pts[:, 1], 15)]
kde     = gaussian_kde(sole_2d.T, bw_method=0.15)
pad = 0.012
gx  = np.linspace(all_2d[:,0].min()-pad, all_2d[:,0].max()+pad, 350)
gz  = np.linspace(all_2d[:,1].min()-pad, all_2d[:,1].max()+pad, 350)
GX, GZ   = np.meshgrid(gx, gz)
grid_pts = np.vstack([GX.ravel(), GZ.ravel()]).T
Z_kde    = kde(grid_pts.T).reshape(GX.shape)
Z_kde_masked = Z_kde.copy()
Z_kde_masked[~sil_path.contains_points(grid_pts).reshape(GX.shape)] = np.nan
pressure_cmap = mcolors.LinearSegmentedColormap.from_list(
    "pressure", [(1,1,1,0),(1,0.95,0.5,0.5),(1,0.45,0.05,0.8),(0.55,0.02,0.02,1.0)])

print(f"\n{'#'*60}")
print(f"  SWEEP: N={N_SPHERES} | r={r*100:.3f} cm | método={METHOD}")
print(f"  Ángulos: {ANGLES}")
print(f"{'#'*60}\n")

for angulo_deg in ANGLES:
    angulo_cuña_rad = np.deg2rad(float(angulo_deg))
    
    # ── Tag para archivos ──
    tag = f"{N_SPHERES}_{angulo_deg}"
    
    # ── Crear carpeta ──
    out_dir = os.path.join(SCRIPT_DIR, f"N{tag}")
    os.makedirs(out_dir, exist_ok=True)
    
    print(f"\n{'='*55}")
    print(f" Ángulo = {angulo_deg}°  |  N={N_SPHERES}  |  r={r*100:.3f} cm")
    print(f" Carpeta: {out_dir}")
    print(f"{'='*55}")
    
    # ── Calcular sphere_info para este ángulo ──
    name_count  = {}
    sphere_info = []
    
    for i, c in enumerate(centers):
        x, z = c
        
        if N_SPHERES in [6, 8]:
            full_name_r = special_data_original[i][2]
            body_r      = special_data_original[i][3]
            name_r = full_name_r
            name_l = full_name_r.replace('_r', '_l')
            body_l = body_r.replace('_r', '_l')
            is_toes = "toes" in body_r
        else:
            zone, sub = sphere_label(x, z)
            base = f"{sub}{zone}"
            name_count[base] = name_count.get(base, 0) + 1
            suffix = f"_{name_count[base]}" if name_count[base] > 1 else ""
            name_r, name_l = f"{base}{suffix}_r", f"{base}{suffix}_l"
            body_r, body_l = f"{ZONE_BODY[zone]}_r", f"{ZONE_BODY[zone]}_l"
            is_toes = ZONE_BODY[zone] == 'toes'
        
        if is_toes:
            lx = x - mtp_offset[0]
            lz = z - mtp_offset[2]
            x_inclinacion = x
        else:
            lx = x
            lz = z
            x_inclinacion = x
        
        # Wedge: rotate the foot around the heel so the toe end drops by delta_y.
        # X_TOES_START is the reference AP position; posterior spheres (small x)
        # are raised, anterior spheres are lowered. At angle 0° all spheres are flat.
        delta_y = (X_TOES_START - x_inclinacion) * np.tan(angulo_cuña_rad)
        ly = Y_BOTTOM + (r - 0.020) - delta_y
        
        sphere_info.append((name_r, name_l, body_r, body_l, (lx, ly, lz), (lx, ly, -lz)))
    
    # ── 6.1 GeometrySet XML ──
    xml_geom_out = os.path.join(out_dir, f"contactGeometrySet_{tag}.xml")
    geom_lines = ['<?xml version="1.0" encoding="UTF-8" ?>',
                  '<OpenSimDocument Version="40600">',
                  '\t<ContactGeometrySet name="contactgeometryset">',
                  '\t\t<objects>',
                  f"{INDENT}<ContactHalfSpace name=\"floor\">\n"
                  f"{INDENT}    <socket_frame>/ground</socket_frame>\n"
                  f"{INDENT}    <orientation>0 0 -1.5707963267948966</orientation>\n"
                  + appearance_block() +
                  f"{INDENT}</ContactHalfSpace>"]
    
    for info in sphere_info:
        geom_lines.append(sphere_block(info[0], info[2], info[4], r))
    for info in sphere_info:
        geom_lines.append(sphere_block(info[1], info[3], info[5], r))
    
    geom_lines.extend(['\t\t</objects>', '\t\t<groups />', '\t</ContactGeometrySet>', '</OpenSimDocument>'])
    
    with open(xml_geom_out, "w", encoding="utf-8") as f:
        f.write('\n'.join(geom_lines))
    print(f"  ✓ Geometry → {os.path.basename(xml_geom_out)}")
    
    # ── 6.2 ForceSet XML ──
    xml_force_out = os.path.join(out_dir, f"contactForceSet_{tag}.xml")
    force_lines = ['<?xml version="1.0" encoding="UTF-8" ?>',
                   '<OpenSimDocument Version="40600">',
                   '\t<ForceSet name="contact_force_set">',
                   '\t\t<objects>']
    
    for info in sphere_info:
        force_lines.append(force_block(info[0], info[0], params))
    for info in sphere_info:
        force_lines.append(force_block(info[1], info[1], params))
    
    force_lines.extend(['\t\t</objects>', '\t\t<groups />', '\t</ForceSet>', '</OpenSimDocument>'])
    
    with open(xml_force_out, "w", encoding="utf-8") as f:
        f.write('\n'.join(force_lines))
    print(f"  ✓ Forces   → {os.path.basename(xml_force_out)}")
    
    # ── 7. Inyección en modelo OpenSim ──
    osim_out = os.path.join(out_dir, f"1_scaledH_hammer2010_UL_contact{tag}.osim")
    
    model = osim.Model(OSIM_IN)
    model.setName(f"Hammer2010_UL_contact{tag}")
    
    contact_set = osim.ContactGeometrySet(xml_geom_out)
    for i in range(contact_set.getSize()):
        model.addContactGeometry(contact_set.get(i).clone())
    
    floor_hs = osim.ContactHalfSpace.safeDownCast(model.getContactGeometrySet().get("floor"))
    
    for name_r, name_l, body_r, body_l, loc_r, loc_l in sphere_info:
        for name, body in [(name_r, body_r), (name_l, body_l)]:
            sphere = osim.ContactSphere.safeDownCast(model.getContactGeometrySet().get(name))
            force  = osim.SmoothSphereHalfSpaceForce(f"contact_{name}", sphere, floor_hs)
            force.set_stiffness(params['stiffness'])
            force.set_dissipation(params['dissipation'])
            force.set_static_friction(params['static_friction'])
            force.set_dynamic_friction(params['dynamic_friction'])
            force.set_viscous_friction(params['viscous_friction'])
            force.set_transition_velocity(params['transition_velocity'])
            force.set_constant_contact_force(params['constant_contact_force'])
            force.set_hertz_smoothing(params['hertz_smoothing'])
            force.set_hunt_crossley_smoothing(params['hunt_crossley_smoothing'])
            force.connectSocket_half_space(floor_hs)
            force.connectSocket_sphere(sphere)
            model.addForce(force)
    
    model.finalizeConnections()
    model.printToXML(osim_out)
    print(f"  ✓ OSIM     → {os.path.basename(osim_out)}")
    
    # ── 8. Visualización ──
    fig, ax = plt.subplots(figsize=(12, 6))
    fig.patch.set_facecolor('white')
    ax.set_title(
        f"N={N_SPHERES}  |  ángulo={angulo_deg}°  |  r={r*100:.3f} cm  |  método={METHOD}",
        fontsize=10, fontweight='bold', pad=12)
    ax.pcolormesh(GX, GZ, Z_kde_masked, cmap=pressure_cmap, shading='gouraud', zorder=1)
    ax.add_patch(PathPatch(sil_path, facecolor='none', edgecolor='black', linewidth=1.8, zorder=2))
    
    z_plot_min = all_2d[:,1].min() - r * 0.6
    z_plot_max = all_2d[:,1].max() + r * 0.6
    ax.axvline(x=X_HEEL_END,   color='#22aa22', linewidth=1.2, linestyle='--', alpha=0.8, zorder=6)
    ax.axvline(x=X_TOES_START, color='#4444ff', linewidth=1.2, linestyle='--', alpha=0.8, zorder=6)
    
    x_lo, x_hi = all_2d[:,0].min(), all_2d[:,0].max()
    x_tick_start = np.floor(x_lo * 100 / 2) * 2
    x_tick_end   = np.ceil(x_hi * 100 / 2) * 2
    x_ticks_cm   = np.arange(x_tick_start, x_tick_end + 1, 2)
    ax.set_xticks(x_ticks_cm / 100.0)
    ax.set_xticklabels([f"{v:.0f}" for v in x_ticks_cm], fontsize=7)
    ax.set_xlabel("X (cm)  —  posterior → anterior", fontsize=8)
    
    z_ticks_cm = np.arange(np.floor(z_plot_min * 100), np.ceil(z_plot_max * 100) + 1, 1)
    ax.set_yticks(z_ticks_cm / 100.0)
    ax.set_yticklabels([f"{v:.0f}" for v in z_ticks_cm], fontsize=7)
    ax.set_ylabel("Z (cm)  —  lateral (+) / medial (−)", fontsize=8)
    
    ax.grid(True, alpha=0.2, linewidth=0.5, zorder=0)
    
    for name_r, name_l, body_r, body_l, loc_r, loc_l in sphere_info:
        if body_r.startswith('toes'):
            cx, cz = loc_r[0] + mtp_offset[0], loc_r[2] + mtp_offset[2]
        else:
            cx, cz = loc_r[0], loc_r[2]
        
        edge_color = '#1a1a2e' if body_r.startswith('calcn') else '#cc5500'
        ax.add_patch(Circle((cx, cz), r, facecolor='white', alpha=0.35, linewidth=1.3, edgecolor=edge_color, zorder=3))
        ax.scatter(cx, cz, c=edge_color, s=20, zorder=4)
        ax.annotate(f"{name_r.replace('_r','')}\nly={loc_r[1]*100:.2f}cm",
                    (cx, cz), fontsize=5, ha='center', va='center', color=edge_color, zorder=5)
    
    margin = r * 0.6
    ax.set_xlim(all_2d[:,0].min()-margin, all_2d[:,0].max()+margin)
    ax.set_ylim(z_plot_min - 0.008, z_plot_max + 0.018)
    ax.set_aspect('equal')
    plt.tight_layout()
    
    png_out = os.path.join(out_dir, f"foot_spheres_N{tag}.png")
    plt.savefig(png_out, dpi=300, bbox_inches='tight')
    plt.close(fig)
    print(f"  ✓ PNG      → {os.path.basename(png_out)}")

print(f"\n{'#'*60}")
print(f"  DONE — {len(ANGLES)} ángulos generados para N={N_SPHERES}")
print(f"{'#'*60}")