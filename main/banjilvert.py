"""
banjilvert.py
-------------
Standalone script to compute SmoothSphereHalfSpaceForce parameters for a given
sphere configuration, following the analytical method from van Bijlert (2025).

Run it directly to print the computed values and write a contact_force_set.xml:
    python banjilvert.py

To change the configuration, edit the constants in the CONFIG block below.
The sphere names in SPHERE_MAP must match the geometry names used in patasv12.py.
"""

import math

# ============================================================
# CONFIG
# ============================================================
MASS        = 72.60   # kg — subject body mass
G           = 9.81    # m/s^2
GAMMA       = 1.5     # GRF peak as a multiple of body weight (1.5 BW is typical walking)
N_SPHERES   = 6       # spheres PER FOOT (both feet use the same parameters)
R           = 0.035   # sphere radius (m) — decreases as N increases to maintain coverage
X_HAT       = 0.35    # target relative indentation depth, van Bijlert eq. 12

# Friction — these values are from Falisse 2022 and work well for level walking
STATIC_FRICTION  = 0.8
DYNAMIC_FRICTION = 0.8
VISCOUS_FRICTION = 0.5
TRANSITION_VEL   = 0.2

# Smoothing constants from Appendix C of van Bijlert 2025.
# Larger values → sharper activation at contact, but can cause solver instability.
B_XHAT     = 9.6
B_XHATDOT  = 8.94

# Force name → geometry name mapping. These must match what patasv12.py writes.
SPHERE_MAP = {
    "contactHeel": "heel",
    "contactLateralRearfoot": "lateralRearfoot",
    "contactLateralMidfoot": "lateralMidfoot",
    "contactMedialMidfoot": "medialMidfoot",
    "contactLateralToe": "lateralToe",
    "contactMedialToe": "medialToe",
}

FLOOR_PATH = "/contactgeometryset/floor"

# ============================================================
# PARAMETER COMPUTATION (van Bijlert 2025)
# ============================================================
# Composite stiffness E* — eq. 12. Divides the expected peak GRF equally
# among all spheres, then solves for the stiffness that yields X_HAT indentation.
E_star = (3 * MASS * G * GAMMA) / (4 * R**2 * X_HAT**1.5 * N_SPHERES)

# OpenSim's SmoothSphereHalfSpaceForce uses a slightly different Hertz formulation
# (Sherman 2011) that introduces a 2^1.5 factor relative to the standard E*.
E_star_1 = (2 ** 1.5) * E_star

# Dissipation (Hunt-Crossley alpha) scaled to subject mass.
# The reference values come from a 62 kg subject (Falisse dataset).
# The -1/6 exponent is from van Bijlert eq. 14.
ALPHA_REF = 2.0
MASS_REF  = 62.0
alpha = ALPHA_REF * (MASS / MASS_REF) ** (-1/6)

# Smoothing terms scale with sphere radius — smaller spheres need higher smoothing
# to keep the contact activation numerically differentiable for CasADi.
hertz_smoothing         = B_XHAT / R
hunt_crossley_smoothing = B_XHATDOT / R**0.5

# ============================================================
# XML GENERATION
# ============================================================

def sphere_block(force_prefix, geo_prefix, side):
    force_name = f"{force_prefix}_{side}"
    geo_path   = f"/contactgeometryset/{geo_prefix}_{side}"
    
    return (
        f'\t\t\t<SmoothSphereHalfSpaceForce name="{force_name}">\n'
        f'\t\t\t\t\n'
        f'\t\t\t\t<socket_sphere>{geo_path}</socket_sphere>\n'
        f'\t\t\t\t\n'
        f'\t\t\t\t<socket_half_space>{FLOOR_PATH}</socket_half_space>\n'
        f'\t\t\t\t\n'
        f'\t\t\t\t<stiffness>{E_star_1:.0f}</stiffness>\n'
        f'\t\t\t\t\n'
        f'\t\t\t\t<dissipation>{alpha:.4f}</dissipation>\n'
        f'\t\t\t\t\n'
        f'\t\t\t\t<static_friction>{STATIC_FRICTION:.17f}</static_friction>\n'
        f'\t\t\t\t\n'
        f'\t\t\t\t<dynamic_friction>{DYNAMIC_FRICTION:.17f}</dynamic_friction>\n'
        f'\t\t\t\t\n'
        f'\t\t\t\t<viscous_friction>{VISCOUS_FRICTION}</viscous_friction>\n'
        f'\t\t\t\t\n'
        f'\t\t\t\t<transition_velocity>{TRANSITION_VEL:.17f}</transition_velocity>\n'
        f'\t\t\t\t\n'
        f'\t\t\t\t<hertz_smoothing>{hertz_smoothing:.0f}</hertz_smoothing>\n'
        f'\t\t\t\t\n'
        f'\t\t\t\t<hunt_crossley_smoothing>{hunt_crossley_smoothing:.0f}</hunt_crossley_smoothing>\n'
        f'\t\t\t</SmoothSphereHalfSpaceForce>'
    )

blocks = []
for side in ["r", "l"]:
    for force_prefix, geo_prefix in SPHERE_MAP.items():
        blocks.append(sphere_block(force_prefix, geo_prefix, side))

xml_content = (
    '<?xml version="1.0" encoding="UTF-8" ?>\n'
    '<OpenSimDocument Version="40600">\n'
    '\t<ForceSet name="contact_force_set">\n'
    '\t\t<objects>\n'
    + "\n".join(blocks) + "\n"
    '\t\t</objects>\n'
    '\t\t<groups />\n'
    '\t</ForceSet>\n'
    '</OpenSimDocument>\n'
)

with open("contact_force_set.xml", "w", encoding="utf-8") as f:
    f.write(xml_content)

print("XML generado exitosamente siguiendo el template.")