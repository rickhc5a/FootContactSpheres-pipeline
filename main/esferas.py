"""
esferas.py
==========
One-off utility to port contact sphere positions from the Rajagopal model
body frame to the Hammer2010 body frame.

The two models share anatomy but their segment coordinate frames are oriented
differently. In Rajagopal the calcaneus Y-axis is roughly vertical, so sphere
Y positions roughly equal height above the ground. In Hammer2010 the frame is
rotated, so those same numbers would place spheres in the wrong location.

The fix is a pure rotation — no translations, no ground offsets, just:

    pos_hammer = R_body→ground.T  @  pos_rajagopal

where R is sampled at midstance (t=0.65 s), a pose where the foot is flat.

Usage (from the main/ directory):
    python esferas.py

Input files expected in main/input/:
    nick_ContactGeometrySet.xml   — sphere positions in Rajagopal frame
    nick_ContactForceSet.xml      — contact force parameters (copied unchanged)
    nick_ExpressionBasedCoordinateForceSet.xml

Outputs written to main/input/:
    hammer_ContactGeometrySet.xml  — corrected sphere positions
    hammer_with_corrected_spheres.osim  — model for visual check in OpenSim GUI

Note: this script only needs to be run once when adapting a new sphere config
from the Rajagopal dataset. The patas/ configs are already in Hammer2010 frame.
"""

import opensim as osim
import numpy as np
import xml.etree.ElementTree as ET

# ─────────────────────── CONFIG ───────────────────────
HAMMER_MODEL     = 'input/1_scaledH_hammer2010_UL.osim'
HAMMER_IK        = 'input/coordinates.mot'
HAMMER_IK_DEG    = True

INPUT_GEOM_XML   = 'input/nick_ContactGeometrySet.xml'
INPUT_FORCE_XML  = 'input/nick_ContactForceSet.xml'
EXPRESSION_XML   = 'input/nick_ExpressionBasedCoordinateForceSet.xml'

OUTPUT_GEOM_XML  = 'input/hammer_ContactGeometrySet.xml'
OUTPUT_MODEL     = 'hammer_with_corrected_spheres.osim'

T_MIDSTANCE      = 0.65
# ──────────────────────────────────────────────────────


def get_body_rotation(model, state, body_name):
    """Returns the 3x3 rotation matrix R such that v_global = R @ v_body."""
    body = model.getBodySet().get(body_name)
    xform = body.getTransformInGround(state)
    R_osim = xform.R()
    R = np.zeros((3, 3))
    for i in range(3):
        for j in range(3):
            R[i, j] = R_osim.get(i, j)
    return R


def set_state_from_ik(model, state, ik_file, t_target, in_degrees=True):
    table = osim.TimeSeriesTable(ik_file)
    times = [table.getIndependentColumn()[i] for i in range(table.getNumRows())]
    idx = int(np.argmin(np.abs(np.array(times) - t_target)))

    coords = model.getCoordinateSet()
    for i in range(coords.getSize()):
        coord = coords.get(i)
        name = coord.getName()
        try:
            col = table.getDependentColumn(name)
            value = col[idx]
            if in_degrees and coord.getMotionType() != osim.Coordinate.MotionType_Translational:
                value = np.radians(value)
            coord.setValue(state, value)
        except Exception:
            pass

    model.assemble(state)
    model.realizePosition(state)
    return state


def body_name_from_socket(socket_text):
    return socket_text.strip().split('/')[-1]


def main():
    # ── 1. Load model at midstance to get body rotations ──
    print("Loading Hammer2010...")
    model = osim.Model(HAMMER_MODEL)
    model.initSystem()
    state = model.initSystem()
    state = set_state_from_ik(model, state, HAMMER_IK, T_MIDSTANCE, HAMMER_IK_DEG)
    print(f"  Pose at t = {T_MIDSTANCE}s")

    # ── 2. Get rotation matrices ──
    foot_bodies = ['calcn_r', 'calcn_l', 'toes_r', 'toes_l']
    rotations = {}
    for bname in foot_bodies:
        R = get_body_rotation(model, state, bname)
        rotations[bname] = R
        y_axis = R[:, 1]
        tilt = np.degrees(np.arccos(np.clip(y_axis[1], -1, 1)))
        print(f"  {bname}: Y-axis tilt from vertical = {tilt:.1f} deg")

    # ── 3. Rotate sphere positions ──
    print("\nRotating spheres...")
    tree = ET.parse(INPUT_GEOM_XML)
    root = tree.getroot()
    objects = root.find('.//ContactGeometrySet/objects')

    for sphere in objects.findall('ContactSphere'):
        name = sphere.get('name')
        socket = sphere.find('socket_frame').text
        body_name = body_name_from_socket(socket)

        if body_name not in rotations:
            continue  # floor

        loc_text = sphere.find('location').text.strip()
        pos_nick = np.array([float(x) for x in loc_text.split()])

        R = rotations[body_name]

        # Same physical point, different body frame coordinates.
        # R maps body→ground in Hammer2010, so R.T maps ground→body.
        # Nick's positions are expressed in Rajagopal body frame ≈ ground frame,
        # so R.T rotates them into the Hammer2010 body frame.
        pos_hammer = R.T @ pos_nick

        print(f"  {name:30s}  [{pos_nick[0]:+.4f}, {pos_nick[1]:+.4f}, {pos_nick[2]:+.4f}]"
              f"  ->  [{pos_hammer[0]:+.4f}, {pos_hammer[1]:+.4f}, {pos_hammer[2]:+.4f}]")

        sphere.find('location').text = (
            f"{pos_hammer[0]:.6f} {pos_hammer[1]:.6f} {pos_hammer[2]:.6f}"
        )

    # Write corrected XML
    ET.indent(tree, space="    ", level=0)
    tree.write(OUTPUT_GEOM_XML, encoding='UTF-8', xml_declaration=True)
    print(f"\n-> {OUTPUT_GEOM_XML}")

    # ── 4. Build .osim for visual verification ──
    print(f"\nBuilding verification model...")
    model_out = osim.Model(HAMMER_MODEL)
    model_out.initSystem()

    # Expression forces
    expr_set = osim.ForceSet(EXPRESSION_XML)
    for i in range(expr_set.getSize()):
        model_out.addComponent(expr_set.get(i).clone())

    # Corrected contact geometry — NO +0.02 offset
    cg_set = osim.ContactGeometrySet(OUTPUT_GEOM_XML)
    for i in range(cg_set.getSize()):
        model_out.addContactGeometry(cg_set.get(i).clone())

    # Contact forces
    cf_set = osim.ForceSet(INPUT_FORCE_XML)
    for i in range(cf_set.getSize()):
        model_out.addComponent(cf_set.get(i).clone())

    model_out.finalizeConnections()
    model_out.printToXML(OUTPUT_MODEL)
    print(f"-> {OUTPUT_MODEL}")
    print(f"\nOpen in GUI, load IK, check spheres sit flat on the ground.")
    print(f"If good, use {OUTPUT_GEOM_XML} in Moco WITHOUT the +0.02 loop.")


if __name__ == '__main__':
    main()