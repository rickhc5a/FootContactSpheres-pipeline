"""
sweep_N.py
----------
Runs a torque-driven MocoTrack study for each sphere count (N=6, 8, 10, 12),
using the angle-0 contact configuration from ../patas/N{n}/.

Each run produces three files in main/results/N{n}/:
    *_solution.sto          — optimal joint states and controls
    *_model.osim            — the model as Moco sees it (with reserves, no muscles)
    *_ground_reactions.sto  — GRF reconstructed from contact sphere forces

Usage (from the main/ directory):
    python sweep_N.py
    python sweep_N.py --n_values 8 10       # run only N8 and N10
    python sweep_N.py --skip_existing       # skip configs that already have a solution
"""

import os
import argparse
import xml.etree.ElementTree as ET
import opensim as osim
import numpy as np
from scipy.interpolate import interp1d

# ─── Argumentos ───────────────────────────────────────────────────────────────
parser = argparse.ArgumentParser()
parser.add_argument('--n_values', type=int, nargs='+', default=[6, 8, 12],
                    help='N values to run (default: 6 8 12). N=10 config needs to be generated first with patasv12.py 10)')
parser.add_argument('--skip_existing', action='store_true',
                    help='Omite runs cuyo archivo de solucion ya existe')
args = parser.parse_args()

# Obtener la ruta absoluta de la carpeta donde reside este script (main/)
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

# ─── Paths Dinámicos ──────────────────────────────────────────────────────────
# Usamos os.path.join para que funcione en Windows/Linux sin problemas de slashes
BASE_MODEL_FILE      = os.path.join(SCRIPT_DIR, 'input', '1_scaledH_hammer2010_UL.osim')
GRF_FILE             = os.path.join(SCRIPT_DIR, 'input', 'grf_walk.xml')
COORDINATES          = os.path.join(SCRIPT_DIR, 'input', 'coordinates.mot')
EXPRESSION_FORCE_XML = os.path.join(SCRIPT_DIR, 'input', 'nick_ExpressionBasedCoordinateForceSet.xml')
ID_FILE              = os.path.join(SCRIPT_DIR, 'input', 'id_original.sto')

# PATAS_DIR está un nivel arriba de SCRIPT_DIR
PATAS_DIR            = os.path.abspath(os.path.join(SCRIPT_DIR, '..', 'patas'))

# One full gait cycle from heel strike to heel strike
T_START = 0.27
T_END   = 1.32

# Y-offset applied to all spheres after loading the XML (positive = up).
# Set to 0.0 for all configs here since patasv12.py already places spheres
# at the correct ground contact height.
# Note: N=10 config is not included in the patas/ folder by default.
# Run `python patasv12.py 10` first if you want to test N=10.
ELEVATION_MAP = {
    6:  0.0,
    8:  0.0,
    10: 0.0,
    12: 0.0
}

# ─── Helpers ──────────────────────────────────────────────────────────────────

def get_contact_force_names(force_xml_path):
    """
    Parsea un ForceSet XML y devuelve (names_r, names_l):
    listas de rutas '/nombre' para fuerzas _r y _l respectivamente.
    """
    tree = ET.parse(force_xml_path)
    root = tree.getroot()
    names_r, names_l = [], []
    for force in root.iter('SmoothSphereHalfSpaceForce'):
        name = force.get('name')
        if not name:
            continue
        if name.endswith('_r'):
            names_r.append(f'/{name}')
        elif name.endswith('_l'):
            names_l.append(f'/{name}')
    return names_r, names_l


def build_model(n):
    """
    Builds the OpenSim model for N spheres using the angle-0 config from patas/N{n}_0/.
    To use a different angle variant, change the '_0' suffix below.
    """
    n_dir    = os.path.join(PATAS_DIR, f'N{n}_0')
    geom_xml = os.path.join(n_dir, f'contactGeometrySet_{n}_0.xml')
    force_xml = os.path.join(n_dir, f'contactForceSet_{n}_0.xml')

    for path in [geom_xml, force_xml]:
        if not os.path.exists(path):
            raise FileNotFoundError(f'No se encontró: {path}')

    model = osim.Model(BASE_MODEL_FILE)
    model.initSystem()

    # Fuerzas expression-based (stiffness/damping articular)
    expr_set = osim.ForceSet(EXPRESSION_FORCE_XML)
    for i in range(expr_set.getSize()):
        model.addComponent(expr_set.get(i).clone())

    # Geometría de contacto (+2 cm en Y para alinear con suelo)
    # Obtener el desplazamiento para este N (default 0 si no está en el mapa)
    offset_y = ELEVATION_MAP.get(n, 0.0)
    print(f'  Ajustando esferas: +{offset_y*100} cm en Y')

    # Geometría de contacto
    contact_geom_set = osim.ContactGeometrySet(geom_xml)
    for i in range(contact_geom_set.getSize()):
        geom = contact_geom_set.get(i).clone()
        
        # Solo subimos las esferas, NO el suelo (floor)
        if 'floor' not in geom.getName().lower():
            loc = geom.upd_location()
            # El índice 1 corresponde al eje Y
            loc.set(1, loc.get(1) + offset_y)
            
        model.addContactGeometry(geom)

    # Fuerzas de contacto
    contact_force_set = osim.ForceSet(force_xml)
    for i in range(contact_force_set.getSize()):
        model.addComponent(contact_force_set.get(i).clone())

    model.finalizeConnections()
    return model


# ─── Tracking study (adaptado de nick_based.py) ───────────────────────────────

def runTrackingStudy(model, muscleDriven, contact_forces_r, contact_forces_l, out_dir):
    """
    Ejecuta el MocoTrack torque-driven.

    Parameters
    ----------
    model            : osim.Model  (ya configurado con contactos)
    muscleDriven     : bool
    contact_forces_r : list[str]   rutas de fuerzas derecha  e.g. ['/contactHeel_r', ...]
    contact_forces_l : list[str]   rutas de fuerzas izquierda
    out_dir          : str         carpeta de salida (se crea si no existe)
    """
    os.makedirs(out_dir, exist_ok=True)

    # Vectores OpenSim
    cfRight = osim.StdVectorString()
    for name in contact_forces_r:
        cfRight.append(name)

    cfLeft = osim.StdVectorString()
    for name in contact_forces_l:
        cfLeft.append(name)

    studyName = 'torque_driven_tracking'

    # Actuadores débiles para los dedos del pie
    for side in ['l', 'r']:
        ca = osim.CoordinateActuator(f'mtp_angle_{side}')
        ca.setName(f'mtp_angle_{side}_actuator')
        ca.setOptimalForce(10)
        ca.setMinControl(-1.0)
        ca.setMaxControl(1.0)
        model.addForce(ca)

    model.initSystem()
    modelProcessor = osim.ModelProcessor(model)
    modelProcessor.append(osim.ModOpRemoveMuscles())
    modelProcessor.append(osim.ModOpAddReserves(500, 1.0, True, True))

    tableProcessor = osim.TableProcessor(COORDINATES)
    tableProcessor.append(osim.TabOpUseAbsoluteStateNames())
    tableProcessor.append(osim.TabOpConvertDegreesToRadians())
    tableProcessor.append(osim.TabOpAppendCoupledCoordinateValues())
    tableProcessor.append(osim.TabOpAppendCoordinateValueDerivativesAsSpeeds())

    track = osim.MocoTrack()
    track.setName(studyName)
    track.setModel(modelProcessor)
    track.setStatesReference(tableProcessor)
    # Low state tracking weight — the idea is to let GRF tracking shape the solution
    # rather than forcing the optimizer to reproduce the exact IK trajectory.
    track.set_states_global_tracking_weight(0.05)
    track.set_control_effort_weight(0.1)
    track.set_allow_unused_references(True)
    track.set_track_reference_position_derivatives(True)
    track.set_initial_time(T_START)
    track.set_final_time(T_END)
    track.set_mesh_interval(0.02)  # ~52 nodes over the gait cycle

    statesWeightSet = osim.MocoWeightSet()
    # pelvis_ty/value is left free (weight=0) so vertical pelvis motion is driven
    # by the contact forces rather than being constrained to the IK trajectory.
    statesWeightSet.cloneAndAppend(
        osim.MocoWeight('/jointset/ground_pelvis/pelvis_ty/value', 0.0))
    statesWeightSet.cloneAndAppend(
        osim.MocoWeight('/jointset/ground_pelvis/pelvis_ty/speed', 0.1))
    track.set_states_weight_set(statesWeightSet)

    study   = track.initialize()
    problem = study.updProblem()

    problem.setStateInfoPattern('/jointset/mtp_.*/value',    [-1.0, 1.0])
    problem.setStateInfoPattern('/jointset/mtp_.*/speed',    [-20.0, 20.0])
    # Effectively locks the subtalar — this model studies ankle-only mechanics.
    problem.setStateInfoPattern('/jointset/subtalar_.*/speed', [-0.01, 0.01])

    # GRF tracking — weight 5e-3 is moderate relative to effort (0.1).
    # Higher values improve GRF match but can conflict with state tracking.
    contactTracking = osim.MocoContactTrackingGoal('grf_tracking', 5e-3)
    contactTracking.setExternalLoadsFile(GRF_FILE)

    toeBodyRight = osim.StdVectorString()
    toeBodyRight.append('/bodyset/toes_r')
    contactTracking.addContactGroup(
        osim.MocoContactTrackingGoalGroup(cfRight, 'Right_GRF', toeBodyRight))

    toeBodyLeft = osim.StdVectorString()
    toeBodyLeft.append('/bodyset/toes_l')
    contactTracking.addContactGroup(
        osim.MocoContactTrackingGoalGroup(cfLeft, 'Left_GRF', toeBodyLeft))

    problem.addGoal(contactTracking)

    # Set initial state bounds from experimental IK.
    # Each state is constrained to [ref ± 0.05 rad] at t=T_START,
    # and the overall range is further clipped to BASE_BOUNDS (anatomical limits).
    coordinatesUpdated = tableProcessor.process(model)
    labels = coordinatesUpdated.getColumnLabels()
    index  = coordinatesUpdated.getNearestRowIndexForTime(T_START)

    # Anatomical range limits (radians). These came from the min/max of the IK data
    # with a small margin. Tightening subtalar to ±0.001 is intentional.
    BASE_BOUNDS = {
        'hip_flexion':   [-0.524, 2.094],
        'hip_adduction': [-0.873, 0.524],
        'hip_rotation_r': [-0.18024, 0.07086], 
        'hip_rotation_l': [-0.16648, 0.03546],
        'ankle_angle_r':   [-0.222, 0.2359],
        'ankle_angle_l':   [-0.21596, 0.16448],
        'subtalar_angle': [-0.001, 0.001],
    }

    # Aplicamos -0.05 al límite inferior y +0.05 al superior de forma automática
    MARGIN = 0.00
    BOUNDS = {k: [v[0] - MARGIN, v[1] + MARGIN] for k, v in BASE_BOUNDS.items()}
        
    for label in labels:
        arr  = coordinatesUpdated.getDependentColumn(label).to_numpy()
        ref0 = float(arr[index])
        if '/speed' in label:
            problem.setStateInfo(label, [], [ref0 - 0.1, ref0 + 0.1])
        else:
            i_lower = ref0 - 0.05
            i_upper = ref0 + 0.05
            gb = []
            for key, bounds in BOUNDS.items():
                if key in label:
                    gb = bounds
                    break
            if 'pelvis_ty' in label:
                gb = [0.85, 1.1]
            if gb:
                i_lower = max(i_lower, gb[0])
                i_upper = min(i_upper, gb[1])
            problem.setStateInfo(label, gb, [i_lower, i_upper])

    # Solver
    solver = osim.MocoCasADiSolver.safeDownCast(study.updSolver())
    solver.set_transcription_scheme('hermite-simpson')
    solver.set_optim_convergence_tolerance(1e-2)
    solver.set_optim_constraint_tolerance(1e-3)
    solver.resetProblem(problem)

    guess = solver.createGuess()

    # Warm-start: seed the guess with the experimental IK trajectory.
    # This replicates the hotStart strategy from Falisse 2022 and greatly
    # reduces the number of iterations needed to converge.
    reference_table = tableProcessor.process(model)
    guess.setStatesTrajectory(reference_table)

    # Reserve controls start at 0.1 (small but non-zero avoids a degenerate initial point).
    num_times = guess.getNumTimes()
    actuators = model.getActuators()

    for i in range(actuators.getSize()):
        actuator = actuators.get(i)
        control_path = actuator.getAbsolutePathString()
        guess_control = np.full(num_times, 0.1)
        try:
            guess.appendControl(control_path, guess_control)
        except Exception:
            pass

    solver.setGuess(guess)

    torqueDrivenSolutionFile = os.path.join(
        out_dir, f'example3DWalking_{studyName}_solution.sto')

    if muscleDriven and os.path.exists(torqueDrivenSolutionFile):
        initialGuess = osim.MocoTrajectory(torqueDrivenSolutionFile)
        guess.insertStatesTrajectory(initialGuess.exportToStatesTable(), True)
        controls = guess.exportToControlsTable()
        controls.updMatrix().setToZero()
        guess.insertControlsTrajectory(controls, True)

    solution = study.solve()

    sol_file   = os.path.join(out_dir, f'example3DWalking_{studyName}_solution.sto')
    model_file = os.path.join(out_dir, f'example3DWalking_{studyName}_model.osim')
    grf_file   = os.path.join(out_dir, f'example3DWalking_{studyName}_ground_reactions.sto')

    solution.write(sol_file)

    modelSolution = modelProcessor.process()
    modelSolution.initSystem()
    modelSolution.printToXML(model_file)

    externalForcesTableFlat = osim.createExternalLoadsTableForGait(
        modelSolution, solution, cfRight, cfLeft)
    osim.STOFileAdapter.write(externalForcesTableFlat, grf_file)

    print(f'  Solución  → {sol_file}')
    print(f'  Modelo    → {model_file}')
    print(f'  GRF       → {grf_file}')


# ─── Sweep principal ──────────────────────────────────────────────────────────

for n in args.n_values:
    out_dir = os.path.join('results', f'N{n}')
    sol_file = os.path.join(out_dir, 'example3DWalking_torque_driven_tracking_solution.sto')

    if args.skip_existing and os.path.exists(sol_file):
        print(f'\n[N={n}] Solucion existente, se omite ({sol_file})')
        continue

    print(f'\n{"="*60}')
    print(f'  Corriendo N={n}')
    print(f'{"="*60}')

    force_xml = os.path.join(PATAS_DIR, f'N{n}_0', f'contactForceSet_{n}_0.xml')
    names_r, names_l = get_contact_force_names(force_xml)
    print(f'  Fuerzas _r ({len(names_r)}): {names_r}')
    print(f'  Fuerzas _l ({len(names_l)}): {names_l}')

    model = build_model(n)
    runTrackingStudy(model, False, names_r, names_l, out_dir)

print('\n\nSweep completado.')
