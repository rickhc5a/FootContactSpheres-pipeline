"""
traking_moment.py
-----------------
Same as swee_n_grados.py, but adds a joint moment tracking goal (MocoGeneralizedForceTrackingGoal)
in addition to the GRF tracking. Currently configured for N=6 angle variants.

The moment tracking pulls the simulated joint moments toward the inverse dynamics
reference (id_original.sto). The ankle joints are weighted 100x more than the
others — the rationale is that with no subtalar and a simplified foot model,
the ankle is the joint most sensitive to the contact configuration.

If id_original.sto is not found, moment tracking is silently skipped and the
script falls back to GRF-only tracking (same as swee_n_grados.py).

Usage (from the main/ directory):
    python traking_moment.py
    python traking_moment.py --variants 0 1 2
    python traking_moment.py --skip_existing
"""

import os
import argparse
import xml.etree.ElementTree as ET
import opensim as osim
import numpy as np
from scipy.interpolate import interp1d

# ─── Edit these two lines to switch sphere count ─────────────────────────────
cond  = "N6"
condi = 6

# ─── Argumentos ───────────────────────────────────────────────────────────────
parser = argparse.ArgumentParser()
parser.add_argument('--variants', type=int, nargs='+', default=[0],
                    help='Variantes a correr (default: 1 2 3 4 5 6 7)')
parser.add_argument('--skip_existing', action='store_true',
                    help='Omite runs cuyo archivo de solucion ya existe')
args = parser.parse_args()

# Obtener la ruta absoluta de la carpeta donde reside este script (main/)
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

# ─── Paths Dinámicos ──────────────────────────────────────────────────────────
BASE_MODEL_FILE      = os.path.join(SCRIPT_DIR, 'input', '1_scaledH_hammer2010_UL.osim')
GRF_FILE             = os.path.join(SCRIPT_DIR, 'input', 'grf_walk.xml')
COORDINATES          = os.path.join(SCRIPT_DIR, 'input', 'coordinates.mot')
EXPRESSION_FORCE_XML = os.path.join(SCRIPT_DIR, 'input', 'nick_ExpressionBasedCoordinateForceSet.xml')
ID_FILE              = os.path.join(SCRIPT_DIR, 'input', 'id_walk.sto')   # ← ajusta el nombre si es distinto

# PATAS_DIR está un nivel arriba de SCRIPT_DIR
PATAS_DIR            = os.path.abspath(os.path.join(SCRIPT_DIR, '..', 'patas'))

T_START = 0.20
T_END   = 1.66

# Mapeo de variante a elevación en metros (todas 0 por ahora)
ELEVATION_MAP = {v: 0.0 for v in range(1, 8)}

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


def build_model(variant):
    """
    Construye el modelo OpenSim para la variante {cond}_{variant}:
      - Modelo base
      - ExpressionBasedForceSet (amortiguamiento articular)
      - ContactGeometrySet específico  (contactGeometrySet_{condi}_{variant}.xml)
      - ContactForceSet específico     (contactForceSet_{condi}_{variant}.xml)
    """
    n_dir     = os.path.join(PATAS_DIR, f'{cond}_{variant}')
    geom_xml  = os.path.join(n_dir, f'contactGeometrySet_{condi}_{variant}.xml')
    force_xml = os.path.join(n_dir, f'contactForceSet_{condi}_{variant}.xml')

    for path in [geom_xml, force_xml]:
        if not os.path.exists(path):
            raise FileNotFoundError(f'No se encontró: {path}')

    model = osim.Model(BASE_MODEL_FILE)
    model.initSystem()

    # Fuerzas expression-based (stiffness/damping articular)
    expr_set = osim.ForceSet(EXPRESSION_FORCE_XML)
    for i in range(expr_set.getSize()):
        model.addComponent(expr_set.get(i).clone())

    # Geometría de contacto (+offset en Y para alinear con suelo)
    offset_y = ELEVATION_MAP.get(variant, 0.0)
    print(f'  Ajustando esferas: +{offset_y*100} cm en Y')

    contact_geom_set = osim.ContactGeometrySet(geom_xml)
    for i in range(contact_geom_set.getSize()):
        geom = contact_geom_set.get(i).clone()

        # Solo subimos las esferas, NO el suelo (floor)
        if 'floor' not in geom.getName().lower():
            loc = geom.upd_location()
            loc.set(1, loc.get(1) + offset_y)

        model.addContactGeometry(geom)

    # Fuerzas de contacto
    contact_force_set = osim.ForceSet(force_xml)
    for i in range(contact_force_set.getSize()):
        model.addComponent(contact_force_set.get(i).clone())

    model.finalizeConnections()
    return model


# ─── Tracking study ───────────────────────────────────────────────────────────

def runTrackingStudy(model, muscleDriven, contact_forces_r, contact_forces_l, out_dir, id_file=None):
    """
    Ejecuta el MocoTrack torque-driven.

    Parameters
    ----------
    model             : osim.Model
    muscleDriven      : bool
    contact_forces_r  : list[str]   rutas de SmoothSphereHalfSpaceForce derechas
    contact_forces_l  : list[str]   rutas de SmoothSphereHalfSpaceForce izquierdas
    out_dir           : str         carpeta de salida
    id_file           : str | None  ruta al STO de Inverse Dynamics para moment tracking
                                    (si es None o no existe, se omite el goal)
    """
    os.makedirs(out_dir, exist_ok=True)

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
    tableProcessor.append(osim.TabOpLowPassFilter(6))
    tableProcessor.append(osim.TabOpAppendCoupledCoordinateValues())
    tableProcessor.append(osim.TabOpAppendCoordinateValueDerivativesAsSpeeds())

    track = osim.MocoTrack()
    track.setName(studyName)
    track.setModel(modelProcessor)
    track.setStatesReference(tableProcessor)
    track.set_states_global_tracking_weight(0.05)
    track.set_control_effort_weight(1.0)
    track.set_allow_unused_references(True)
    track.set_track_reference_position_derivatives(True)
    track.set_initial_time(T_START)
    track.set_final_time(T_END)
    track.set_mesh_interval(0.02)

    statesWeightSet = osim.MocoWeightSet()
    statesWeightSet.cloneAndAppend(
        osim.MocoWeight('/jointset/ground_pelvis/pelvis_ty/value', 0.0))
    statesWeightSet.cloneAndAppend(
        osim.MocoWeight('/jointset/ground_pelvis/pelvis_ty/speed', 0.1))
    track.set_states_weight_set(statesWeightSet)

    study   = track.initialize()
    problem = study.updProblem()

    problem.setStateInfoPattern('/jointset/mtp_.*/value',      [-1.0, 1.0])
    problem.setStateInfoPattern('/jointset/mtp_.*/speed',      [-20.0, 20.0])

    # ── GRF tracking ──────────────────────────────────────────────────────────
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

    # ── Joint Moment Tracking ─────────────────────────────────────────────────
    if id_file and os.path.exists(id_file):
        jointMomentTracking = osim.MocoGeneralizedForceTrackingGoal(
            'joint_moment_tracking', 1e-2)

        jointMomentRef = osim.TableProcessor(id_file)
        jointMomentRef.append(osim.TabOpLowPassFilter(10))
        jointMomentTracking.setReference(jointMomentRef)

        # Usar las listas de contact forces explícitas en lugar de '.*externalloads.*'
        # ya que los SmoothSphereHalfSpaceForce no se registran bajo ese path
        forcePaths = osim.StdVectorString()
        for name in contact_forces_r + contact_forces_l:
            forcePaths.append(name)
        jointMomentTracking.setForcePaths(forcePaths)

        jointMomentTracking.setAllowUnusedReferences(True)
        jointMomentTracking.setNormalizeTrackingError(True)
        jointMomentTracking.setIgnoreConstrainedCoordinates(True)

        # Sin residuales de pelvis
        jointMomentTracking.setWeightForGeneralizedForcePattern('.*pelvis.*', 0)

        # Heavy ankle emphasis — the ankle moment is most sensitive to contact
        # placement and is the primary metric of interest in this study.
        jointMomentTracking.setWeightForGeneralizedForce('ankle_angle_r_moment', 100)
        jointMomentTracking.setWeightForGeneralizedForce('ankle_angle_l_moment', 100)

        problem.addGoal(jointMomentTracking)
        print(f'  Joint moment tracking activado ({id_file})')
    else:
        print(f'  Joint moment tracking OMITIDO '
              f'({"id_file no especificado" if not id_file else f"no existe: {id_file}"})')
    # ─────────────────────────────────────────────────────────────────────────

    # ── Condiciones iniciales desde IK ────────────────────────────────────────
    coordinatesUpdated = tableProcessor.process(model)
    labels = coordinatesUpdated.getColumnLabels()
    index  = coordinatesUpdated.getNearestRowIndexForTime(T_START)

    BASE_BOUNDS = {
        'hip_flexion':     [-0.524, 2.094],
        'hip_adduction_r':  [-0.05794, 0.24622],
        'hip_adduction_l':  [-0.17334, 0.15322],
        'hip_rotation_r':  [-0.18024, 0.07086],
        'hip_rotation_l':  [-0.16648, 0.03546],
        'ankle_angle_r':   [-0.222, 0.2359],
        'ankle_angle_l':   [-0.21596, 0.16448],
        'subtalar_angle': [-0.001, 0.001],
    }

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
            if gb:
                i_lower = max(i_lower, gb[0])
                i_upper = min(i_upper, gb[1])
            problem.setStateInfo(label, gb, [i_lower, i_upper])

    # ── Solver ────────────────────────────────────────────────────────────────
    solver = osim.MocoCasADiSolver.safeDownCast(study.updSolver())
    solver.set_transcription_scheme('legendre-gauss-radau-3')
    solver.set_kinematic_constraint_method('Bordalba2023')
    solver.set_optim_convergence_tolerance(1e-3)
    solver.set_optim_constraint_tolerance(1e-4)

    solver.resetProblem(problem)

    guess = solver.createGuess()

    reference_table = tableProcessor.process(model)
    guess.setStatesTrajectory(reference_table)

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

    # ── Solve! ────────────────────────────────────────────────────────────────
    solution = study.solve()

    sol_file     = os.path.join(out_dir, f'example3DWalking_{studyName}_solution.sto')
    model_file   = os.path.join(out_dir, f'example3DWalking_{studyName}_model.osim')
    grf_file     = os.path.join(out_dir, f'example3DWalking_{studyName}_ground_reactions.sto')
    moments_file = os.path.join(out_dir, f'example3DWalking_{studyName}_joint_moments.sto')

    solution.write(sol_file)

    # ── Calcular Joint Moments ────────────────────────────────────────────────
    forcePaths = osim.StdVectorString()
    for name in contact_forces_r + contact_forces_l:
        forcePaths.append(name)

    jointMoments = study.calcGeneralizedForces(solution, forcePaths)
    osim.STOFileAdapter.write(jointMoments, moments_file)
    print(f'  Joint Moments -> {moments_file}')
    # ─────────────────────────────────────────────────────────────────────────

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

for v in args.variants:
    out_dir  = os.path.join('results', f'{cond}_{v}')
    sol_file = os.path.join(out_dir, 'example3DWalking_torque_driven_tracking_solution.sto')

    if args.skip_existing and os.path.exists(sol_file):
        print(f'\n[{cond}_{v}] Solucion existente, se omite ({sol_file})')
        continue

    print(f'\n{"="*60}')
    print(f'  Corriendo {cond}_{v}')
    print(f'{"="*60}')

    force_xml = os.path.join(PATAS_DIR, f'{cond}_{v}', f'contactForceSet_{condi}_{v}.xml')
    names_r, names_l = get_contact_force_names(force_xml)
    print(f'  Fuerzas _r ({len(names_r)}): {names_r}')
    print(f'  Fuerzas _l ({len(names_l)}): {names_l}')

    model = build_model(v)
    runTrackingStudy(model, False, names_r, names_l, out_dir, id_file=ID_FILE)

print('\n\nSweep completado.')