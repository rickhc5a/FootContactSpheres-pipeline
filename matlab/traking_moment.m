% traking_moment.m
% -----------------
% Same as swee_n_grados.m, but adds a joint moment tracking goal
% (MocoGeneralizedForceTrackingGoal) in addition to GRF tracking.
% Configured for N=6 angle variants by default.
%
% The ankle joints are weighted 100x more than others because with no
% subtalar and a simplified foot model the ankle is the most sensitive
% joint to the contact configuration.
%
% If ID_FILE is not found, moment tracking is silently skipped.
%
% Run from the main/ directory:
%   cd main
%   run ../translated/traking_moment.m

import org.opensim.modeling.*;

% ─── CONFIG ──────────────────────────────────────────────────────────────────
COND     = 'N6';
CONDI    = 6;
VARIANTS = [0];        % angle variants to run
SKIP_EXISTING = false;
% ─────────────────────────────────────────────────────────────────────────────

SCRIPT_DIR = fileparts(mfilename('fullpath'));
MAIN_DIR   = fullfile(SCRIPT_DIR, '..', 'main');

BASE_MODEL_FILE      = fullfile(MAIN_DIR, 'input', '1_scaledH_hammer2010_UL.osim');
GRF_FILE             = fullfile(MAIN_DIR, 'input', 'grf_walk.xml');
COORDINATES          = fullfile(MAIN_DIR, 'input', 'coordinates.mot');
EXPRESSION_FORCE_XML = fullfile(MAIN_DIR, 'input', 'nick_ExpressionBasedCoordinateForceSet.xml');
ID_FILE              = fullfile(MAIN_DIR, 'input', 'id_walk.sto');   % adjust filename if needed
PATAS_DIR            = fullfile(MAIN_DIR, '..', 'patas');

T_START = 0.20;
T_END   = 1.66;

ELEVATION_MAP = containers.Map('KeyType', 'int32', 'ValueType', 'double');
for v = 1:7, ELEVATION_MAP(v) = 0.0; end

% ─── Sweep ───────────────────────────────────────────────────────────────────
for vi = 1:length(VARIANTS)
    v = VARIANTS(vi);

    out_dir  = fullfile(MAIN_DIR, 'results', sprintf('%s_%d', COND, v));
    sol_file = fullfile(out_dir, 'example3DWalking_torque_driven_tracking_solution.sto');

    if SKIP_EXISTING && exist(sol_file, 'file')
        fprintf('\n[%s_%d] Solution exists, skipping.\n', COND, v);
        continue;
    end

    fprintf('\n%s\n', repmat('=', 1, 60));
    fprintf('  Running %s_%d\n', COND, v);
    fprintf('%s\n', repmat('=', 1, 60));

    force_xml = fullfile(PATAS_DIR, sprintf('%s_%d', COND, v), ...
        sprintf('contactForceSet_%d_%d.xml', CONDI, v));
    [names_r, names_l] = get_contact_force_names(force_xml);
    fprintf('  Forces _r (%d): ', length(names_r)); fprintf('%s ', names_r{:}); fprintf('\n');
    fprintf('  Forces _l (%d): ', length(names_l)); fprintf('%s ', names_l{:}); fprintf('\n');

    model = build_model(COND, CONDI, v, BASE_MODEL_FILE, PATAS_DIR, EXPRESSION_FORCE_XML, ELEVATION_MAP);
    run_tracking_study(model, false, names_r, names_l, out_dir, ...
        COORDINATES, GRF_FILE, T_START, T_END, ID_FILE);
end

fprintf('\n\nSweep complete.\n');


% ─── Local functions ──────────────────────────────────────────────────────────

function [names_r, names_l] = get_contact_force_names(force_xml_path)
    dom = xmlread(force_xml_path);
    forces = dom.getElementsByTagName('SmoothSphereHalfSpaceForce');
    names_r = {};
    names_l = {};
    for i = 0:forces.getLength()-1
        f = forces.item(i);
        name = char(f.getAttribute('name'));
        if isempty(name), continue; end
        if ends_with(name, '_r'), names_r{end+1} = ['/' name]; %#ok<AGROW>
        elseif ends_with(name, '_l'), names_l{end+1} = ['/' name]; %#ok<AGROW>
        end
    end
end


function model = build_model(cond, condi, variant, base_model_file, patas_dir, expression_xml, elevation_map)
    import org.opensim.modeling.*;

    n_dir     = fullfile(patas_dir, sprintf('%s_%d', cond, variant));
    geom_xml  = fullfile(n_dir, sprintf('contactGeometrySet_%d_%d.xml', condi, variant));
    force_xml = fullfile(n_dir, sprintf('contactForceSet_%d_%d.xml', condi, variant));

    for p = {geom_xml, force_xml}
        if ~exist(p{1}, 'file'), error('File not found: %s', p{1}); end
    end

    model = Model(base_model_file);
    model.initSystem();

    expr_set = ForceSet(expression_xml);
    for i = 0:expr_set.getSize()-1
        model.addComponent(expr_set.get(i).clone());
    end

    if isKey(elevation_map, int32(variant))
        offset_y = elevation_map(int32(variant));
    else
        offset_y = 0.0;
    end
    fprintf('  Adjusting spheres: +%.1f cm in Y\n', offset_y * 100);

    contact_geom_set = ContactGeometrySet(geom_xml);
    for i = 0:contact_geom_set.getSize()-1
        geom = contact_geom_set.get(i).clone();
        if ~contains(lower(char(geom.getName())), 'floor')
            loc = geom.upd_location();
            loc.set(1, loc.get(1) + offset_y);
        end
        model.addContactGeometry(geom);
    end

    contact_force_set = ForceSet(force_xml);
    for i = 0:contact_force_set.getSize()-1
        model.addComponent(contact_force_set.get(i).clone());
    end

    model.finalizeConnections();
end


function run_tracking_study(model, muscle_driven, contact_forces_r, contact_forces_l, ...
    out_dir, coordinates, grf_file, t_start, t_end, id_file)

    import org.opensim.modeling.*;

    if ~exist(out_dir, 'dir'), mkdir(out_dir); end

    cfRight = StdVectorString();
    for i = 1:length(contact_forces_r), cfRight.add(contact_forces_r{i}); end
    cfLeft = StdVectorString();
    for i = 1:length(contact_forces_l), cfLeft.add(contact_forces_l{i}); end

    study_name = 'torque_driven_tracking';

    for side = {'l', 'r'}
        s = side{1};
        ca = CoordinateActuator(sprintf('mtp_angle_%s', s));
        ca.setName(sprintf('mtp_angle_%s_actuator', s));
        ca.setOptimalForce(10);
        ca.setMinControl(-1.0);
        ca.setMaxControl(1.0);
        model.addForce(ca);
    end

    model.initSystem();
    modelProcessor = ModelProcessor(model);
    modelProcessor.append(ModOpRemoveMuscles());
    modelProcessor.append(ModOpAddReserves(500, 1.0, true, true));

    tableProcessor = TableProcessor(coordinates);
    tableProcessor.append(TabOpUseAbsoluteStateNames());
    tableProcessor.append(TabOpConvertDegreesToRadians());
    tableProcessor.append(TabOpLowPassFilter(6));
    tableProcessor.append(TabOpAppendCoupledCoordinateValues());
    tableProcessor.append(TabOpAppendCoordinateValueDerivativesAsSpeeds());

    track = MocoTrack();
    track.setName(study_name);
    track.setModel(modelProcessor);
    track.setStatesReference(tableProcessor);
    track.set_states_global_tracking_weight(0.05);
    track.set_control_effort_weight(1.0);
    track.set_allow_unused_references(true);
    track.set_track_reference_position_derivatives(true);
    track.set_initial_time(t_start);
    track.set_final_time(t_end);
    track.set_mesh_interval(0.02);

    statesWeightSet = MocoWeightSet();
    statesWeightSet.cloneAndAppend(MocoWeight('/jointset/ground_pelvis/pelvis_ty/value', 0.0));
    statesWeightSet.cloneAndAppend(MocoWeight('/jointset/ground_pelvis/pelvis_ty/speed', 0.1));
    track.set_states_weight_set(statesWeightSet);

    study   = track.initialize();
    problem = study.updProblem();

    problem.setStateInfoPattern('/jointset/mtp_.*/value', MocoBounds(-1.0, 1.0));
    problem.setStateInfoPattern('/jointset/mtp_.*/speed', MocoBounds(-20.0, 20.0));

    % GRF tracking
    contactTracking = MocoContactTrackingGoal('grf_tracking', 5e-3);
    contactTracking.setExternalLoadsFile(grf_file);

    toeBodyRight = StdVectorString(); toeBodyRight.add('/bodyset/toes_r');
    contactTracking.addContactGroup(MocoContactTrackingGoalGroup(cfRight, 'Right_GRF', toeBodyRight));
    toeBodyLeft = StdVectorString(); toeBodyLeft.add('/bodyset/toes_l');
    contactTracking.addContactGroup(MocoContactTrackingGoalGroup(cfLeft, 'Left_GRF', toeBodyLeft));
    problem.addGoal(contactTracking);

    % Joint moment tracking (optional — skipped if id_file not found)
    if nargin >= 10 && ~isempty(id_file) && exist(id_file, 'file')
        jointMomentTracking = MocoGeneralizedForceTrackingGoal('joint_moment_tracking', 1e-2);

        jointMomentRef = TableProcessor(id_file);
        jointMomentRef.append(TabOpLowPassFilter(10));
        jointMomentTracking.setReference(jointMomentRef);

        forcePaths = StdVectorString();
        for i = 1:length(contact_forces_r), forcePaths.add(contact_forces_r{i}); end
        for i = 1:length(contact_forces_l), forcePaths.add(contact_forces_l{i}); end
        jointMomentTracking.setForcePaths(forcePaths);

        jointMomentTracking.setAllowUnusedReferences(true);
        jointMomentTracking.setNormalizeTrackingError(true);
        jointMomentTracking.setIgnoreConstrainedCoordinates(true);

        % Zero weight for pelvis residuals
        jointMomentTracking.setWeightForGeneralizedForcePattern('.*pelvis.*', 0);

        % Heavy ankle emphasis
        jointMomentTracking.setWeightForGeneralizedForce('ankle_angle_r_moment', 100);
        jointMomentTracking.setWeightForGeneralizedForce('ankle_angle_l_moment', 100);

        problem.addGoal(jointMomentTracking);
        fprintf('  Joint moment tracking enabled (%s)\n', id_file);
    else
        fprintf('  Joint moment tracking SKIPPED (id_file not found or not specified)\n');
    end

    % Initial state bounds from IK
    coordinatesUpdated = tableProcessor.process(model);
    labels = coordinatesUpdated.getColumnLabels();
    index  = coordinatesUpdated.getNearestRowIndexForTime(t_start);

    BASE_BOUNDS = struct( ...
        'hip_flexion',      [-0.524, 2.094], ...
        'hip_adduction_r',  [-0.05794, 0.24622], ...
        'hip_adduction_l',  [-0.17334, 0.15322], ...
        'hip_rotation_r',   [-0.18024, 0.07086], ...
        'hip_rotation_l',   [-0.16648, 0.03546], ...
        'ankle_angle_r',    [-0.222,  0.2359], ...
        'ankle_angle_l',    [-0.21596, 0.16448], ...
        'subtalar_angle',   [-0.001,  0.001]);
    bound_keys = fieldnames(BASE_BOUNDS);

    for li = 0:labels.size()-1
        label = char(labels.get(li));
        col   = coordinatesUpdated.getDependentColumn(label);
        ref0  = col.get(index);

        if contains(label, '/speed')
            problem.setStateInfo(label, MocoBounds(), MocoInitialBounds(ref0 - 0.1, ref0 + 0.1));
        else
            i_lower = ref0 - 0.05;
            i_upper = ref0 + 0.05;
            gb = [];
            for ki = 1:length(bound_keys)
                if contains(label, bound_keys{ki})
                    gb = BASE_BOUNDS.(bound_keys{ki});
                    break;
                end
            end
            if ~isempty(gb)
                i_lower = max(i_lower, gb(1));
                i_upper = min(i_upper, gb(2));
                problem.setStateInfo(label, MocoBounds(gb(1), gb(2)), MocoInitialBounds(i_lower, i_upper));
            else
                problem.setStateInfo(label, MocoBounds(), MocoInitialBounds(i_lower, i_upper));
            end
        end
    end

    % Solver
    solver = MocoCasADiSolver.safeDownCast(study.updSolver());
    solver.set_transcription_scheme('legendre-gauss-radau-3');
    solver.set_kinematic_constraint_method('Bordalba2023');
    solver.set_optim_convergence_tolerance(1e-3);
    solver.set_optim_constraint_tolerance(1e-4);
    solver.resetProblem(problem);

    guess = solver.createGuess();
    reference_table = tableProcessor.process(model);
    guess.setStatesTrajectory(reference_table);

    num_times = guess.getNumTimes();
    actuators = model.getActuators();
    for i = 0:actuators.getSize()-1
        control_path = char(actuators.get(i).getAbsolutePathString());
        try, guess.appendControl(control_path, Vector(num_times, 0.1)); catch, end
    end
    solver.setGuess(guess);

    solution = study.solve();

    sol_file     = fullfile(out_dir, sprintf('example3DWalking_%s_solution.sto', study_name));
    model_file   = fullfile(out_dir, sprintf('example3DWalking_%s_model.osim', study_name));
    grf_out      = fullfile(out_dir, sprintf('example3DWalking_%s_ground_reactions.sto', study_name));
    moments_file = fullfile(out_dir, sprintf('example3DWalking_%s_joint_moments.sto', study_name));

    solution.write(sol_file);

    % Joint moments via calcGeneralizedForces
    forcePaths = StdVectorString();
    for i = 1:length(contact_forces_r), forcePaths.add(contact_forces_r{i}); end
    for i = 1:length(contact_forces_l), forcePaths.add(contact_forces_l{i}); end
    jointMoments = study.calcGeneralizedForces(solution, forcePaths);
    STOFileAdapter.write(jointMoments, moments_file);
    fprintf('  Joint Moments -> %s\n', moments_file);

    modelSolution = modelProcessor.process();
    modelSolution.initSystem();
    modelSolution.printToXML(model_file);

    externalForcesTableFlat = createExternalLoadsTableForGait(modelSolution, solution, cfRight, cfLeft);
    STOFileAdapter.write(externalForcesTableFlat, grf_out);

    fprintf('  Solution  -> %s\n', sol_file);
    fprintf('  Model     -> %s\n', model_file);
    fprintf('  GRF       -> %s\n', grf_out);
end


function result = ends_with(str, suffix)
    result = length(str) >= length(suffix) && strcmp(str(end-length(suffix)+1:end), suffix);
end
