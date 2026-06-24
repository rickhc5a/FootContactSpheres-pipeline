% esferas.m
% =========
% One-off utility to port contact sphere positions from the Rajagopal model
% body frame to the Hammer2010 body frame via a pure rotation sampled at
% midstance (t=0.65 s, foot-flat pose).
%
%   pos_hammer = R_body_to_ground' * pos_rajagopal
%
% Run from the main/ directory:
%   cd main
%   run ../translated/esferas.m
%
% Input files (main/input/):
%   nick_ContactGeometrySet.xml
%   nick_ContactForceSet.xml
%   nick_ExpressionBasedCoordinateForceSet.xml
%
% Outputs (main/input/):
%   hammer_ContactGeometrySet.xml
%   hammer_with_corrected_spheres.osim

import org.opensim.modeling.*;

% ─── CONFIG ───────────────────────────────────────────────────────────────────
HAMMER_MODEL   = fullfile('input', '1_scaledH_hammer2010_UL.osim');
HAMMER_IK      = fullfile('input', 'coordinates.mot');
HAMMER_IK_DEG  = true;

INPUT_GEOM_XML  = fullfile('input', 'nick_ContactGeometrySet.xml');
INPUT_FORCE_XML = fullfile('input', 'nick_ContactForceSet.xml');
EXPRESSION_XML  = fullfile('input', 'nick_ExpressionBasedCoordinateForceSet.xml');

OUTPUT_GEOM_XML = fullfile('input', 'hammer_ContactGeometrySet.xml');
OUTPUT_MODEL    = 'hammer_with_corrected_spheres.osim';

T_MIDSTANCE = 0.65;
% ──────────────────────────────────────────────────────────────────────────────

% 1. Load model at midstance to get body rotations
fprintf('Loading Hammer2010...\n');
model = Model(HAMMER_MODEL);
model.initSystem();
state = model.initSystem();
state = set_state_from_ik(model, state, HAMMER_IK, T_MIDSTANCE, HAMMER_IK_DEG);
fprintf('  Pose at t = %.2f s\n', T_MIDSTANCE);

% 2. Get rotation matrices for each foot body
foot_bodies = {'calcn_r', 'calcn_l', 'toes_r', 'toes_l'};
rotations = struct();
for bi = 1:length(foot_bodies)
    bname = foot_bodies{bi};
    R = get_body_rotation(model, state, bname);
    rotations.(bname) = R;
    y_axis = R(:, 2);
    tilt = rad2deg(acos(max(-1.0, min(1.0, y_axis(2)))));
    fprintf('  %s: Y-axis tilt from vertical = %.1f deg\n', bname, tilt);
end

% 3. Rotate sphere positions (parse/modify XML via DOM)
fprintf('\nRotating spheres...\n');
dom = xmlread(INPUT_GEOM_XML);
spheres = dom.getElementsByTagName('ContactSphere');

for si = 0:spheres.getLength()-1
    sphere = spheres.item(si);
    name = char(sphere.getAttribute('name'));

    socket_nodes = sphere.getElementsByTagName('socket_frame');
    if socket_nodes.getLength() == 0, continue; end
    socket_text = strtrim(char(socket_nodes.item(0).getTextContent()));
    parts = strsplit(socket_text, '/');
    body_name = parts{end};

    if ~isfield(rotations, body_name), continue; end   % floor halfspace — skip

    loc_nodes = sphere.getElementsByTagName('location');
    if loc_nodes.getLength() == 0, continue; end
    loc_text = strtrim(char(loc_nodes.item(0).getTextContent()));
    pos_nick = str2double(strsplit(loc_text))';   % 3x1

    R = rotations.(body_name);
    pos_hammer = R' * pos_nick;

    fprintf('  %-30s [%+.4f, %+.4f, %+.4f]  ->  [%+.4f, %+.4f, %+.4f]\n', ...
        name, pos_nick(1), pos_nick(2), pos_nick(3), ...
        pos_hammer(1), pos_hammer(2), pos_hammer(3));

    new_text = sprintf('%.6f %.6f %.6f', pos_hammer(1), pos_hammer(2), pos_hammer(3));
    loc_nodes.item(0).setTextContent(new_text);
end

xmlwrite(OUTPUT_GEOM_XML, dom);
fprintf('\n-> %s\n', OUTPUT_GEOM_XML);

% 4. Build .osim for visual verification
fprintf('\nBuilding verification model...\n');
model_out = Model(HAMMER_MODEL);
model_out.initSystem();

expr_set = ForceSet(EXPRESSION_XML);
for i = 0:expr_set.getSize()-1
    model_out.addComponent(expr_set.get(i).clone());
end

cg_set = ContactGeometrySet(OUTPUT_GEOM_XML);
for i = 0:cg_set.getSize()-1
    model_out.addContactGeometry(cg_set.get(i).clone());
end

cf_set = ForceSet(INPUT_FORCE_XML);
for i = 0:cf_set.getSize()-1
    model_out.addComponent(cf_set.get(i).clone());
end

model_out.finalizeConnections();
model_out.printToXML(OUTPUT_MODEL);
fprintf('-> %s\n', OUTPUT_MODEL);
fprintf('\nOpen in GUI, load IK, check spheres sit flat on the ground.\n');
fprintf('If good, use %s in Moco WITHOUT the +0.02 loop.\n', OUTPUT_GEOM_XML);


% ─── Local helper functions ───────────────────────────────────────────────────

function R = get_body_rotation(model, state, body_name)
% Returns the 3x3 rotation matrix R such that v_global = R * v_body.
    body  = model.getBodySet().get(body_name);
    xform = body.getTransformInGround(state);
    R_osim = xform.R();
    R = zeros(3, 3);
    for i = 0:2
        for j = 0:2
            R(i+1, j+1) = R_osim.get(i, j);
        end
    end
end


function state = set_state_from_ik(model, state, ik_file, t_target, in_degrees)
% Set model state to the IK frame nearest to t_target.
    import org.opensim.modeling.*;

    table = TimeSeriesTable(ik_file);
    time_col = table.getIndependentColumn();
    n = time_col.size();
    times = zeros(n, 1);
    for i = 0:n-1
        times(i+1) = time_col.get(i);
    end
    [~, idx_m] = min(abs(times - t_target));
    idx = idx_m - 1;   % OpenSim uses 0-based indexing

    coords = model.getCoordinateSet();
    for i = 0:coords.getSize()-1
        coord = coords.get(i);
        cname = char(coord.getName());
        try
            col   = table.getDependentColumn(cname);
            value = col.get(idx);
            if in_degrees && coord.getMotionType() ~= Coordinate.MotionType_Translational
                value = deg2rad(value);
            end
            coord.setValue(state, value);
        catch
            % coordinate not in IK file — skip
        end
    end

    model.assemble(state);
    model.realizePosition(state);
end
