% patasv12.m
% -----------
% Generates foot-ground contact sphere configurations for OpenSim, sweeping
% over wedge angles (0-8 deg) for a given number of spheres per foot.
%
% For each N x angle combination, creates a folder N{n}_{angle}/ containing:
%   contactGeometrySet_{n}_{angle}.xml
%   contactForceSet_{n}_{angle}.xml
%   foot_spheres_N{n}_{angle}.png
%   1_scaledH_hammer2010_UL_contact{n}_{angle}.osim
%
% Sphere placement:
%   N=6, 8, 12 — hardcoded anatomy-based positions
%   N=10        — K-means clustering on plantar point cloud
%
% Requirements: Statistics and Machine Learning Toolbox (kmeans),
%               load_vtp.m in the same folder or on the path.
%               .vtp files must be in ASCII format (run vtpbinary2ascii.m first).
%
% Run from the patas/ directory:
%   cd patas
%   N_SPHERES = 8; ANGLES = 1:8; run ../translated/patasv12.m

import org.opensim.modeling.*;

% ─── CONFIG (edit these) ─────────────────────────────────────────────────────
N_SPHERES = 6;                  % spheres per foot (3, 6, 8, 10, or 12)
METHOD    = 'falisse';          % 'falisse' or 'matematica'
ANGLES    = 1:8;                % wedge angles in degrees
% ─────────────────────────────────────────────────────────────────────────────

SCRIPT_DIR = fileparts(mfilename('fullpath'));
OSIM_IN    = fullfile(SCRIPT_DIR, '1_scaledH_hammer2010_UL.osim');

MAX_RADIUS = 0.032;
MIN_RADIUS = 0.020;
ALPHA_PARAM = 0.04;   % alpha-shape tightness
M_BODY = 72.6;        % subject mass (kg)

X_HEEL_END   = 0.06;
X_TOES_START = 0.179;

% ── 1. Load geometry ─────────────────────────────────────────────────────────
scales     = [1.099703478852327, 1.1268172390232305, 0.82221575850182149];
mtp_offset = [0.19662698201879605, -0.0022536344780464609, 0.00088799301918196722];

% load_vtp.m must be on the MATLAB path (put it in the same folder or add to path)
foot_pts = load_vtp(fullfile(SCRIPT_DIR, 'Geometry', 'foot.vtp'),   scales);
toes_pts = load_vtp(fullfile(SCRIPT_DIR, 'Geometry', 'bofoot.vtp'), scales);
toes_pts = toes_pts + mtp_offset;
all_pts  = [foot_pts; toes_pts];
all_2d   = all_pts(:, [1 3]);   % plantar view: col1=AP (X), col2=ML (Z)

% 2nd-percentile Y to find plantar surface, ignoring stray mesh vertices
min_y_calcn = prctile(foot_pts(:, 2), 2);
min_y_toes  = prctile(toes_pts(:, 2) - mtp_offset(2), 2);
Y_BOTTOM    = min(min_y_calcn, min_y_toes);

fprintf('DEBUG: Plantar surface Y = %.6f m (calcn: %.6f, toes: %.6f)\n', ...
    Y_BOTTOM, min_y_calcn, min_y_toes);

% Sphere radius decreases with N to avoid overlaps
switch N_SPHERES
    case 6,  r = 0.032;
    case 8,  r = 0.028;
    case 10, r = 0.024;
    case 12, r = 0.020;
    otherwise
        r = max(MIN_RADIUS, min(MAX_RADIUS, MAX_RADIUS * (6.0 / N_SPHERES)^0.25));
end

% ── 2. Alpha-shape boundary ───────────────────────────────────────────────────
% Use MATLAB built-in alphaShape (requires R2014b+)
shp = alphaShape(all_2d(:,1), all_2d(:,2), ALPHA_PARAM);
inside_mask = inShape(shp, all_2d(:,1), all_2d(:,2));
interior_2d = all_2d(inside_mask, :);

% Boundary polygon for visualization
[bf, bv] = boundaryFacets(shp);
sil_pts = bv;   % Mx2 boundary vertices

% ── 3. Sphere placement ───────────────────────────────────────────────────────
special_data_original = [];  % will hold struct array for N=6,8,12

if N_SPHERES == 6
    sd = { ...
        -0.005, -0.005, 'heel_r',            'calcn_r'; ...
         0.055, -0.005, 'lateralRearfoot_r', 'calcn_r'; ...
         0.120, -0.005, 'lateralMidfoot_r',  'calcn_r'; ...
         0.015,  0.035, 'lateralToe_r',      'toes_r';  ...
         0.050, -0.015, 'medialToe_r',       'toes_r';  ...
         0.170, -0.005, 'medialMidfoot_r',   'calcn_r'};

elseif N_SPHERES == 8
    sd = { ...
        -0.005, -0.005, 'Center_Heel_r',   'calcn_r'; ...
         0.035,  0.009, 'Lateral_Arch_r',  'calcn_r'; ...
         0.042, -0.018, 'MedialArch_r',    'calcn_r'; ...
         0.110,  0.020, 'LateralArch_2_r', 'calcn_r'; ...
         0.120,  0.000, 'MedialArch_2_r',  'calcn_r'; ...
         0.130, -0.020, 'LateralToes_r',   'calcn_r'; ...
         0.190 - mtp_offset(1),  0.025, 'MedialToes_r',    'toes_r'; ...
         0.210 - mtp_offset(1), -0.010, 'LateralToes_2_r', 'toes_r'};

elseif N_SPHERES == 12
    sd = { ...
         0.002, -0.005, 'CenterHeel_r',    'calcn_r'; ...
         0.040,  0.007, 'LateralHeel_r',   'calcn_r'; ...
         0.037, -0.016, 'MedialHeel_r',    'calcn_r'; ...
         0.100,  0.020, 'LateralArch_r',   'calcn_r'; ...
         0.110,  0.000, 'MedialArch_r',    'calcn_r'; ...
         0.120, -0.020, 'LateralArch_2_r', 'calcn_r'; ...
         0.160,  0.000, 'MedialArch_2_r',  'calcn_r'; ...
         0.190 - mtp_offset(1),  0.025, 'LateralToes_r',   'toes_r'; ...
         0.200 - mtp_offset(1),  0.010, 'MedialToes_r',    'toes_r'; ...
         0.210 - mtp_offset(1), -0.015, 'LateralToes_2_r', 'toes_r'; ...
         0.250 - mtp_offset(1),  0.013, 'LateralToes_3_r', 'toes_r'; ...
         0.260 - mtp_offset(1), -0.012, 'MedialToes_2_r',  'toes_r'};
else
    sd = [];
end

if ~isempty(sd)
    % Convert to global frame for center detection
    centers = zeros(size(sd, 1), 2);
    for i = 1:size(sd, 1)
        lx = sd{i,1}; lz = sd{i,2};
        body = sd{i,4};
        if contains(body, 'toes')
            centers(i,:) = [lx + mtp_offset(1), lz + mtp_offset(3)];
        else
            centers(i,:) = [lx, lz];
        end
    end
    special_data_original = sd;
else
    % K-means clustering for other N values
    centers = place_spheres_kmeans(interior_2d, N_SPHERES, X_HEEL_END, X_TOES_START);
end

% Sort centers by X (anterior-posterior)
[~, sort_idx] = sort(centers(:, 1));
centers = centers(sort_idx, :);
if ~isempty(special_data_original)
    special_data_original = special_data_original(sort_idx, :);
end

% ── 4. Contact parameters ─────────────────────────────────────────────────────
if strcmp(METHOD, 'falisse')
    params = contact_params_falisse(M_BODY, r, N_SPHERES);
else
    params = contact_params_matematica(M_BODY, r, N_SPHERES);
end

% ── 5. Main loop: iterate over wedge angles ───────────────────────────────────
INDENT = '            ';

fprintf('\n%s\n', repmat('#', 1, 60));
fprintf('  SWEEP: N=%d | r=%.3f cm | method=%s\n', N_SPHERES, r*100, METHOD);
fprintf('  Angles: '); fprintf('%d ', ANGLES); fprintf('\n');
fprintf('%s\n\n', repmat('#', 1, 60));

for ai = 1:length(ANGLES)
    angulo_deg = ANGLES(ai);
    angulo_rad = deg2rad(double(angulo_deg));
    tag     = sprintf('%d_%d', N_SPHERES, angulo_deg);
    out_dir = fullfile(SCRIPT_DIR, sprintf('N%s', tag));
    if ~exist(out_dir, 'dir'), mkdir(out_dir); end

    fprintf('\n%s\n', repmat('=', 1, 55));
    fprintf(' Angle = %d deg  |  N=%d  |  r=%.3f cm\n', angulo_deg, N_SPHERES, r*100);
    fprintf(' Folder: %s\n', out_dir);
    fprintf('%s\n', repmat('=', 1, 55));

    % Compute per-sphere positions for this angle
    sphere_info = {};
    name_count  = struct();

    for ci = 1:size(centers, 1)
        x = centers(ci, 1);
        z = centers(ci, 2);

        if ~isempty(special_data_original) && (N_SPHERES == 6 || N_SPHERES == 8 || N_SPHERES == 12)
            full_name_r = special_data_original{ci, 3};
            body_r      = special_data_original{ci, 4};
            name_r = full_name_r;
            name_l = strrep(full_name_r, '_r', '_l');
            body_l = strrep(body_r, '_r', '_l');
            is_toes = contains(body_r, 'toes');
        else
            zone = get_zone(x, X_HEEL_END, X_TOES_START);
            if z > 0.005, sub = 'Lateral';
            elseif z < -0.005, sub = 'Medial';
            else, sub = 'Center';
            end
            base = [sub zone];
            if ~isfield(name_count, base), name_count.(base) = 0; end
            name_count.(base) = name_count.(base) + 1;
            if name_count.(base) > 1
                suffix = sprintf('_%d', name_count.(base));
            else
                suffix = '';
            end
            name_r = [base suffix '_r'];
            name_l = [base suffix '_l'];
            zone_bodies = struct('Heel','calcn','Arch','calcn','Toes','toes');
            body_r = [zone_bodies.(zone) '_r'];
            body_l = [zone_bodies.(zone) '_l'];
            is_toes = strcmp(zone_bodies.(zone), 'toes');
        end

        if is_toes
            lx = x - mtp_offset(1);
            lz = z - mtp_offset(3);
        else
            lx = x;
            lz = z;
        end

        % Wedge tilt: rotate around heel; posterior spheres rise, anterior drop
        delta_y = (X_TOES_START - x) * tan(angulo_rad);
        ly = Y_BOTTOM + (r - 0.020) - delta_y;

        loc_r = [lx, ly,  lz];
        loc_l = [lx, ly, -lz];

        sphere_info{end+1} = struct('name_r', name_r, 'name_l', name_l, ...
            'body_r', body_r, 'body_l', body_l, ...
            'loc_r', loc_r, 'loc_l', loc_l); %#ok<SAGROW>
    end

    % 6.1 Write ContactGeometrySet XML
    xml_geom_out = fullfile(out_dir, sprintf('contactGeometrySet_%s.xml', tag));
    fid = fopen(xml_geom_out, 'w', 'n', 'UTF-8');
    fprintf(fid, '<?xml version="1.0" encoding="UTF-8" ?>\n');
    fprintf(fid, '<OpenSimDocument Version="40600">\n');
    fprintf(fid, '\t<ContactGeometrySet name="contactgeometryset">\n');
    fprintf(fid, '\t\t<objects>\n');
    % Floor
    fprintf(fid, '%s<ContactHalfSpace name="floor">\n', INDENT);
    fprintf(fid, '%s    <socket_frame>/ground</socket_frame>\n', INDENT);
    fprintf(fid, '%s    <orientation>0 0 -1.5707963267948966</orientation>\n', INDENT);
    fprintf(fid, '%s    <Appearance>\n', INDENT);
    fprintf(fid, '%s        <visible>true</visible>\n', INDENT);
    fprintf(fid, '%s        <color>0 1 1</color>\n', INDENT);
    fprintf(fid, '%s        <SurfaceProperties><representation>2</representation></SurfaceProperties>\n', INDENT);
    fprintf(fid, '%s    </Appearance>\n', INDENT);
    fprintf(fid, '%s</ContactHalfSpace>\n', INDENT);
    % Right spheres
    for si = 1:length(sphere_info)
        info = sphere_info{si};
        write_sphere_xml(fid, info.name_r, info.body_r, info.loc_r, r, INDENT);
    end
    % Left spheres
    for si = 1:length(sphere_info)
        info = sphere_info{si};
        write_sphere_xml(fid, info.name_l, info.body_l, info.loc_l, r, INDENT);
    end
    fprintf(fid, '\t\t</objects>\n\t\t<groups />\n\t</ContactGeometrySet>\n</OpenSimDocument>\n');
    fclose(fid);
    fprintf('  OK Geometry -> %s\n', sprintf('contactGeometrySet_%s.xml', tag));

    % 6.2 Write ContactForceSet XML
    xml_force_out = fullfile(out_dir, sprintf('contactForceSet_%s.xml', tag));
    fid = fopen(xml_force_out, 'w', 'n', 'UTF-8');
    fprintf(fid, '<?xml version="1.0" encoding="UTF-8" ?>\n');
    fprintf(fid, '<OpenSimDocument Version="40600">\n');
    fprintf(fid, '\t<ForceSet name="contact_force_set">\n');
    fprintf(fid, '\t\t<objects>\n');
    for si = 1:length(sphere_info)
        info = sphere_info{si};
        write_force_xml(fid, info.name_r, params);
    end
    for si = 1:length(sphere_info)
        info = sphere_info{si};
        write_force_xml(fid, info.name_l, params);
    end
    fprintf(fid, '\t\t</objects>\n\t\t<groups />\n\t</ForceSet>\n</OpenSimDocument>\n');
    fclose(fid);
    fprintf('  OK Forces   -> %s\n', sprintf('contactForceSet_%s.xml', tag));

    % 7. Inject contacts into OpenSim model
    osim_out = fullfile(out_dir, sprintf('1_scaledH_hammer2010_UL_contact%s.osim', tag));
    model = Model(OSIM_IN);
    model.setName(sprintf('Hammer2010_UL_contact%s', tag));

    contact_set = ContactGeometrySet(xml_geom_out);
    for i = 0:contact_set.getSize()-1
        model.addContactGeometry(contact_set.get(i).clone());
    end

    floor_hs = ContactHalfSpace.safeDownCast(model.getContactGeometrySet().get('floor'));

    for si = 1:length(sphere_info)
        info = sphere_info{si};
        for ni_side = 1:2
            if ni_side == 1, sname = info.name_r; else, sname = info.name_l; end
            sphere = ContactSphere.safeDownCast(model.getContactGeometrySet().get(sname));
            force  = SmoothSphereHalfSpaceForce(sprintf('contact_%s', sname), sphere, floor_hs);
            force.set_stiffness(params.stiffness);
            force.set_dissipation(params.dissipation);
            force.set_static_friction(params.static_friction);
            force.set_dynamic_friction(params.dynamic_friction);
            force.set_viscous_friction(params.viscous_friction);
            force.set_transition_velocity(params.transition_velocity);
            force.set_constant_contact_force(params.constant_contact_force);
            force.set_hertz_smoothing(params.hertz_smoothing);
            force.set_hunt_crossley_smoothing(params.hunt_crossley_smoothing);
            force.connectSocket_half_space(floor_hs);
            force.connectSocket_sphere(sphere);
            model.addForce(force);
        end
    end

    model.finalizeConnections();
    model.printToXML(osim_out);
    fprintf('  OK OSIM     -> %s\n', sprintf('1_scaledH_hammer2010_UL_contact%s.osim', tag));

    % 8. Visualization
    fig = figure('Color', 'w', 'Position', [100 100 1200 600]);
    ax  = axes(fig);
    title(ax, sprintf('N=%d  |  angle=%d deg  |  r=%.3f cm  |  method=%s', ...
        N_SPHERES, angulo_deg, r*100, METHOD), 'FontSize', 10, 'FontWeight', 'bold');

    % Draw boundary
    pgon = polyshape(sil_pts(:,1), sil_pts(:,2));
    plot(ax, pgon, 'FaceColor', [0.9 0.9 0.9], 'EdgeColor', 'k', 'LineWidth', 1.8);
    hold(ax, 'on');

    % Zone lines
    xline(ax, X_HEEL_END,   '--', 'Color', [0.13 0.67 0.13], 'LineWidth', 1.2, 'Alpha', 0.8);
    xline(ax, X_TOES_START, '--', 'Color', [0.27 0.27 1.00], 'LineWidth', 1.2, 'Alpha', 0.8);

    % Draw spheres
    theta = linspace(0, 2*pi, 60);
    for si = 1:length(sphere_info)
        info = sphere_info{si};
        if contains(info.body_r, 'toes')
            cx = info.loc_r(1) + mtp_offset(1);
            cz = info.loc_r(3) + mtp_offset(3);
        else
            cx = info.loc_r(1);
            cz = info.loc_r(3);
        end
        if contains(info.body_r, 'calcn')
            ec = [0.10 0.10 0.18];
        else
            ec = [0.80 0.33 0.00];
        end
        fill(ax, cx + r*cos(theta), cz + r*sin(theta), 'w', ...
            'FaceAlpha', 0.35, 'EdgeColor', ec, 'LineWidth', 1.3);
        plot(ax, cx, cz, '.', 'Color', ec, 'MarkerSize', 10);
        text(ax, cx, cz, sprintf('%s\nly=%.2fcm', strrep(info.name_r,'_r',''), info.loc_r(2)*100), ...
            'FontSize', 5, 'HorizontalAlignment', 'center', 'Color', ec);
    end

    axis(ax, 'equal');
    xlabel(ax, 'X (m) — posterior -> anterior', 'FontSize', 8);
    ylabel(ax, 'Z (m) — lateral (+) / medial (-)', 'FontSize', 8);
    grid(ax, 'on');

    png_out = fullfile(out_dir, sprintf('foot_spheres_N%s.png', tag));
    exportgraphics(fig, png_out, 'Resolution', 300);
    close(fig);
    fprintf('  OK PNG      -> %s\n', sprintf('foot_spheres_N%s.png', tag));
end

fprintf('\n%s\n', repmat('#', 1, 60));
fprintf('  DONE — %d angles generated for N=%d\n', length(ANGLES), N_SPHERES);
fprintf('%s\n', repmat('#', 1, 60));


% ─── Local helper functions ────────────────────────────────────────────────────

function zone = get_zone(x, x_heel_end, x_toes_start)
    if x <= x_heel_end,      zone = 'Heel';
    elseif x < x_toes_start, zone = 'Arch';
    else,                    zone = 'Toes';
    end
end


function centers = place_spheres_kmeans(interior_2d, n_spheres, x_heel_end, x_toes_start)
% Place spheres using K-means per anatomical zone.
    zone_names  = {'Heel', 'Arch', 'Toes'};
    zone_bodies = struct('Heel','calcn','Arch','calcn','Toes','toes');

    % Sphere count per zone
    remaining  = n_spheres - 1;
    arch_count = ceil(remaining * 0.55);
    counts = struct('Heel', 1, 'Arch', arch_count, 'Toes', remaining - arch_count);
    if n_spheres == 10, counts = struct('Heel',1,'Arch',5,'Toes',4); end
    if n_spheres == 12, counts = struct('Heel',1,'Arch',6,'Toes',5); end

    centers = [];
    for zi = 1:length(zone_names)
        zname = zone_names{zi};
        nz = counts.(zname);
        if nz == 0, continue; end

        if strcmp(zname, 'Heel')
            mask = interior_2d(:,1) <= x_heel_end;
        elseif strcmp(zname, 'Arch')
            mask = interior_2d(:,1) > x_heel_end & interior_2d(:,1) < x_toes_start;
        else
            mask = interior_2d(:,1) >= x_toes_start;
        end
        zone_pts = interior_2d(mask, :);
        if size(zone_pts,1) < nz, zone_pts = interior_2d; end

        if strcmp(zname, 'Heel')
            x_p40 = prctile(zone_pts(:,1), 40);
            post  = zone_pts(zone_pts(:,1) <= x_p40, :);
            if isempty(post), post = zone_pts; end
            centers(end+1,:) = mean(post); %#ok<AGROW>
        else
            xs = linspace(min(zone_pts(:,1)) + 0.005, max(zone_pts(:,1)) - 0.005, nz);
            seeds = zeros(nz, 2);
            for i = 1:nz
                sub = zone_pts(abs(zone_pts(:,1) - xs(i)) < 0.015, :);
                if isempty(sub), sub = zone_pts; end
                if mod(i, 2) == 1
                    [~, idx] = max(sub(:,2));
                else
                    [~, idx] = min(sub(:,2));
                end
                seeds(i,:) = sub(idx,:);
            end
            opts = statset('UseParallel', false);
            [~, c] = kmeans(zone_pts, nz, 'Start', seeds, 'MaxIter', 500, 'Options', opts);
            centers = [centers; c]; %#ok<AGROW>
        end
    end
end


function params = contact_params_falisse(M_b, R_b, n_b)
% Scale contact parameters from Falisse 2022 reference (62 kg, N=6, R=0.032 m)
    M_a = 62.0; R_a = 0.032; n_a = 6;
    E1_a = 1.0e6; alpha_a = 2.0;
    bd_a = 300.0; bv_a = 50.0;
    params.stiffness               = (M_b/M_a) * (n_a/n_b) * ((R_a/R_b)^2) * E1_a;
    params.dissipation             = alpha_a * ((R_a/R_b)^0.5);
    params.static_friction         = 0.8;
    params.dynamic_friction        = 0.8;
    params.viscous_friction        = 0.5;
    params.transition_velocity     = 0.2;
    params.constant_contact_force  = (R_b * 0.05)^2;
    params.hertz_smoothing         = bd_a * (R_a / R_b);
    params.hunt_crossley_smoothing = bv_a * ((R_a / R_b)^0.5);
end


function params = contact_params_matematica(M, R, n_spheres_per_foot)
% Analytically derived contact parameters (van Bijlert 2025)
    gamma  = 1.2;
    x_hat  = 0.16;
    e_star = (3 * M * 9.81 * gamma) / (4 * R^2 * x_hat^1.5 * n_spheres_per_foot);
    alpha  = 2.0 * ((0.032 / R)^0.5);
    params.stiffness               = e_star * (2^1.5);
    params.dissipation             = alpha;
    params.static_friction         = 0.8;
    params.dynamic_friction        = 0.8;
    params.viscous_friction        = 0.5;
    params.transition_velocity     = 0.2;
    params.constant_contact_force  = (R * 0.05)^2;
    params.hertz_smoothing         = 10.0 / R;
    params.hunt_crossley_smoothing = 9.0 / (R^0.5);
end


function write_sphere_xml(fid, name, body, loc, radius, INDENT)
    fprintf(fid, '%s<ContactSphere name="%s">\n', INDENT, name);
    fprintf(fid, '%s    <socket_frame>/bodyset/%s</socket_frame>\n', INDENT, body);
    fprintf(fid, '%s    <location>%g %g %g</location>\n', INDENT, loc(1), loc(2), loc(3));
    fprintf(fid, '%s    <Appearance>\n', INDENT);
    fprintf(fid, '%s        <visible>true</visible>\n', INDENT);
    fprintf(fid, '%s        <color>0 1 1</color>\n', INDENT);
    fprintf(fid, '%s        <SurfaceProperties><representation>2</representation></SurfaceProperties>\n', INDENT);
    fprintf(fid, '%s    </Appearance>\n', INDENT);
    fprintf(fid, '%s    <radius>%g</radius>\n', INDENT, radius);
    fprintf(fid, '%s</ContactSphere>\n', INDENT);
end


function write_force_xml(fid, sphere_name, params)
    fprintf(fid, '\t\t\t<SmoothSphereHalfSpaceForce name="contact_%s">\n', sphere_name);
    fprintf(fid, '\t\t\t\t<socket_sphere>/contactgeometryset/%s</socket_sphere>\n', sphere_name);
    fprintf(fid, '\t\t\t\t<socket_half_space>/contactgeometryset/floor</socket_half_space>\n');
    fprintf(fid, '\t\t\t\t<stiffness>%g</stiffness>\n', params.stiffness);
    fprintf(fid, '\t\t\t\t<dissipation>%g</dissipation>\n', params.dissipation);
    fprintf(fid, '\t\t\t\t<static_friction>%g</static_friction>\n', params.static_friction);
    fprintf(fid, '\t\t\t\t<dynamic_friction>%g</dynamic_friction>\n', params.dynamic_friction);
    fprintf(fid, '\t\t\t\t<viscous_friction>%g</viscous_friction>\n', params.viscous_friction);
    fprintf(fid, '\t\t\t\t<transition_velocity>%g</transition_velocity>\n', params.transition_velocity);
    fprintf(fid, '\t\t\t\t<hertz_smoothing>%g</hertz_smoothing>\n', params.hertz_smoothing);
    fprintf(fid, '\t\t\t\t<hunt_crossley_smoothing>%g</hunt_crossley_smoothing>\n', params.hunt_crossley_smoothing);
    fprintf(fid, '\t\t\t</SmoothSphereHalfSpaceForce>\n');
end
