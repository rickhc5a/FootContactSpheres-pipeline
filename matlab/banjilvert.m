% banjilvert.m
% -----------
% Standalone script to compute SmoothSphereHalfSpaceForce parameters for a
% given sphere configuration, following the analytical method from van Bijlert
% (2025).
%
% Edit the CONFIG block below, then run the script to write contact_force_set.xml.
% The sphere names in sphere_map_force must match the geometry names used in
% patasv12.m.
%
% Run from the main/ directory:
%   cd main
%   run ../translated/banjilvert.m

% ============================================================
% CONFIG
% ============================================================
MASS        = 72.60;   % kg — subject body mass
G           = 9.81;    % m/s^2
GAMMA       = 1.5;     % GRF peak as a multiple of body weight
N_SPHERES   = 6;       % spheres PER FOOT
R           = 0.035;   % sphere radius (m)
X_HAT       = 0.35;    % target relative indentation depth (van Bijlert eq. 12)

STATIC_FRICTION  = 0.8;
DYNAMIC_FRICTION = 0.8;
VISCOUS_FRICTION = 0.5;
TRANSITION_VEL   = 0.2;

B_XHAT    = 9.6;
B_XHATDOT = 8.94;

% Force name -> geometry name mapping (must match patasv12.m output)
sphere_map_force = {'contactHeel',         'contactLateralRearfoot', ...
                    'contactLateralMidfoot','contactMedialMidfoot', ...
                    'contactLateralToe',    'contactMedialToe'};
sphere_map_geo   = {'heel',                'lateralRearfoot', ...
                    'lateralMidfoot',      'medialMidfoot', ...
                    'lateralToe',          'medialToe'};

FLOOR_PATH = '/contactgeometryset/floor';

% ============================================================
% PARAMETER COMPUTATION (van Bijlert 2025)
% ============================================================
E_star   = (3 * MASS * G * GAMMA) / (4 * R^2 * X_HAT^1.5 * N_SPHERES);
E_star_1 = (2^1.5) * E_star;

ALPHA_REF = 2.0;
MASS_REF  = 62.0;
alpha     = ALPHA_REF * (MASS / MASS_REF)^(-1/6);

hertz_smoothing         = B_XHAT / R;
hunt_crossley_smoothing = B_XHATDOT / R^0.5;

% ============================================================
% XML GENERATION
% ============================================================
blocks = {};
sides = {'r', 'l'};
for si = 1:length(sides)
    side = sides{si};
    for fi = 1:length(sphere_map_force)
        force_name = [sphere_map_force{fi} '_' side];
        geo_path   = ['/contactgeometryset/' sphere_map_geo{fi} '_' side];

        block = sprintf(['\t\t\t<SmoothSphereHalfSpaceForce name="%s">\n' ...
            '\t\t\t\t<socket_sphere>%s</socket_sphere>\n' ...
            '\t\t\t\t<socket_half_space>%s</socket_half_space>\n' ...
            '\t\t\t\t<stiffness>%.0f</stiffness>\n' ...
            '\t\t\t\t<dissipation>%.4f</dissipation>\n' ...
            '\t\t\t\t<static_friction>%.17f</static_friction>\n' ...
            '\t\t\t\t<dynamic_friction>%.17f</dynamic_friction>\n' ...
            '\t\t\t\t<viscous_friction>%g</viscous_friction>\n' ...
            '\t\t\t\t<transition_velocity>%.17f</transition_velocity>\n' ...
            '\t\t\t\t<hertz_smoothing>%.0f</hertz_smoothing>\n' ...
            '\t\t\t\t<hunt_crossley_smoothing>%.0f</hunt_crossley_smoothing>\n' ...
            '\t\t\t</SmoothSphereHalfSpaceForce>'], ...
            force_name, geo_path, FLOOR_PATH, ...
            E_star_1, alpha, ...
            STATIC_FRICTION, DYNAMIC_FRICTION, VISCOUS_FRICTION, ...
            TRANSITION_VEL, hertz_smoothing, hunt_crossley_smoothing);
        blocks{end+1} = block; %#ok<SAGROW>
    end
end

xml_content = ['<?xml version="1.0" encoding="UTF-8" ?>' newline ...
    '<OpenSimDocument Version="40600">' newline ...
    sprintf('\t<ForceSet name="contact_force_set">') newline ...
    sprintf('\t\t<objects>') newline ...
    strjoin(blocks, newline) newline ...
    sprintf('\t\t</objects>') newline ...
    sprintf('\t\t<groups />') newline ...
    sprintf('\t</ForceSet>') newline ...
    '</OpenSimDocument>' newline];

fid = fopen('contact_force_set.xml', 'w', 'n', 'UTF-8');
if fid < 0
    error('Cannot open contact_force_set.xml for writing.');
end
fprintf(fid, '%s', xml_content);
fclose(fid);

fprintf('XML generado exitosamente siguiendo el template.\n');
fprintf('E* = %.2f  |  E*_1 = %.2f  |  alpha = %.4f\n', E_star, E_star_1, alpha);
fprintf('hertz_smoothing = %.0f  |  hunt_crossley_smoothing = %.0f\n', ...
    hertz_smoothing, hunt_crossley_smoothing);
