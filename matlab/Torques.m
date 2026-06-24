% Torques.m
% ----------
% Compares simulated joint moments against inverse dynamics (ID) reference for
% all angle variants of a single sphere count.
%
% Reads from the Moco solution (*_solution.sto) and scales reserve actuator
% signals by optimal_force to convert normalized controls to N.m.
%
% Edit COND and VARIANTS at the top to switch configuration.
%
% Run from the plots/ directory:
%   cd plots
%   run ../translated/Torques.m

% ─── CONFIG ──────────────────────────────────────────────────────────────────
COND         = 'N8';
VARIANTS     = [11];       % angle variants to compare
OPTIMAL_FORCE = 500;       % N — reserve actuator optimal force
BODY_MASS     = 72.60;     % kg
T_START       = 0.57;
T_END         = 1.60;
% ─────────────────────────────────────────────────────────────────────────────

SCRIPT_DIR       = fileparts(mfilename('fullpath'));
ID_FILE_PATH     = fullfile(SCRIPT_DIR, '..', 'main', 'input', 'id_original.sto');
BASE_RESULTS_DIR = fullfile(SCRIPT_DIR, '..', 'results');

fprintf('ID:       %s\n', ID_FILE_PATH);
fprintf('Results:  %s\n', BASE_RESULTS_DIR);

plot_joint_comparison(VARIANTS, BASE_RESULTS_DIR, ID_FILE_PATH, ...
    COND, T_START, T_END, OPTIMAL_FORCE, BODY_MASS, ...
    sprintf('torques_%s_grados.png', COND));


% ─── Local functions ──────────────────────────────────────────────────────────

function plot_joint_comparison(variants, results_base_dir, id_file, cond, ...
    t_start, t_end, optimal_force, body_mass, save_path)

    df_id = read_opensim_sto(id_file);
    mask_id = df_id.time >= t_start & df_id.time <= t_end;
    t_id = df_id.time(mask_id);

    % {sol_col (reserve path), ID col, title, [y_min y_max], mirror}
    joints = { ...
        '/forceset/reserve_jointset_hip_r_hip_adduction_r',  'hip_adduction_r_moment',  'Hip adduc R',  [-0.5, 1.0], true; ...
        '/forceset/reserve_jointset_knee_r_knee_angle_r',    'knee_angle_r_moment',     'Knee Right',   [-1.2, 0.8], true; ...
        '/forceset/reserve_jointset_hip_r_hip_flexion_r',    'hip_flexion_r_moment',    'Hip flex R',   [-1.0, 1.5], false; ...
        '/forceset/reserve_jointset_ankle_r_ankle_angle_r',  'ankle_angle_r_moment',    'Ankle Right',  [-2.0, 0.5], false};

    colors_v = {[0.39 0.40 0.95], [0.96 0.62 0.04], [0.06 0.72 0.51], [0.86 0.15 0.15], ...
                [0.55 0.36 0.96], [0.02 0.71 0.83], [0.93 0.28 0.60]};
    color_id = [0.12 0.16 0.24];

    fig  = figure('Position', [50 50 1400 1000], 'Color', 'w');

    for i = 1:size(joints, 1)
        col_moco = joints{i, 1};
        col_id   = joints{i, 2};
        ttl      = joints{i, 3};
        ylim_v   = joints{i, 4};
        mirror   = joints{i, 5};

        ax = subplot(2, 2, i);
        hold on;

        % ID reference
        col_field = matlab.lang.makeValidName(col_id);
        if isfield(df_id, col_field)
            id_data = df_id.(col_field)(mask_id) / body_mass;
            if mirror, id_data = -id_data; end
            plot(ax, t_id, id_data, '--', 'Color', color_id, 'LineWidth', 2.5, ...
                'DisplayName', 'ID Experimental');
        end

        % Moco simulations
        for vi = 1:length(variants)
            v = variants(vi);
            file_path = fullfile(results_base_dir, sprintf('%s_%d', cond, v), ...
                'example3DWalking_torque_driven_tracking_solution.sto');
            if ~exist(file_path, 'file')
                fprintf('Warning: file not found for %s_%d\n', cond, v);
                continue;
            end

            df_moco = read_opensim_sto(file_path);
            mask_m  = df_moco.time >= t_start & df_moco.time <= t_end;
            col_field_moco = matlab.lang.makeValidName(col_moco);

            if ~isfield(df_moco, col_field_moco)
                % Try to find a matching field with partial name
                fnames = fieldnames(df_moco);
                match  = fnames(contains(fnames, matlab.lang.makeValidName(col_id(max(1,end-20):end))));
                if isempty(match), continue; end
                col_field_moco = match{1};
            end

            moco_data = (df_moco.(col_field_moco)(mask_m) * optimal_force) / body_mass;
            if mirror, moco_data = -moco_data; end

            clr = colors_v{mod(vi-1, length(colors_v)) + 1};
            plot(ax, df_moco.time(mask_m), moco_data, 'Color', clr, 'LineWidth', 2, ...
                'DisplayName', sprintf('%s_%d', cond, v));
        end

        yline(ax, 0, '-', 'Color', 'k', 'LineWidth', 0.5, 'Alpha', 0.3);
        ylim(ax, ylim_v);
        xlim(ax, [t_start, t_end]);
        title(ax, ttl, 'FontSize', 12, 'FontWeight', 'bold');
        ax.Box = 'off';

        if i >= 3, xlabel(ax, 'Time (s)'); end
        if mod(i,2) == 1, ylabel(ax, 'Moment (N.m/kg)'); end
        if i == 1
            legend(ax, 'show', 'FontSize', 8, 'Box', 'on', 'Location', 'best', 'NumColumns', 2);
        end
    end

    sgtitle(fig, sprintf('Comparison of %s Sphere Variants vs Experimental ID\n(Normalized by %.2f kg)', ...
        cond, body_mass), 'FontSize', 14, 'FontWeight', 'bold');

    if ~isempty(save_path)
        exportgraphics(fig, save_path, 'Resolution', 150);
        fprintf('Saved: %s\n', save_path);
    end
end


function T = read_opensim_sto(file_path)
% Read OpenSim .sto file into a MATLAB table.
    fid = fopen(file_path, 'r');
    lines = {};
    tline = fgetl(fid);
    while ischar(tline)
        lines{end+1} = tline; %#ok<AGROW>
        tline = fgetl(fid);
    end
    fclose(fid);

    skip_rows = 0;
    for i = 1:length(lines)
        if contains(lines{i}, 'endheader')
            skip_rows = i;
            break;
        end
    end

    opts = detectImportOptions(file_path, 'FileType', 'text', ...
        'NumHeaderLines', skip_rows, 'Delimiter', '\t');
    T = readtable(file_path, opts);
end
