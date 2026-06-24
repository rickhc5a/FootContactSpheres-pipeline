% Torque_0.m
% -----------
% Cross-N comparison of joint moments, overlaying N=6, N=8, and N=12 (angle 0)
% against the inverse dynamics reference.
%
% Reads from *_joint_moments.sto (computed by calcGeneralizedForces in the
% sweep scripts). Time axis is normalized to gait cycle (%). Toe-off at 63%.
%
% Run from the plots/ directory:
%   cd plots
%   run ../translated/Torque_0.m

% ─── CONFIG ──────────────────────────────────────────────────────────────────
MODELS    = {'N6_0', 'N8_0', 'N12_0'};
T_START   = 0.57;
T_END     = 1.62;
BODY_MASS = 72.60;
% ─────────────────────────────────────────────────────────────────────────────

SCRIPT_DIR       = fileparts(mfilename('fullpath'));
ID_FILE_PATH     = fullfile(SCRIPT_DIR, '..', 'main', 'input', 'id_original.sto');
BASE_RESULTS_DIR = fullfile(SCRIPT_DIR, '..', 'results');

plot_joint_comparison(MODELS, BASE_RESULTS_DIR, ID_FILE_PATH, T_START, T_END, BODY_MASS, ...
    fullfile(SCRIPT_DIR, 'cTorques_N6_N8_N12_0_gait_cycle.png'));


% ─── Local functions ──────────────────────────────────────────────────────────

function plot_joint_comparison(models, results_base_dir, id_file, t_start, t_end, body_mass, save_path)

    df_id   = read_opensim_sto(id_file);
    mask_id = df_id.time >= t_start & df_id.time <= t_end;
    gc_id   = (df_id.time(mask_id) - t_start) / (t_end - t_start) * 100;

    % {col_name, title, [y_min y_max], neg_label, pos_label, mirror}
    joints = { ...
        'hip_adduction_r_moment', 'Hip Moment',   [-1.0, 0.5],  'Abduction',      'Adduction',    false; ...
        'knee_angle_r_moment',    'Knee moment',  [-1.0, 1.0],  'Extension',      'Flexion',      true;  ...
        'hip_flexion_r_moment',   'Hip Moment',   [-1.5, 1.0],  'Extension',      'Flexion',      false; ...
        'ankle_angle_r_moment',   'Ankle moment', [-2.0, 0.5],  'Plantarflexion', 'Dorsiflexion', false};

    COLORS_M = struct('N6_0',  [0.39 0.40 0.95], ...
                      'N8_0',  [0.06 0.72 0.51], ...
                      'N12_0', [0.86 0.15 0.15]);
    color_id = [0.12 0.16 0.24];

    fig = figure('Position', [50 50 1500 1000], 'Color', 'w');

    for i = 1:size(joints, 1)
        col_name = joints{i, 1};
        ttl      = joints{i, 2};
        ylim_v   = joints{i, 3};
        lbl_neg  = joints{i, 4};
        lbl_pos  = joints{i, 5};
        mirror   = joints{i, 6};

        ax = subplot(2, 2, i);
        hold on;

        % ID reference
        col_field = matlab.lang.makeValidName(col_name);
        if isfield(df_id, col_field)
            id_data = df_id.(col_field)(mask_id) / body_mass;
            if mirror, id_data = -id_data; end
            plot(ax, gc_id, id_data, '--', 'Color', color_id, 'LineWidth', 1.5, ...
                'DisplayName', 'ID Experimental');
        end

        % Moco results
        for mi = 1:length(models)
            model_name = models{mi};
            file_path  = fullfile(results_base_dir, model_name, ...
                'example3DWalking_torque_driven_tracking_joint_moments.sto');
            if ~exist(file_path, 'file'), continue; end

            df_moco  = read_opensim_sto(file_path);
            mask_m   = df_moco.time >= t_start & df_moco.time <= t_end;
            gc_moco  = (df_moco.time(mask_m) - t_start) / (t_end - t_start) * 100;

            if ~isfield(df_moco, col_field), continue; end
            moco_data = df_moco.(col_field)(mask_m) / body_mass;
            if mirror, moco_data = -moco_data; end

            if isfield(COLORS_M, model_name)
                clr = COLORS_M.(model_name);
            else
                clr = [0 0 0];
            end
            clean_lbl = strrep(model_name, '_0', '');
            plot(ax, gc_moco, moco_data, 'Color', clr, 'LineWidth', 2, 'DisplayName', clean_lbl);
        end

        % Reference lines
        yline(ax, 0, ':', 'Color', [0.61 0.64 0.69], 'LineWidth', 1.2, 'Alpha', 0.7);
        xline(ax, 63, ':', 'Color', [0.61 0.64 0.69], 'LineWidth', 1.2, 'Alpha', 0.7);

        ylim(ax, ylim_v);
        yticks(ax, [ylim_v(1), 0, ylim_v(2)]);
        yticklabels(ax, arrayfun(@(v) sprintf('%g', v), get(ax,'YTick'), 'UniformOutput', false));

        % Directional labels on Y-axis
        if ~isempty(lbl_pos)
            text(ax, -0.06, 0.75, lbl_pos, 'Units', 'normalized', ...
                'Rotation', 90, 'HorizontalAlignment', 'center', ...
                'VerticalAlignment', 'middle', 'FontSize', 12, 'Clipping', 'off');
        end
        if ~isempty(lbl_neg)
            text(ax, -0.06, 0.25, lbl_neg, 'Units', 'normalized', ...
                'Rotation', 90, 'HorizontalAlignment', 'center', ...
                'VerticalAlignment', 'middle', 'FontSize', 12, 'Clipping', 'off');
        end

        if mod(i,2) == 1
            ylabel(ax, 'Moment (N.m/Kg)', 'FontSize', 12);
        end

        xlim(ax, [0, 100]);
        xticks(ax, [0, 50, 63, 100]);
        xticklabels(ax, {'0%', '50%', 'Toe off', '100%'});
        ax.XAxis.FontSize = 11;
        title(ax, ttl, 'FontSize', 14, 'FontWeight', 'normal', 'HorizontalAlignment', 'left');
        ax.Box = 'off';

        if i >= 3, xlabel(ax, 'Gait Cycle (%)', 'FontSize', 12); end
    end

    % Global legend
    ax1 = subplot(2, 2, 1);
    legend(ax1, 'show', 'Location', 'eastoutside', 'FontSize', 14, 'Box', 'off', ...
        'Title', 'Simulations');

    if ~isempty(save_path)
        exportgraphics(fig, save_path, 'Resolution', 300);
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
