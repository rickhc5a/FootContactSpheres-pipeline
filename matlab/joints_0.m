% joints_0.m
% -----------
% Cross-N comparison of joint kinematics (N=6, N=8, N=12 at angle 0) vs.
% experimental IK reference. Time axis is normalized to gait cycle (%).
%
% Edit MODELS and coords_to_plot to change what is compared.
%
% Run from the plots/ directory:
%   cd plots
%   run ../translated/joints_0.m

import org.opensim.modeling.*;

% ─── CONFIG ──────────────────────────────────────────────────────────────────
MODELS  = {'N6_0', 'N8_0', 'N12_0'};
T_START = 0.57;
T_END   = 1.60;
% ─────────────────────────────────────────────────────────────────────────────

SCRIPT_DIR  = fileparts(mfilename('fullpath'));
IK_FILE     = fullfile(SCRIPT_DIR, '..', 'main', 'input', 'coordinates.mot');
RESULTS_DIR = fullfile(SCRIPT_DIR, '..', 'results');

COLORS_M = struct('N6_0',  [0.39 0.40 0.95], ...
                  'N8_0',  [0.06 0.72 0.51], ...
                  'N12_0', [0.86 0.15 0.15]);
COLOR_ID = [0.12 0.16 0.24];

% {coord_name, display_title, [ymin ymax], neg_label, pos_label, mirror, y_axis_label}
coords_to_plot = { ...
    'pelvis_ty',       'Pelvis ty',          [0.88, 0.95], '',           '',            false, 'Pelvic height (m)'; ...
    'pelvis_list',     'Pelvic list',        [-10, 10],    '',           '',            false, 'Pelvic list (deg)'; ...
    'pelvis_rotation', 'Pelvic rotation',    [-7, 10],     '',           '',            false, 'Pelvic rotation (deg)'; ...
    'hip_flexion_r',   'Hip flexion',        [-20, 40],    'Extension',  'Flexion',     false, 'Angle (deg)'; ...
    'knee_angle_r',    'Knee angle r',       [0, 80],      'Extension',  'Flexion',     true,  'Angle (deg)'; ...
    'ankle_angle_r',   'Ankle angle r',      [-20, 15],    'Plantarflexion','Dorsiflexion', false, 'Angle (deg)'};

% Load IK
ik_table  = TimeSeriesTable(IK_FILE);
t_ik_raw  = osim_col_to_array(ik_table.getIndependentColumn());

num_plots = size(coords_to_plot, 1);
n_cols = 2;
n_rows = ceil(num_plots / n_cols);

fig = figure('Position', [50 50 1600 400*n_rows], 'Color', 'w');

for i = 1:num_plots
    coord    = coords_to_plot{i, 1};
    ttl      = coords_to_plot{i, 2};
    ylim_v   = coords_to_plot{i, 3};
    lbl_neg  = coords_to_plot{i, 4};
    lbl_pos  = coords_to_plot{i, 5};
    mirror   = coords_to_plot{i, 6};
    y_label  = coords_to_plot{i, 7};

    ax = subplot(n_rows, n_cols, i);
    hold on;

    % IK reference
    try
        ik_data_raw = osim_col_to_array(ik_table.getDependentColumn(coord));
        mask_ik = (t_ik_raw >= T_START) & (t_ik_raw <= T_END);
        gc_ik   = (t_ik_raw(mask_ik) - T_START) / (T_END - T_START) * 100;
        ik_data = ik_data_raw(mask_ik);
        if mirror, ik_data = -ik_data; end
        plot(ax, gc_ik, ik_data, '--', 'Color', COLOR_ID, 'LineWidth', 1.5, ...
            'DisplayName', 'IK Experimental');
    catch
        title(ax, sprintf('%s (not found in IK)', coord));
        continue;
    end

    % Moco solutions
    for mi = 1:length(MODELS)
        model_name = MODELS{mi};
        sol_path   = fullfile(RESULTS_DIR, model_name, ...
            'example3DWalking_torque_driven_tracking_solution.sto');
        if ~exist(sol_path, 'file'), continue; end

        try
            sol_table  = TimeSeriesTable(sol_path);
            t_sol_raw  = osim_col_to_array(sol_table.getIndependentColumn());
            sol_labels = sol_table.getColumnLabels();

            moco_col = '';
            for li = 0:sol_labels.size()-1
                lbl = char(sol_labels.get(li));
                if contains(lbl, sprintf('/%s/value', coord))
                    moco_col = lbl; break;
                end
            end
            if isempty(moco_col), continue; end

            sol_data_raw = osim_col_to_array(sol_table.getDependentColumn(moco_col));
            mask_sol     = (t_sol_raw >= T_START) & (t_sol_raw <= T_END);
            gc_sol       = (t_sol_raw(mask_sol) - T_START) / (T_END - T_START) * 100;
            sol_data     = sol_data_raw(mask_sol);

            if ~contains(coord, 'pelvis_t')
                sol_data = rad2deg(sol_data);
            end
            if mirror, sol_data = -sol_data; end

            if isfield(COLORS_M, model_name)
                clr = COLORS_M.(model_name);
            else
                clr = [0 0 0];
            end
            clean_lbl = strrep(model_name, '_0', '');
            plot(ax, gc_sol, sol_data, 'Color', clr, 'LineWidth', 2, 'DisplayName', clean_lbl);
        catch
        end
    end

    % Reference lines
    if ~contains(coord, 'pelvis_ty')
        yline(ax, 0, 'Color', [0.61 0.64 0.69], 'LineStyle', ':', 'LineWidth', 1.2, 'Alpha', 0.7);
    end
    xline(ax, 63, 'Color', [0.61 0.64 0.69], 'LineStyle', ':', 'LineWidth', 1.2, 'Alpha', 0.7);

    ylim(ax, ylim_v);
    if contains(coord, 'pelvis')
        yticks(ax, [ylim_v(1), ylim_v(2)]);
    else
        yticks(ax, [ylim_v(1), 0, ylim_v(2)]);
    end
    yticklabels(ax, arrayfun(@(v) sprintf('%g', v), get(ax,'YTick'), 'UniformOutput', false));

    % Y-axis directional labels
    if ~isempty(lbl_pos)
        text(ax, -0.06, ylim_v(2)/2, lbl_pos, 'Units', 'normalized', ...
            'Rotation', 90, 'VerticalAlignment', 'middle', ...
            'HorizontalAlignment', 'center', 'FontSize', 12, 'Clipping', 'off');
    end
    if ~isempty(lbl_neg)
        text(ax, -0.06, ylim_v(1)/2, lbl_neg, 'Units', 'normalized', ...
            'Rotation', 90, 'VerticalAlignment', 'middle', ...
            'HorizontalAlignment', 'center', 'FontSize', 12, 'Clipping', 'off');
    end

    ylabel(ax, y_label, 'FontSize', 12);
    xlim(ax, [0, 100]);
    xticks(ax, [0, 50, 63, 100]);
    xticklabels(ax, {'0%', '50%', 'Toe off', '100%'});
    ax.XAxis.FontSize = 11;

    if i >= num_plots - 1
        xlabel(ax, 'Gait Cycle (%)', 'FontSize', 12);
    end

    title(ax, ttl, 'FontSize', 14, 'FontWeight', 'normal', 'HorizontalAlignment', 'left');
    ax.Box = 'off';
end

% Global legend
ax_ref = subplot(n_rows, n_cols, 4);
legend(ax_ref, 'show', 'Location', 'eastoutside', 'FontSize', 14, 'Box', 'off', ...
    'Title', 'Simulations');

save_path = fullfile(SCRIPT_DIR, 'cjoints_N6_N8_N12_gait_cycle.png');
exportgraphics(fig, save_path, 'Resolution', 300);
fprintf('Saved: %s\n', save_path);


% ─── Local functions ──────────────────────────────────────────────────────────

function arr = osim_col_to_array(col)
    n   = col.size();
    arr = zeros(n, 1);
    for i = 0:n-1
        arr(i+1) = col.get(i);
    end
end
