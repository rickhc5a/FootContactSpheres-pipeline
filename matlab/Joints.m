% Joints.m
% ---------
% Plots simulated joint kinematics vs. experimental IK reference for all
% angle variants of a single sphere count. X-axis is normalized to gait
% cycle (%).
%
% Edit COND and VARIANTS to switch configuration.
% Edit COORDS_TO_PLOT to change which joints are shown.
%
% Run from the plots/ directory:
%   cd plots
%   run ../translated/Joints.m

import org.opensim.modeling.*;

% ─── CONFIG ──────────────────────────────────────────────────────────────────
COND     = 'N6';       % 'N8', 'N12', etc.
VARIANTS = 0:7;
T_START  = 0.58;
T_END    = 1.58;
TOE_OFF_PCT = 70.0;
% ─────────────────────────────────────────────────────────────────────────────

SCRIPT_DIR  = fileparts(mfilename('fullpath'));
IK_FILE     = fullfile(SCRIPT_DIR, '..', 'main', 'input', 'coordinates.mot');
RESULTS_DIR = fullfile(SCRIPT_DIR, '..', 'results');

% Coordinates to plot: {name, y_limits, is_translational, flip_sign}
COORDS_TO_PLOT = { ...
    'pelvis_ty',       [0.87, 0.95],  true,  false; ...
    'knee_angle_r',    [0, 80],       false, true;  ...
    'ankle_angle_r',   [-30, 15],     false, false; ...
    'pelvis_list',     [-10, 10],     false, false; ...
    'pelvis_rotation', [-5, 10],      false, false; ...
    'hip_flexion_r',   [-20, 50],     false, false};

Y_LABELS = struct( ...
    'pelvis_ty',       'Position (m)', ...
    'knee_angle_r',    'Angle (deg)', ...
    'ankle_angle_r',   'Angle (deg)', ...
    'pelvis_list',     'Angle (deg)', ...
    'pelvis_rotation', 'Angle (deg)', ...
    'hip_flexion_r',   'Angle (deg)');

COLORS_V = {[0.39 0.40 0.95], [0.96 0.62 0.04], [0.06 0.72 0.51], [0.86 0.15 0.15], ...
            [0.93 0.28 0.60], [0.02 0.71 0.83], [0.55 0.36 0.96], [0.52 0.80 0.09]};

% Load IK reference
fprintf('Loading IK from: %s\n', IK_FILE);
ik_table   = TimeSeriesTable(IK_FILE);
t_ik_full  = osim_col_to_array(ik_table.getIndependentColumn());
mask_ik    = (t_ik_full >= T_START) & (t_ik_full <= T_END);
t_ik       = t_ik_full(mask_ik);
pct_ik     = (t_ik - T_START) / (T_END - T_START) * 100;

% Layout
num_plots = size(COORDS_TO_PLOT, 1);
n_cols = 2;
n_rows = ceil(num_plots / n_cols);

fig  = figure('Position', [50 50 1500 400*n_rows], 'Color', 'w');

for i = 1:num_plots
    coord        = COORDS_TO_PLOT{i, 1};
    ylim_vals    = COORDS_TO_PLOT{i, 2};
    is_trans     = COORDS_TO_PLOT{i, 3};
    flip_sign    = COORDS_TO_PLOT{i, 4};

    ax = subplot(n_rows, n_cols, i);
    hold on;

    % Spine formatting
    ax.Box = 'off';
    ax.XAxis.LineWidth = 1.2;
    ax.YAxis.LineWidth = 1.2;
    yline(ax, 0, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 0.8, 'Alpha', 0.5);

    % IK reference
    try
        ik_data_full = osim_col_to_array(ik_table.getDependentColumn(coord));
        ik_data = ik_data_full(mask_ik);
        if flip_sign, ik_data = -ik_data; end
        plot(ax, pct_ik, ik_data, 'k--', 'LineWidth', 2, 'DisplayName', 'IK (Ref)');
    catch
        title(ax, sprintf('%s (not found in IK)', coord));
        continue;
    end

    % Moco solutions
    for vi = 1:length(VARIANTS)
        v = VARIANTS(vi);
        sol_path = fullfile(RESULTS_DIR, sprintf('%s_%d', COND, v), ...
            'example3DWalking_torque_driven_tracking_solution.sto');
        if ~exist(sol_path, 'file'), continue; end

        try
            sol_table  = TimeSeriesTable(sol_path);
            t_sol_full = osim_col_to_array(sol_table.getIndependentColumn());
            sol_labels = sol_table.getColumnLabels();

            % Find state column matching /{coord}/value
            moco_col = '';
            for li = 0:sol_labels.size()-1
                lbl = char(sol_labels.get(li));
                if contains(lbl, sprintf('/%s/value', coord))
                    moco_col = lbl; break;
                end
            end
            if isempty(moco_col), continue; end

            mask_sol  = (t_sol_full >= T_START) & (t_sol_full <= T_END);
            t_sol     = t_sol_full(mask_sol);
            pct_sol   = (t_sol - T_START) / (T_END - T_START) * 100;
            sol_data  = osim_col_to_array(sol_table.getDependentColumn(moco_col));
            sol_data  = sol_data(mask_sol);

            if ~is_trans
                sol_data = rad2deg(sol_data);
            end
            if flip_sign, sol_data = -sol_data; end

            clr = COLORS_V{mod(vi-1, length(COLORS_V)) + 1};
            plot(ax, pct_sol, sol_data, 'Color', clr, 'LineWidth', 1.8, ...
                'DisplayName', sprintf('%s_%d', COND, v));
        catch
        end
    end

    % X-axis ticks
    xlim(ax, [0 100]);
    xticks(ax, [0, 50, 100]);
    xticklabels(ax, {'0', '50', '100'});

    % Toe-Off marker
    xline(ax, TOE_OFF_PCT, ':', 'Color', 'k', 'LineWidth', 0.7, 'Alpha', 0.6);
    text(ax, TOE_OFF_PCT, ylim_vals(1) - (ylim_vals(2)-ylim_vals(1))*0.08, 'Toe-Off', ...
        'HorizontalAlignment', 'center', 'FontSize', 9, 'Clipping', 'off');

    % Y-axis limits
    pad = 2;
    if is_trans, pad = 0.02; end
    ylim(ax, [ylim_vals(1)-pad, ylim_vals(2)+pad]);
    if ylim_vals(1) < 0 && ylim_vals(2) > 0
        yticks(ax, [ylim_vals(1), 0, ylim_vals(2)]);
    else
        yticks(ax, [ylim_vals(1), ylim_vals(2)]);
    end

    title(ax, coord, 'FontWeight', 'bold', 'FontSize', 12);
    xlabel(ax, 'Gait Cycle (%)');
    if isfield(Y_LABELS, coord)
        ylabel(ax, Y_LABELS.(coord));
    else
        ylabel(ax, 'Value');
    end
    grid(ax, 'off');

    if i == 1
        legend(ax, 'show', 'FontSize', 8, 'NumColumns', 2, 'Box', 'off');
    end
end

sgtitle(fig, sprintf('Kinematic Tracking: %s Sphere Variants (Gait Cycle)', COND), ...
    'FontSize', 16, 'FontWeight', 'bold');

save_path = fullfile(SCRIPT_DIR, sprintf('Joints_%s_GaitCycle.png', COND));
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
