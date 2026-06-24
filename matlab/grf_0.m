% grf_0.m
% --------
% Cross-N comparison of ground reaction forces, overlaying N=6, N=8, and N=12
% (all at wedge angle 0) against the experimental reference. Forces are
% normalized by bodyweight (BW = mass x g) for a subject-independent comparison.
%
% Run from the plots/ directory:
%   cd plots
%   run ../translated/grf_0.m

import org.opensim.modeling.*;

% ─── CONFIG ──────────────────────────────────────────────────────────────────
MODELS  = {'N6_0', 'N8_0', 'N12_0'};
T_START = 0.57;
T_END   = 1.60;
MASS    = 72.60;   % kg
GRAVITY = 9.81;    % m/s^2
% ─────────────────────────────────────────────────────────────────────────────

BW = MASS * GRAVITY;

SCRIPT_DIR   = fileparts(mfilename('fullpath'));
EXP_GRF_FILE = fullfile(SCRIPT_DIR, '..', 'main', 'input', 'grf_original.mot');
RESULTS_DIR  = fullfile(SCRIPT_DIR, '..', 'results');

COLORS_M = struct('N6_0',  [0.39 0.40 0.95], ...
                  'N8_0',  [0.06 0.72 0.51], ...
                  'N12_0', [0.86 0.15 0.15]);
COLOR_ID = [0.12 0.16 0.24];

fprintf('Loading experimental data: %s\n', EXP_GRF_FILE);
try
    exp_table  = TimeSeriesTable(EXP_GRF_FILE);
    t_exp_raw  = osim_col_to_array(exp_table.getIndependentColumn());
catch ME
    fprintf('Error loading experimental file: %s\n', ME.message);
    return;
end

sides = {{'l', 'Left'}, {'r', 'Right'}};

fig = figure('Position', [50 50 1600 600], 'Color', 'w');

for col = 1:2
    side       = sides{col}{1};
    side_label = sides{col}{2};

    ax = subplot(1, 2, col);
    hold on;

    col_vy = sprintf('ground_force_%s_vy', side);
    col_vx = sprintf('ground_force_%s_vx', side);

    % Experimental
    try
        exp_vy_raw = osim_col_to_array(exp_table.getDependentColumn(col_vy));
        exp_vx_raw = osim_col_to_array(exp_table.getDependentColumn(col_vx));
        mask_exp   = (t_exp_raw >= T_START) & (t_exp_raw <= T_END);
        gc_exp     = (t_exp_raw(mask_exp) - T_START) / (T_END - T_START) * 100;
        plot(ax, gc_exp, exp_vy_raw(mask_exp)/BW, '--', 'Color', COLOR_ID, ...
            'LineWidth', 2.5, 'DisplayName', 'Experimental');
        plot(ax, gc_exp, exp_vx_raw(mask_exp)/BW, '--', 'Color', COLOR_ID, ...
            'LineWidth', 2.5, 'HandleVisibility', 'off');
    catch
    end

    % Simulations
    for mi = 1:length(MODELS)
        model_name = MODELS{mi};
        sim_path   = fullfile(RESULTS_DIR, model_name, ...
            'example3DWalking_torque_driven_tracking_ground_reactions.sto');
        if ~exist(sim_path, 'file'), continue; end

        try
            sim_table  = TimeSeriesTable(sim_path);
            t_sim_raw  = osim_col_to_array(sim_table.getIndependentColumn());
            sim_vy_raw = osim_col_to_array(sim_table.getDependentColumn(col_vy));
            sim_vx_raw = osim_col_to_array(sim_table.getDependentColumn(col_vx));
            mask_sim   = (t_sim_raw >= T_START) & (t_sim_raw <= T_END);
            gc_sim     = (t_sim_raw(mask_sim) - T_START) / (T_END - T_START) * 100;
            if isfield(COLORS_M, model_name)
                clr = COLORS_M.(model_name);
            else
                clr = [0 0 0];
            end
            clean_lbl = strrep(model_name, '_0', '');
            plot(ax, gc_sim, sim_vy_raw(mask_sim)/BW, 'Color', clr, 'LineWidth', 2, 'DisplayName', clean_lbl);
            plot(ax, gc_sim, sim_vx_raw(mask_sim)/BW, 'Color', clr, 'LineWidth', 2, 'HandleVisibility', 'off');
        catch
        end
    end

    % Reference lines
    yline(ax, 0, '--', 'Color', [0.61 0.64 0.69], 'LineWidth', 1.2, 'Alpha', 0.7);
    yline(ax, 1, '--', 'Color', [0.61 0.64 0.69], 'LineWidth', 1.2, 'Alpha', 0.7);
    xline(ax, 63, 'Color', [0.61 0.64 0.69], 'LineStyle', ':', 'LineWidth', 1.2, 'Alpha', 0.7);

    ylim(ax, [-0.5, 1.5]);
    yticks(ax, [-0.5, 0, 1, 1.5]);
    xlim(ax, [0, 100]);
    xticks(ax, [0, 50, 63, 100]);
    xticklabels(ax, {'0%', '50%', 'Toe off', '100%'});
    ax.XAxis.FontSize = 11;
    xlabel(ax, 'Gait Cycle (%)', 'FontSize', 12);

    if col == 1
        ylabel(ax, 'Ground reaction forces / bodyweight', 'FontSize', 12);
    end

    text(ax, 25, 1.05, sprintf('%s leg\nVertical', side_label), ...
        'FontSize', 12, 'Color', [0.12 0.16 0.24]);
    text(ax, 25, 0.10, sprintf('%s leg\nHorizontal', side_label), ...
        'FontSize', 12, 'Color', [0.12 0.16 0.24]);

    ax.Box = 'off';
end

% Global legend from first axis
ax1 = subplot(1, 2, 1);
legend(ax1, 'show', 'Location', 'eastoutside', 'FontSize', 14, 'Box', 'off', ...
    'Title', 'Simulations');

save_path = fullfile(SCRIPT_DIR, 'cGRF_N6_N8_N12_superposed_BW.png');
exportgraphics(fig, save_path, 'Resolution', 300, 'ContentType', 'image');
fprintf('Plot saved: %s\n', save_path);


% ─── Local functions ──────────────────────────────────────────────────────────

function arr = osim_col_to_array(col)
    n   = col.size();
    arr = zeros(n, 1);
    for i = 0:n-1
        arr(i+1) = col.get(i);
    end
end
