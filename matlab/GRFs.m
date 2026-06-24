% GRFs.m
% -------
% Plots simulated vs. experimental ground reaction forces for all angle
% variants of a single sphere count. Produces a 3x2 grid (Vy, Vx, Vz x
% right/left foot).
%
% Edit COND and VARIANTS to switch configuration.
%
% Run from the plots/ directory:
%   cd plots
%   run ../translated/GRFs.m

import org.opensim.modeling.*;

% ─── CONFIG ──────────────────────────────────────────────────────────────────
COND     = 'N6';           % 'N8', 'N12', etc.
VARIANTS = 0:7;
T_START  = 0.58;
T_END    = 1.66;
% ─────────────────────────────────────────────────────────────────────────────

SCRIPT_DIR   = fileparts(mfilename('fullpath'));
EXP_GRF_FILE = fullfile(SCRIPT_DIR, '..', 'main', 'input', 'grf_original.mot');
RESULTS_DIR  = fullfile(SCRIPT_DIR, '..', 'results');

COLORS_V = {[0.39 0.40 0.95], [0.96 0.62 0.04], [0.06 0.72 0.51], [0.86 0.15 0.15], ...
            [0.55 0.36 0.96], [0.02 0.71 0.83], [0.93 0.28 0.60], [0.52 0.80 0.09]};

% Load experimental GRF
fprintf('Loading experimental data: %s\n', EXP_GRF_FILE);
try
    exp_table = TimeSeriesTable(EXP_GRF_FILE);
    t_exp_full = osim_col_to_array(exp_table.getIndependentColumn());
    mask_exp = (t_exp_full >= T_START) & (t_exp_full <= T_END);
    t_exp = t_exp_full(mask_exp);
catch ME
    fprintf('Error loading experimental file: %s\n', ME.message);
    return;
end

directions = {{'vy', 'Vertical (Y)'}, {'vx', 'Anteroposterior (X)'}, {'vz', 'Mediolateral (Z)'}};
sides = {{'r', 'Right foot'}, {'l', 'Left foot'}};

fig = figure('Position', [50 50 1500 1200], 'Color', 'w');
sgtitle(sprintf('GRF Comparison: %s Sphere Variants (%.2fs - %.2fs)', COND, T_START, T_END), ...
    'FontSize', 16, 'FontWeight', 'bold');

for row = 1:3
    axis_dir  = directions{row}{1};
    axis_name = directions{row}{2};

    for col = 1:2
        side      = sides{col}{1};
        side_name = sides{col}{2};

        ax = subplot(3, 2, (row-1)*2 + col);
        hold on;

        col_name = sprintf('ground_force_%s_%s', side, axis_dir);

        % Experimental
        try
            exp_data_full = osim_col_to_array(exp_table.getDependentColumn(col_name));
            plot(ax, t_exp, exp_data_full(mask_exp), 'k--', 'LineWidth', 2, ...
                'DisplayName', 'Experimental', 'ZData', ones(sum(mask_exp),1));
        catch
        end

        % Simulations
        for vi = 1:length(VARIANTS)
            v = VARIANTS(vi);
            sim_path = fullfile(RESULTS_DIR, sprintf('%s_%d', COND, v), ...
                'example3DWalking_torque_driven_tracking_ground_reactions.sto');
            if ~exist(sim_path, 'file'), continue; end

            try
                sim_table  = TimeSeriesTable(sim_path);
                t_sim_full = osim_col_to_array(sim_table.getIndependentColumn());
                mask_sim   = (t_sim_full >= T_START) & (t_sim_full <= T_END);
                t_sim      = t_sim_full(mask_sim);
                sim_data   = osim_col_to_array(sim_table.getDependentColumn(col_name));
                clr = COLORS_V{mod(vi-1, length(COLORS_V)) + 1};
                plot(ax, t_sim, sim_data(mask_sim), 'Color', clr, 'LineWidth', 1.8, ...
                    'DisplayName', sprintf('%s_%d', COND, v));
            catch
            end
        end

        xlim(ax, [T_START, T_END]);
        if row == 1, title(ax, side_name, 'FontSize', 14, 'FontWeight', 'bold'); end
        if col == 1, ylabel(ax, sprintf('%s\nForce (N)', axis_name), 'FontWeight', 'bold'); end
        if row == 3, xlabel(ax, 'Time (s)'); end
        grid(ax, 'on');
        if row == 1 && col == 1
            legend(ax, 'show', 'Location', 'northeast', 'FontSize', 8, 'NumColumns', 2);
        end
    end
end

save_path = fullfile(SCRIPT_DIR, sprintf('GRF_%s_grados_recortado.png', COND));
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
