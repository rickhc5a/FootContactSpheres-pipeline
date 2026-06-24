% cop_0.m
% --------
% Cross-N comparison of center of pressure trajectories (right foot only),
% overlaying N=6, N=8, and N=12 at angle 0. AP in cm, ML in mm.
%
% CoP is expressed relative to the calcaneus, masking swing phase below FY_THRESH.
%
% Run from the plots/ directory:
%   cd plots
%   run ../translated/cop_0.m

import org.opensim.modeling.*;

% ─── CONFIG ──────────────────────────────────────────────────────────────────
MODELS    = {'N6_0', 'N8_0', 'N12_0'};
FY_THRESH = 30.0;   % N — vertical GRF threshold below which CoP is masked
T_START   = 0.57;
T_END     = 1.60;
% ─────────────────────────────────────────────────────────────────────────────

SCRIPT_DIR  = fileparts(mfilename('fullpath'));
INPUT_DIR   = fullfile(SCRIPT_DIR, '..', 'main', 'input');
RESULTS_DIR = fullfile(SCRIPT_DIR, '..', 'results');

BASE_MODEL = fullfile(INPUT_DIR, '1_scaledH_hammer2010_UL.osim');
IK_FILE    = fullfile(INPUT_DIR, 'coordinates.mot');
GRF_MOT    = fullfile(INPUT_DIR, 'grf_original.mot');

COLORS_M = struct('N6_0',  [0.39 0.40 0.95], ...   % Indigo
                  'N8_0',  [0.06 0.72 0.51], ...   % Green
                  'N12_0', [0.86 0.15 0.15]);       % Red
COLOR_ID = [0.12 0.16 0.24];

side   = 'r';
S      = 'Right';
exp_done = false;

fig = figure('Position', [50 50 1600 600], 'Color', 'w');
ax1 = subplot(1, 2, 1); hold on;
ax2 = subplot(1, 2, 2); hold on;

for mi = 1:length(MODELS)
    model_name = MODELS{mi};
    rdir = fullfile(RESULTS_DIR, model_name);
    mf   = fullfile(rdir, 'example3DWalking_torque_driven_tracking_model.osim');
    sf   = fullfile(rdir, 'example3DWalking_torque_driven_tracking_solution.sto');
    gf   = fullfile(rdir, 'example3DWalking_torque_driven_tracking_ground_reactions.sto');

    if ~exist(mf,'file') || ~exist(sf,'file') || ~exist(gf,'file'), continue; end

    if isfield(COLORS_M, model_name)
        c_color = COLORS_M.(model_name);
    else
        c_color = [0 0 0];
    end

    % Simulated CoP
    [t_grf, c_grf] = read_sto(gf);
    fy_k = find_col(c_grf, {sprintf('ground_force_%s_vy',side), sprintf('%s_GRF_ground_force_vy',S)});
    px_k = find_col(c_grf, {sprintf('ground_force_%s_px',side), sprintf('%s_GRF_ground_force_px',S)});
    pz_k = find_col(c_grf, {sprintf('ground_force_%s_pz',side), sprintf('%s_GRF_ground_force_pz',S)});
    if isempty(fy_k) || isempty(px_k) || isempty(pz_k), continue; end

    [t_foot, fx_sim, fz_sim] = get_sim_foot_pos(mf, sf, sprintf('calcn_%s', side));
    fx_i = interp1(t_foot, fx_sim, t_grf, 'linear', 'extrap');
    fz_i = interp1(t_foot, fz_sim, t_grf, 'linear', 'extrap');

    cop_rx = (c_grf.(px_k) - fx_i) * 100;   % m -> cm
    cop_rz = (c_grf.(pz_k) - fz_i) * 1000;  % m -> mm

    low = abs(c_grf.(fy_k)) < FY_THRESH;
    cop_rx(low) = NaN;
    cop_rz(low) = NaN;

    mask_sim = (t_grf >= T_START) & (t_grf <= T_END);
    gc_sim   = (t_grf(mask_sim) - T_START) / (T_END - T_START) * 100;

    clean_lbl = strrep(model_name, '_0', '');
    plot(ax1, gc_sim, cop_rx(mask_sim), 'Color', c_color, 'LineWidth', 2, 'DisplayName', clean_lbl);
    plot(ax2, gc_sim, cop_rz(mask_sim), 'Color', c_color, 'LineWidth', 2, 'HandleVisibility', 'off');

    % Experimental CoP (once)
    if ~exp_done
        [t_exp, c_exp] = read_sto(GRF_MOT);
        fy_ek = find_col(c_exp, {sprintf('%s_GRF_ground_force_vy',S), sprintf('ground_force_%s_vy',side)});
        px_ek = find_col(c_exp, {sprintf('%s_GRF_ground_force_px',S), sprintf('ground_force_%s_px',side)});
        pz_ek = find_col(c_exp, {sprintf('%s_GRF_ground_force_pz',S), sprintf('ground_force_%s_pz',side)});

        if ~isempty(fy_ek) && ~isempty(px_ek) && ~isempty(pz_ek)
            [t_fexp, fx_exp, fz_exp] = get_exp_foot_pos(BASE_MODEL, IK_FILE, sprintf('calcn_%s',side), T_START, T_END);
            mask_t = (t_exp >= T_START) & (t_exp <= T_END);
            t_e    = t_exp(mask_t);
            gc_e   = (t_e - T_START) / (T_END - T_START) * 100;
            fx_ei  = interp1(t_fexp, fx_exp, t_e, 'linear', 'extrap');
            fz_ei  = interp1(t_fexp, fz_exp, t_e, 'linear', 'extrap');

            cop_rex = (c_exp.(px_ek)(mask_t) - fx_ei) * 100;
            cop_rez = (c_exp.(pz_ek)(mask_t) - fz_ei) * 1000;

            low_e = abs(c_exp.(fy_ek)(mask_t)) < FY_THRESH;
            cop_rex(low_e) = NaN;
            cop_rez(low_e) = NaN;

            plot(ax1, gc_e, cop_rex, '--', 'Color', COLOR_ID, 'LineWidth', 2.5, 'DisplayName', 'Experimental');
            plot(ax2, gc_e, cop_rez, '--', 'Color', COLOR_ID, 'LineWidth', 2.5, 'HandleVisibility', 'off');
            exp_done = true;
        end
    end
end

% Formatting — AP axis
format_gait_ax(ax1, 'Right leg AP', 'Relative CoP AP (cm)');

% Formatting — ML axis
format_gait_ax(ax2, 'Right leg ML', 'Relative CoP ML (mm)');

% Global legend
legend(ax1, 'show', 'FontSize', 14, 'Box', 'off', 'Location', 'eastoutside', ...
    'Title', 'Simulations');

out_file = fullfile(RESULTS_DIR, 'cCoP_Right_Row.png');
exportgraphics(fig, out_file, 'Resolution', 300);
fprintf('\n -> %s\n', out_file);


% ─── Local functions ──────────────────────────────────────────────────────────

function format_gait_ax(ax, ttl, ylbl)
    yline(ax, 0, '--', 'Color', [0.61 0.64 0.69], 'LineWidth', 1.2, 'Alpha', 0.7);
    xline(ax, 63,':', 'Color', [0.61 0.64 0.69], 'LineWidth', 1.2, 'Alpha', 0.7);
    xlim(ax, [0 100]);
    xticks(ax, [0 50 63 100]);
    xticklabels(ax, {'0%','50%','Toe off','100%'});
    ax.XAxis.FontSize = 11;
    xlabel(ax, 'Gait Cycle (%)', 'FontSize', 12);
    ylabel(ax, ylbl, 'FontSize', 12);
    title(ax, ttl, 'FontSize', 14, 'FontWeight', 'normal', 'HorizontalAlignment', 'left');
    ax.Box = 'off';
    ax.YAxis.FontSize = 11;
end


function [times, px, pz] = get_sim_foot_pos(model_path, solution_path, body_name)
    import org.opensim.modeling.*;
    model = Model(model_path); model.initSystem();
    traj  = MocoTrajectory(solution_path);
    st    = StatesTrajectory.createFromStatesTable(model, traj.exportToStatesTable());
    n     = st.getSize();
    times = zeros(n,1); px = zeros(n,1); pz = zeros(n,1);
    body  = model.getBodySet().get(body_name);
    for i = 0:n-1
        s = st.get(i); model.realizePosition(s);
        p = body.getPositionInGround(s);
        times(i+1) = s.getTime(); px(i+1) = p.get(0); pz(i+1) = p.get(2);
    end
end


function [times, px, pz] = get_exp_foot_pos(model_path, ik_path, body_name, t0, tf)
    import org.opensim.modeling.*;
    mp = ModelProcessor(model_path); mp.append(ModOpRemoveMuscles());
    model = mp.process(); model.initSystem();
    tp = TableProcessor(ik_path);
    tp.append(TabOpUseAbsoluteStateNames());
    tp.append(TabOpConvertDegreesToRadians());
    tp.append(TabOpAppendCoupledCoordinateValues());
    tp.append(TabOpAppendCoordinateValueDerivativesAsSpeeds());
    table = tp.process(model);
    st = StatesTrajectory.createFromStatesTable(model, table, true, true, true);
    n  = st.getSize();
    all_times = zeros(n,1);
    for i = 0:n-1, all_times(i+1) = st.get(i).getTime(); end
    mask = (all_times >= t0-0.05) & (all_times <= tf+0.05);
    idx  = find(mask);
    body = model.getBodySet().get(body_name);
    times = all_times(mask); px = zeros(length(idx),1); pz = zeros(length(idx),1);
    for j = 1:length(idx)
        s = st.get(idx(j)-1); model.realizePosition(s);
        p = body.getPositionInGround(s); px(j) = p.get(0); pz(j) = p.get(2);
    end
end


function key = find_col(cols, patterns)
    key = '';
    fnames = fieldnames(cols);
    for pi = 1:length(patterns)
        pat = lower(strrep(strrep(patterns{pi}, '/', '_'), '.', '_'));
        for fi = 1:length(fnames)
            if contains(lower(fnames{fi}), pat(max(1,length(pat)-15):end))
                key = fnames{fi}; return;
            end
        end
    end
end
