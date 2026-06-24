% CoP.m
% ------
% Compares experimental vs. simulated center of pressure (CoP) trajectories,
% expressed relative to the calcaneus position. Uses relative coordinates to
% remove forward walking progression, making AP/ML patterns comparable.
%
% The CoP is masked when the vertical GRF (Fy) is below FY_THRESH N.
%
% Edit COND and VARIANTS at the top to switch configurations.
%
% Run from the plots/ directory:
%   cd plots
%   run ../translated/CoP.m

import org.opensim.modeling.*;

% ─── CONFIG ──────────────────────────────────────────────────────────────────
COND      = 'N8';
VARIANTS  = [1, 11];
FY_THRESH = 30.0;    % N — CoP below this Fy is masked as swing phase
% ─────────────────────────────────────────────────────────────────────────────

SCRIPT_DIR  = fileparts(mfilename('fullpath'));
INPUT_DIR   = fullfile(SCRIPT_DIR, '..', 'main', 'input');
RESULTS_DIR = fullfile(SCRIPT_DIR, '..', 'results');

T0 = 0.2;  TF = 1.6;

BASE_MODEL = fullfile(INPUT_DIR, '1_scaledH_hammer2010_UL.osim');
IK_FILE    = fullfile(INPUT_DIR, 'coordinates.mot');
GRF_MOT    = fullfile(INPUT_DIR, 'grf_original.mot');

fprintf('  INPUT_DIR   = %s\n', INPUT_DIR);
fprintf('  RESULTS_DIR = %s\n', RESULTS_DIR);

% Color map for variants
color_map = containers.Map({0,1,2,3,4,5,11}, ...
    {[0.39 0.40 0.95], [0.96 0.62 0.04], [0.06 0.72 0.51], ...
     [0.86 0.15 0.15], [0.55 0.36 0.96], [0.02 0.71 0.83], ...
     [0.93 0.28 0.60]});

fig = figure('Position', [50 50 1400 1000], 'Color', 'w');

for si = 1:2
    side = 'r';  side_name = 'Right foot';
    if si == 2, side = 'l'; side_name = 'Left foot'; end

    S = 'Right'; if si == 2, S = 'Left'; end
    exp_done = false;

    for vi = 1:length(VARIANTS)
        v = VARIANTS(vi);
        rdir = fullfile(RESULTS_DIR, sprintf('%s_%d', COND, v));
        mf   = fullfile(rdir, 'example3DWalking_torque_driven_tracking_model.osim');
        sf   = fullfile(rdir, 'example3DWalking_torque_driven_tracking_solution.sto');
        gf   = fullfile(rdir, 'example3DWalking_torque_driven_tracking_ground_reactions.sto');

        if ~exist(mf,'file') || ~exist(sf,'file') || ~exist(gf,'file')
            fprintf('  [%s_%d] Missing files, skipping...\n', COND, v);
            continue;
        end

        fprintf('  Processing %s_%d side=%s ...\n', COND, v, side);

        % Simulated CoP (absolute)
        [t_grf, c_grf] = read_sto_struct(gf);
        fy_k = find_col(c_grf, {sprintf('ground_force_%s_vy',side), sprintf('%s_GRF_ground_force_vy',S)});
        px_k = find_col(c_grf, {sprintf('ground_force_%s_px',side), sprintf('%s_GRF_ground_force_px',S)});
        pz_k = find_col(c_grf, {sprintf('ground_force_%s_pz',side), sprintf('%s_GRF_ground_force_pz',S)});

        if isempty(fy_k) || isempty(px_k) || isempty(pz_k)
            fprintf('    Warning: columns not found in GRF file.\n');
            continue;
        end

        fy_sim  = c_grf.(fy_k);
        cpx_sim = c_grf.(px_k);
        cpz_sim = c_grf.(pz_k);

        % Calcaneus position from simulation
        [t_foot, fx_sim, fz_sim] = get_sim_foot_pos(mf, sf, sprintf('calcn_%s', side));
        fx_i = interp1(t_foot, fx_sim, t_grf, 'linear', 'extrap');
        fz_i = interp1(t_foot, fz_sim, t_grf, 'linear', 'extrap');

        cop_rx = cpx_sim - fx_i;
        cop_rz = cpz_sim - fz_i;

        % Mask swing phase
        low = abs(fy_sim) < FY_THRESH;
        cop_rx(low) = NaN;
        cop_rz(low) = NaN;

        if isKey(color_map, v), clr = color_map(v); else, clr = [0 0 0]; end
        lbl = sprintf('%s_%d', COND, v);

        subplot(2, 2, (si-1)*2 + 1);
        hold on;
        plot(t_grf, cop_rx, 'Color', clr, 'LineWidth', 1.5, 'DisplayName', lbl);

        subplot(2, 2, (si-1)*2 + 2);
        hold on;
        plot(t_grf, cop_rz, 'Color', clr, 'LineWidth', 1.5, 'DisplayName', lbl);

        % Experimental CoP (computed once per side)
        if ~exp_done
            [t_exp, c_exp] = read_sto_struct(GRF_MOT);
            fy_ek = find_col(c_exp, {sprintf('%s_GRF_ground_force_vy',S), sprintf('ground_force_%s_vy',side)});
            px_ek = find_col(c_exp, {sprintf('%s_GRF_ground_force_px',S), sprintf('ground_force_%s_px',side)});
            pz_ek = find_col(c_exp, {sprintf('%s_GRF_ground_force_pz',S), sprintf('ground_force_%s_pz',side)});

            if ~isempty(fy_ek) && ~isempty(px_ek) && ~isempty(pz_ek)
                fy_e  = c_exp.(fy_ek);
                cpx_e = c_exp.(px_ek);
                cpz_e = c_exp.(pz_ek);

                [t_fexp, fx_exp, fz_exp] = get_exp_foot_pos(BASE_MODEL, IK_FILE, sprintf('calcn_%s',side), T0, TF);

                mask_t = (t_exp >= T0) & (t_exp <= TF);
                t_e    = t_exp(mask_t);
                fx_ei  = interp1(t_fexp, fx_exp, t_e, 'linear', 'extrap');
                fz_ei  = interp1(t_fexp, fz_exp, t_e, 'linear', 'extrap');

                cop_rex = cpx_e(mask_t) - fx_ei;
                cop_rez = cpz_e(mask_t) - fz_ei;

                low_e = abs(fy_e(mask_t)) < FY_THRESH;
                cop_rex(low_e) = NaN;
                cop_rez(low_e) = NaN;

                subplot(2, 2, (si-1)*2 + 1);
                plot(t_e, cop_rex, 'k--', 'LineWidth', 2, 'DisplayName', 'Experimental');
                subplot(2, 2, (si-1)*2 + 2);
                plot(t_e, cop_rez, 'k--', 'LineWidth', 2, 'DisplayName', 'Experimental');
                exp_done = true;
            end
        end
    end

    % Axes formatting
    subplot(2, 2, (si-1)*2 + 1);
    title(side_name, 'FontSize', 13, 'FontWeight', 'bold');
    ylabel('CoP AP (X) relative to calcaneus [m]');
    xlabel('Time (s)');
    legend('show', 'FontSize', 8, 'Location', 'best');
    grid on; yline(0, 'Color', [0.5 0.5 0.5], 'LineStyle', ':');

    subplot(2, 2, (si-1)*2 + 2);
    title(side_name, 'FontSize', 13, 'FontWeight', 'bold');
    ylabel('CoP ML (Z) relative to calcaneus [m]');
    xlabel('Time (s)');
    legend('show', 'FontSize', 8, 'Location', 'best');
    grid on; yline(0, 'Color', [0.5 0.5 0.5], 'LineStyle', ':');
end

sgtitle(sprintf('CoP Relative to Calcaneus — %s\n(masked |Fy| < %.0f N)', COND, FY_THRESH), ...
    'FontSize', 14, 'FontWeight', 'bold');

out_file = fullfile(SCRIPT_DIR, sprintf('CoP_relativo_%s_grados.png', COND));
exportgraphics(fig, out_file, 'Resolution', 300);
fprintf('\n  -> %s\n', out_file);


% ─── Local functions ──────────────────────────────────────────────────────────

function [times, px, pz] = get_sim_foot_pos(model_path, solution_path, body_name)
    import org.opensim.modeling.*;
    model = Model(model_path);
    model.initSystem();
    traj = MocoTrajectory(solution_path);
    st   = StatesTrajectory.createFromStatesTable(model, traj.exportToStatesTable());
    n    = st.getSize();
    times = zeros(n, 1);
    px    = zeros(n, 1);
    pz    = zeros(n, 1);
    body  = model.getBodySet().get(body_name);
    for i = 0:n-1
        s = st.get(i);
        model.realizePosition(s);
        p = body.getPositionInGround(s);
        times(i+1) = s.getTime();
        px(i+1)    = p.get(0);
        pz(i+1)    = p.get(2);
    end
end


function [times, px, pz] = get_exp_foot_pos(model_path, ik_path, body_name, t0, tf)
    import org.opensim.modeling.*;
    mp = ModelProcessor(model_path);
    mp.append(ModOpRemoveMuscles());
    model = mp.process(); model.initSystem();

    tp = TableProcessor(ik_path);
    tp.append(TabOpUseAbsoluteStateNames());
    tp.append(TabOpConvertDegreesToRadians());
    tp.append(TabOpAppendCoupledCoordinateValues());
    tp.append(TabOpAppendCoordinateValueDerivativesAsSpeeds());
    table = tp.process(model);

    st = StatesTrajectory.createFromStatesTable(model, table, true, true, true);
    n  = st.getSize();
    all_times = zeros(n, 1);
    for i = 0:n-1
        all_times(i+1) = st.get(i).getTime();
    end

    mask = (all_times >= t0 - 0.05) & (all_times <= tf + 0.05);
    idx  = find(mask);

    body  = model.getBodySet().get(body_name);
    times = all_times(mask);
    px    = zeros(length(idx), 1);
    pz    = zeros(length(idx), 1);
    for j = 1:length(idx)
        s = st.get(idx(j) - 1);
        model.realizePosition(s);
        p = body.getPositionInGround(s);
        px(j) = p.get(0);
        pz(j) = p.get(2);
    end
end


function [time, cols] = read_sto_struct(path)
    [time, cols] = read_sto(path);  % calls read_sto.m
end


function key = find_col(cols, patterns)
    key = '';
    fnames = fieldnames(cols);
    for pi = 1:length(patterns)
        pat = lower(matlab.lang.makeValidName(patterns{pi}));
        for fi = 1:length(fnames)
            if contains(lower(fnames{fi}), lower(matlab.lang.makeValidName(patterns{pi}(max(1,end-10):end))))
                % fallback: just check original pattern
            end
        end
    end
    % Direct search with partial matching
    for pi = 1:length(patterns)
        p = lower(patterns{pi});
        for fi = 1:length(fnames)
            if contains(lower(fnames{fi}), lower(strrep(strrep(p, '/', '_'), '.', '_')))
                key = fnames{fi};
                return;
            end
        end
    end
end
