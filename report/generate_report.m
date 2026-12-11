function pdf = generate_report(R, outdir)
root = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(R)
    mat = fullfile(root, '..', 'results', 'results.mat');
    if exist(mat, 'file') ~= 2
        error('generate_report:noResults', ...
            'No results given and %s not found: run R = main(); first.', mat);
    end
    tmp = load(mat, 'R');
    R = tmp.R;
end
if nargin < 2 || isempty(outdir)
    outdir = fullfile(root, '..', 'results');
end
if exist(outdir, 'dir') ~= 7, mkdir(outdir); end
pdf = fullfile(outdir, 'engineering_report.pdf');
if exist(pdf, 'file') == 2, delete(pdf); end

    ctx.R = R;  ctx.pdf = pdf;  ctx.page = 0;
    ctx.date = datestr(now, 'yyyy-mm-dd HH:MM');
    ctx.legacy = exist('exportgraphics') == 0; %#ok<EXIST>
    if ctx.legacy
        warning('generate_report:legacy', 'exportgraphics not available: writing one PDF per page.');
    end

    pages = {@page_cover, @page_summary, @page_kinematics, @page_dynamics, @page_structural, ...
             @page_materials, @page_thermal, @page_fatigue, @page_optimization, @page_actuators, ...
             @page_dimensions, @page_assumptions};
    for k = 1:numel(pages)
        try
            ctx = pages{k}(ctx);
        catch err
            close(findall(0, 'Type', 'figure', 'Tag', 'report_page'));
            ctx = text_page(ctx, 'Report page error', ...
                {sprintf('Page generator %s failed:', func2str(pages{k})); err.message}, 9);
        end
    end
    close(findall(0, 'Type', 'figure', 'Tag', 'report_page'));
end

%% =============================== pages ===============================
function ctx = page_cover(ctx)
    R = ctx.R;  sm = R.summary;  cfg = R.cfg;
    [fig, bg, ctx] = new_page(ctx, 'Engineering Report');
    text(bg, 0.06, 0.90, 'Bio-Adaptive Mechatronic Prosthetic Arm', 'FontSize', 19, 'FontWeight', 'bold', 'Interpreter', 'none');
    text(bg, 0.06, 0.865, 'Phase 2: MATLAB mechanical analysis (kinematics, dynamics, structure, materials, thermal, fatigue, optimisation)', ...
        'FontSize', 8.5, 'Interpreter', 'none');

    L = {};
    L{end+1,1} = sprintf('Generated              : %s', ctx.date);
    L{end+1,1} = sprintf('MATLAB                 : %s', version);
    L{end+1,1} = sprintf('Phase 1 report         : %s', clip(sm.phase1_file, 72));
    L{end+1,1} = sprintf('Phase 1 schema / date  : %s / %s', tostr(cfg.meta.schema_version), tostr(cfg.meta.phase1_generated_utc));
    L{end+1,1} = sprintf('Phase 1 constants that are assumed or placeholders: %.0f %%', 100 * sm.assumed_fraction);
    L{end+1,1} = sprintf('Warnings in this analysis: %d', sm.n_warnings);
    y = put_text(bg, L, 0.80, 8.5);

    col = [0.75 0 0];
    if sm.within_budget, col = [0 0.45 0]; end
    text(bg, 0.06, y - 0.03, 'VERDICT', 'FontSize', 10, 'FontWeight', 'bold', 'VerticalAlignment', 'top');
    vl = wrap(sm.verdict, 95, '', '');
    text(bg, 0.06, y - 0.055, vl, 'FontSize', 9.5, 'FontWeight', 'bold', 'Color', col, 'Interpreter', 'none', 'VerticalAlignment', 'top');
    y = y - 0.075 - numel(vl) * 0.0165;

    K = [];
    K{end+1,1} = 'Key results';
    K{end+1,1} = '';
    K{end+1,1} = sprintf('Reference arm (Phase 1): %.2f kg, mass x%.2f and moment x%.2f of the soft-tissue budget (%s)', ...
        sm.reference_arm_kg, sm.reference_mass_ratio, sm.reference_moment_ratio, ternary(sm.reference_within_budget, 'within', 'OVER'));
    if sm.optimization_feasible
        d = sm.design;
        K{end+1,1} = sprintf('Optimised arm          : %.2f kg, mass x%.2f and moment x%.2f of the budget', ...
            sm.arm_mass_optimized_kg, sm.optimized_mass_ratio, sm.optimized_moment_ratio);
        K{end+1,1} = sprintf('Forearm tube           : %s, OD %.1f mm, wall %.1f mm', d.tube_material, 1000 * d.tube_od_m, 1000 * d.tube_t_m);
        K{end+1,1} = sprintf('Wrist shaft / pin      : %s %.1f mm / %s %.1f mm', d.shaft_material, 1000 * d.shaft_d_m, d.pin_material, 1000 * d.pin_d_m);
        K{end+1,1} = sprintf('Socket shell           : %s, wall %.1f mm', d.socket_material, 1000 * d.socket_t_m);
        K{end+1,1} = sprintf('Largest hand mass that fits: %s kg; largest payload: %s kg', fnum(sm.max_hand_mass_kg, '%.3f'), fnum(sm.max_payload_kg, '%.3f'));
    else
        K{end+1,1} = 'Optimisation: no feasible design (see the warnings pages).';
    end
    y = put_text(bg, K, y - 0.01, 8.5);

    N = wrap(['PRELIMINARY: sizing estimates for CAD, not a verified design and not for clinical use. ' ...
        'Values tagged placeholder, estimate or background in the tables must be confirmed before manufacture. ' ...
        tostr(cfg.meta.disclaimer)], 105, 'Notice: ', '        ');
    put_text(bg, N, y - 0.03, 7.5);
    ctx = save_page(ctx, fig);
end

function ctx = page_summary(ctx)
    R = ctx.R;  K = R.K;  D = R.D;  S = R.S;  Mt = R.Mt;  Th = R.Th;  F = R.F;  Opt = R.Opt;  sm = R.summary;
    L = {};
    L = [L; wrap(sprintf('%d active prosthetic DOF (+%d grip); max reach %.3f m; the wrist adds %.1f %% workspace volume.', ...
        K.dof.prosthesis_active, K.dof.grip, K.workspace.max_reach_m, K.workspace.wrist_gain_pct), 104, 'Kinematics   ', '             ')];
    L = [L; wrap(sprintf(['Reference arm %.2f kg (CoM %.0f mm). With the %.2f kg payload: mass x%.2f, moment x%.2f, pull x%.2f of ' ...
        'the Phase 1 budget (%s).'], D.mass.arm_kg, 1000 * D.mass.arm_com_m, D.opt.payload_kg, D.mass.budget_ratio, ...
        D.interface.moment_ratio, D.interface.pull_ratio, ternary(D.interface.pass, 'within', 'OVER')), 104, 'Dynamics     ', '             ')];
    nf = nnz([S.results.feasible]);
    L = [L; wrap(sprintf('%d of %d candidates feasible; tube OD %.1f mm; socket loads M %.2f N*m, V %.1f N, T %.3f N*m.', ...
        nf, numel(S.results), 1000 * S.geometry.tube_outer_diameter_m, S.loads.M0, S.loads.V0, S.loads.T0), 104, 'Structural   ', '             ')];
    L = [L; wrap(sprintf('Selected %s (score %s).', ternary(isempty(Mt.selected.name), 'none', Mt.selected.name), fnum(Mt.selected.score, '%.2f')), ...
        104, 'Materials    ', '             ')];
    L = [L; wrap(sprintf('%d of %d candidates pass; electronics heat %.2f W of the %.2f W socket budget.', nnz([Th.results.pass]), ...
        numel(Th.results), Th.heat.electronics_W, Th.limits.socket_heat_W), 104, 'Thermal      ', '             ')];
    L = [L; wrap(sprintf('%d of %d candidates meet SF %.1f as sized; lightest per component: tube %s, shaft %s, pin %s.', ...
        nnz([F.results.feasible_as_sized]), numel(F.results), R.cfg.design.sf_fatigue, F.hybrid.tube.name, F.hybrid.shaft.name, ...
        F.hybrid.pin.name), 104, 'Fatigue      ', '             ')];
    if Opt.feasible
        L = [L; wrap(sprintf('Structure %.0f g; optimised arm %.2f kg; thermal %s.', 1000 * Opt.design.mass_structure_kg, ...
            Opt.mass.total_kg, ternary(Opt.performance.thermal_pass, 'pass', 'FAIL')), 104, 'Optimisation ', '             ')];
    else
        L{end+1,1} = 'Optimisation  no feasible design';
    end
    L{end+1,1} = '';
    L{end+1,1} = 'Verdict';
    L = [L; wrap(sm.verdict, 104, '  ', '  ')];
    L{end+1,1} = '';
    L{end+1,1} = 'Warnings by module (first four of each)';
    wf = fieldnames(R.warnings);
    for k = 1:numel(wf)
        w = R.warnings.(wf{k});
        L{end+1,1} = sprintf('%s: %d', wf{k}, numel(w)); %#ok<AGROW>
        for j = 1:min(4, numel(w))
            L = [L; wrap(w{j}, 104, '  - ', '    ')]; %#ok<AGROW>
        end
    end
    ctx = text_page(ctx, '1. Executive summary', L, 8);
end

function ctx = page_kinematics(ctx)
    K = ctx.R.K;
    [fig, bg, ctx] = new_page(ctx, '2. Kinematics');
    L = {};
    L{end+1,1} = sprintf('Active prosthetic DOF: %d (+%d grip). Joints in the chain (shoulder, elbow, wrist): %d.', ...
        K.dof.prosthesis_active, K.dof.grip, K.dof.chain_active);
    L{end+1,1} = sprintf('Segments: upper arm %.0f mm, forearm to wrist %.0f mm, hand %.0f mm. Room distal to the socket: %.0f mm.', ...
        1000 * K.L.upper, 1000 * K.L.fore, 1000 * K.L.hand, 1000 * K.space.distal_forearm_m);
    L{end+1,1} = '';
    rows = cell(numel(K.joints), 7);
    for i = 1:numel(K.joints)
        j = K.joints(i);
        rows(i, :) = {j.name, j.source, fnum(j.limits_deg(1), '%.0f'), fnum(j.limits_deg(2), '%.0f'), ...
            fnum(j.range_deg, '%.0f'), fnum(j.speed_deg_s, '%.0f'), ternary(j.enabled, 'active', 'locked')};
    end
    L = [L; tbl({'joint', 'source', 'min deg', 'max deg', 'range', 'deg/s', 'state'}, rows, [20 11 8 8 6 6 7], 'llrrrrl')];
    L{end+1,1} = '';
    W = K.workspace;
    L{end+1,1} = sprintf('Fingertip reach %.3f to %.3f m (straight arm %.3f m).', W.min_reach_m, W.max_reach_m, W.straight_arm_m);
    L{end+1,1} = sprintf('Bounding box x %.2f..%.2f, y %.2f..%.2f, z %.2f..%.2f m.', W.bbox_min_m(1), W.bbox_max_m(1), ...
        W.bbox_min_m(2), W.bbox_max_m(2), W.bbox_min_m(3), W.bbox_max_m(3));
    L{end+1,1} = sprintf('Hull volume %s m^3 (wrist locked %s m^3, wrist gain %s %%). Upper bound: limits applied independently.', ...
        fnum(W.hull_volume_m3, '%.3f'), fnum(W.hull_volume_locked_m3, '%.3f'), fnum(W.wrist_gain_pct, '%.1f'));
    L{end+1,1} = sprintf('Wrist: max tilt %.0f deg, rotation range %.0f deg, fingertip speed from flexion %.3f m/s.', ...
        K.wrist.max_tilt_deg, K.wrist.rotation_range_deg, K.wrist.tip_speed_flex_m_s);
    if ~isempty(K.motion)
        L{end+1,1} = '';
        rows = cell(numel(K.motion), 5);
        for i = 1:numel(K.motion)
            m = K.motion(i);
            rows(i, :) = {m.name, fnum(m.omega_rad_s, '%.2f'), fnum(m.alpha_rad_s2, '%.2f'), fnum(m.range_deg, '%.0f'), fnum(m.t_full_range_s, '%.2f')};
        end
        L = [L; tbl({'motion requirement', 'rad/s', 'rad/s2', 'range deg', 't full s'}, rows, [20 8 8 10 8], 'lrrrr')];
    end
    for i = 1:numel(K.assumptions), L = [L; wrap(K.assumptions{i}, 100, 'Assumption: ', '            ')]; end %#ok<AGROW>
    y = put_text(bg, L, 0.945, 7.5);

    [ax1, ax2] = two_axes(fig, y);
    P = K.workspace.points_m;
    idx = 1:max(1, floor(size(P, 1) / 2500)):size(P, 1);
    scatter3(ax1, P(idx, 1), P(idx, 2), P(idx, 3), 2, P(idx, 3), 'filled');
    axis(ax1, 'equal');  grid(ax1, 'on');  view(ax1, 35, 20);
    xlabel(ax1, 'x (m)');  ylabel(ax1, 'y (m)');  zlabel(ax1, 'z (m)');
    title(ax1, 'Fingertip workspace (3D)', 'FontSize', 8);
    plot(ax2, P(idx, 1), P(idx, 3), '.', 'MarkerSize', 3);
    axis(ax2, 'equal');  grid(ax2, 'on');
    xlabel(ax2, 'x forward (m)');  ylabel(ax2, 'z up (m)');
    title(ax2, 'Side view', 'FontSize', 8);
    ctx = save_page(ctx, fig);
end

function ctx = page_dynamics(ctx)
    R = ctx.R;  D = R.D;  Opt = R.Opt;
    [fig, bg, ctx] = new_page(ctx, '3. Dynamics');
    L = {};
    L{end+1,1} = sprintf('Arm %.3f kg, CoM %.1f mm, inertia about the socket %.5f kg*m^2.', D.mass.arm_kg, 1000 * D.mass.arm_com_m, D.mass.arm_inertia_socket_kgm2);
    L{end+1,1} = sprintf('With payload %.2f kg at %.0f mm: %.3f kg, CoM %.1f mm, inertia about the socket %.5f, about the CoM %.5f kg*m^2.', ...
        D.opt.payload_kg, 1000 * D.opt.grip_x_m, D.mass.total_kg, 1000 * D.mass.total_com_m, D.mass.total_inertia_socket_kgm2, D.mass.total_inertia_cm_kgm2);
    L{end+1,1} = sprintf('Dynamic factor %.2f; arm-alone mass budget %.3f kg (ratio %.2f).', D.opt.dynamic_factor, D.mass.arm_alone_budget_kg, D.mass.arm_alone_budget_ratio);
    L{end+1,1} = '';
    I = D.interface;
    rows = {'total mass (kg)', fnum(D.mass.total_kg, '%.3f'), fnum(D.mass.budget_kg, '%.3f'), fnum(D.mass.budget_ratio, '%.2f');
            'pull force (N)', fnum(I.pull_N, '%.2f'), fnum(I.pull_limit_N, '%.2f'), fnum(I.pull_ratio, '%.2f');
            'static moment (N*m)', fnum(I.moment_static_Nm, '%.3f'), fnum(I.moment_limit_Nm, '%.3f'), fnum(I.moment_static_Nm / I.moment_limit_Nm, '%.2f');
            'peak moment (N*m)', fnum(I.moment_peak_Nm, '%.3f'), fnum(I.moment_limit_Nm, '%.3f'), fnum(I.moment_ratio, '%.2f')};
    L = [L; tbl({'socket interface', 'value', 'budget', 'ratio'}, rows, [22 10 10 8], 'lrrr')];
    L{end+1,1} = sprintf('Phase 1 peak moment %.3f N*m, pull %.2f N. Payload allowed by the moment budget: %.3f kg.', ...
        I.phase1_peak_moment_Nm, I.phase1_peak_pull_N, I.payload_allowed_by_moment_kg);
    L{end+1,1} = '';
    if ~isempty(D.joints)
        J = D.joints;  rows = cell(numel(J), 8);
        for i = 1:numel(J)
            rows(i, :) = {J(i).name, fnum(J(i).torque_peak_Nm, '%.3f'), fnum(J(i).omega_rad_s, '%.2f'), fnum(J(i).power_joint_W, '%.2f'), ...
                fnum(J(i).gear_ratio, '%.0f'), fnum(1000 * J(i).motor_torque_Nm, '%.2f'), fnum(J(i).power_electrical_W, '%.2f'), fnum(J(i).heat_peak_W, '%.2f')};
        end
        L = [L; tbl({'joint', 'T peak', 'rad/s', 'P W', 'ratio', 'Tm mNm', 'Pel W', 'heat W'}, rows, [18 8 7 7 7 8 7 7], 'lrrrrrrr')];
    else
        L{end+1,1} = 'No actuated wrist joint is enabled in config.m.';
    end
    L{end+1,1} = sprintf('Grip: force %.1f N, closing speed %.3f m/s, power %.2f W (electrical %.2f W).', D.grip.force_N, D.grip.closing_speed_m_s, D.grip.power_W, D.grip.power_electrical_W);
    L{end+1,1} = sprintf('Actuators: peak electrical %.2f W, peak heat %.2f W, average heat %.3f W (duty %.2f).', ...
        D.actuators.peak_electrical_W, D.actuators.heat_peak_W, D.actuators.heat_average_W, D.opt.duty);
    L{end+1,1} = '';
    sec = D.sections;  rows = cell(numel(sec), 6);
    for i = 1:numel(sec)
        rows(i, :) = {sec(i).name, fnum(1000 * sec(i).x_m, '%.0f'), fnum(sec(i).shear_N, '%.2f'), fnum(sec(i).bending_Nm, '%.3f'), fnum(sec(i).axial_N, '%.2f'), fnum(sec(i).torsion_Nm, '%.3f')};
    end
    L = [L; tbl({'section load', 'x mm', 'V N', 'M N*m', 'N N', 'T N*m'}, rows, [18 6 8 8 8 8], 'lrrrrr')];
    y = put_text(bg, L, 0.945, 7.5);

    [ax1, ax2] = two_axes(fig, y);
    data = [D.mass.budget_ratio, I.moment_ratio, I.pull_ratio];
    leg = {'reference arm + payload'};
    if Opt.feasible
        data = [data; Opt.budget.optimized.mass_ratio, Opt.budget.optimized.moment_ratio, Opt.budget.optimized.pull_ratio];
        leg{end+1} = 'optimised arm + payload';
    end
    bar(ax1, data');  hold(ax1, 'on');
    plot(ax1, [0.5 3.5], [1 1], 'r--');
    set(ax1, 'XTick', 1:3, 'XTickLabel', {'mass', 'moment', 'pull'});
    ylabel(ax1, 'ratio to the Phase 1 budget');  title(ax1, 'Budget utilisation (limit = 1)', 'FontSize', 8);
    legend(ax1, [leg, {'limit'}], 'FontSize', 6, 'Location', 'northwest', 'Interpreter', 'none');
    if ~isempty(D.joints)
        J = D.joints;
        bar(ax2, [D.opt.dynamic_factor * [J.torque_static_Nm]', [J.torque_inertial_Nm]'], 'stacked');
        set_ticks(ax2, {J.name});
        ylabel(ax2, 'torque (N*m)');  title(ax2, 'Joint peak torque', 'FontSize', 8);
        legend(ax2, {'static x dynamic factor', 'inertial'}, 'FontSize', 6, 'Interpreter', 'none');
    else
        text(ax2, 0.1, 0.5, 'no actuated joint', 'Units', 'normalized');  axis(ax2, 'off');
    end
    ctx = save_page(ctx, fig);
end

function ctx = page_structural(ctx)
    R = ctx.R;  S = R.S;  cfg = R.cfg;
    [fig, bg, ctx] = new_page(ctx, '4. Structural mechanics');
    L = {};
    L{end+1,1} = sprintf('Loads at the socket: M %.3f N*m, V %.2f N, T %.3f N*m. At the wrist: M %.3f N*m, V %.2f N, T %.3f N*m.', ...
        S.loads.M0, S.loads.V0, S.loads.T0, S.loads.Mw, S.loads.Vw, S.loads.Tw);
    L{end+1,1} = sprintf('Tube OD %.1f mm, length %.0f mm; Kt %.1f; push force %.0f N; deflection limit %.1f mm; twist limit %.1f deg.', ...
        1000 * S.geometry.tube_outer_diameter_m, 1000 * S.geometry.tube_length_m, S.opt.Kt, S.opt.push_force_N, 1000 * S.opt.defl_limit_m, S.opt.twist_limit_deg);
    L{end+1,1} = sprintf('Required safety factors: static %.1f, buckling %.1f (fatigue %.1f in section 7).', cfg.design.sf_static, cfg.design.sf_buckling, cfg.design.sf_fatigue);
    L{end+1,1} = '';
    n = numel(S.results);  rows = cell(n, 12);
    for i = 1:n
        r = S.results(i);
        rows(i, :) = {short_name(r.name, 16), fnum(1000 * r.tube.t_m, '%.1f'), strrep(r.tube.governing, '_', ' '), fnum(r.SF_static, '%.0f'), ...
            fnum(r.SF_euler, '%.0f'), fnum(1000 * r.deflection_m, '%.3f'), fnum(1000 * r.shaft.d_m, '%.1f'), fnum(r.shaft.SF, '%.1f'), ...
            fnum(1000 * r.pin.d_m, '%.1f'), fnum(1000 * r.socket.t_m, '%.1f'), fnum(1000 * r.mass_total_kg, '%.0f'), yn(r.feasible)};
    end
    L = [L; tbl({'material', 't mm', 'governs', 'SF stat', 'SF eul', 'defl mm', 'shaft', 'SF sh', 'pin', 'sock', 'mass g', 'ok'}, ...
        rows, [16 5 10 7 6 7 6 6 5 5 6 3], 'lrlrrrrrrrrl')];
    L{end+1,1} = '';
    L{end+1,1} = 'shaft, pin, sock = diameter / wall in mm at the static sizing (fatigue corrections in section 7); mass = tube + shaft + pin + socket.';
    r1 = S.results(1);
    L{end+1,1} = sprintf('Stresses of %s: bending %.2f MPa, torsion %.2f MPa, shear %.2f MPa, von Mises x Kt %.2f MPa, strain %.2e.', ...
        short_name(r1.name, 20), r1.stress_bending_Pa / 1e6, r1.stress_torsion_Pa / 1e6, r1.stress_shear_Pa / 1e6, r1.stress_vm_Pa / 1e6, r1.strain_max);
    y = put_text(bg, L, 0.945, 7.2);

    [ax1, ax2] = two_axes(fig, y);
    names = cellfun(@(s) short_name(s, 12), {S.results.name}, 'UniformOutput', false);
    bar(ax1, 1000 * [S.results.mass_total_kg]);
    set_ticks(ax1, names);  ylabel(ax1, 'structure mass (g)');  title(ax1, 'Tube + shaft + pin + socket', 'FontSize', 8);
    sf = zeros(n, 3);
    for i = 1:n, sf(i, :) = [S.results(i).SF_static, S.results(i).shaft.SF, S.results(i).pin.SF]; end
    sf(isinf(sf)) = NaN;
    bar(ax2, sf);  hold(ax2, 'on');
    plot(ax2, [0.5 n + 0.5], cfg.design.sf_static * [1 1], 'r--');
    set(ax2, 'YScale', 'log');  set_ticks(ax2, names);
    ylabel(ax2, 'static safety factor');  title(ax2, 'Safety factors (dashed: required)', 'FontSize', 8);
    legend(ax2, {'tube', 'shaft', 'pin', 'required'}, 'FontSize', 6, 'Location', 'best');
    ctx = save_page(ctx, fig);
end

function ctx = page_materials(ctx)
    R = ctx.R;  Mt = R.Mt;
    [fig, bg, ctx] = new_page(ctx, '5. Material engineering');
    T = Mt.table;  n = numel(T);
    L = {};
    L{end+1,1} = 'Ranking (feasible materials first). Score = weighted min-max criteria, 0..1.';
    rows = cell(n, 8);
    for k = 1:n
        i = Mt.ranking(k);
        rows(k, :) = {num2str(k), short_name(T(i).name, 26), fnum(T(i).score, '%.2f'), yn(T(i).feasible), fnum(1000 * T(i).mass_kg, '%.0f'), ...
            fnum(T(i).SF_static, '%.0f'), sprintf('%d/%d', T(i).corrosion_score, T(i).wear_score), T(i).process};
    end
    L = [L; tbl({'#', 'material', 'score', 'ok', 'mass g', 'SF', 'corr/wear', 'process'}, rows, [2 26 6 3 7 6 9 9], 'llrlrrll')];
    L{end+1,1} = '';
    rows = cell(n, 8);
    for i = 1:n
        rows(i, :) = {short_name(T(i).name, 26), fnum(T(i).density_kg_m3, '%.0f'), fnum(T(i).E_GPa, '%.1f'), fnum(T(i).sigma_y_MPa, '%.0f'), ...
            fnum(T(i).sigma_f_MPa, '%.0f'), fnum(T(i).k_W_mK, '%.2f'), fnum(T(i).index_E_beam, '%.2f'), fnum(T(i).index_sy_beam, '%.0f')};
    end
    L = [L; tbl({'material', 'rho', 'E GPa', 'sy MPa', 'sf MPa', 'k W/mK', 'sqrtE/rho', 'sy^2/3/rho'}, rows, [26 6 7 7 7 7 9 10], 'lrrrrrrr')];
    L{end+1,1} = 'rho in kg/m3; sf = fatigue strength at the material''s own N_f (not comparable between materials).';
    L{end+1,1} = '';
    wf = fieldnames(Mt.weights);  ws = cell(1, numel(wf));
    for k = 1:numel(wf), ws{k} = sprintf('%s %.2f', wf{k}, Mt.weights.(wf{k})); end
    L = [L; wrap(['Weights (placeholders): ' strjoin(ws, ', ')], 105, '', '  ')];
    for i = 1:n
        if ~isempty(T(i).missing_data), L = [L; wrap(sprintf('%s: missing %s.', T(i).name, strjoin(T(i).missing_data, ', ')), 105, 'Data gap: ', '          ')]; end %#ok<AGROW>
        if ~isempty(T(i).note), L = [L; wrap(sprintf('%s: %s', short_name(T(i).name, 26), T(i).note), 105, 'Note: ', '      ')]; end %#ok<AGROW>
    end
    y = put_text(bg, L, 0.945, 7.2);

    [ax1, ax2] = two_axes(fig, y);
    sc = [T.score];  ord = Mt.ranking;
    b = bar(ax1, sc(ord));  b.FaceColor = 'flat';
    for k = 1:numel(ord)
        if T(ord(k)).feasible, b.CData(k, :) = [0.2 0.4 0.8]; else, b.CData(k, :) = [0.7 0.7 0.7]; end
    end
    set_ticks(ax1, cellfun(@(s) short_name(s, 12), {T(ord).name}, 'UniformOutput', false));
    ylabel(ax1, 'score (grey = infeasible)');  title(ax1, 'Weighted score', 'FontSize', 8);
    x = [T.index_E_beam];  yv = [T.index_sy_beam];
    scatter(ax2, x, yv, 40, 'filled');  hold(ax2, 'on');
    for i = 1:n, text(ax2, x(i), yv(i), ['  ' short_name(T(i).name, 12)], 'FontSize', 6, 'Interpreter', 'none'); end
    grid(ax2, 'on');  xlabel(ax2, 'stiffness index sqrt(E)/rho');  ylabel(ax2, 'strength index sy^{2/3}/rho');
    title(ax2, 'Light, stiff and strong beams (upper right is better)', 'FontSize', 8);
    ctx = save_page(ctx, fig);
end

function ctx = page_thermal(ctx)
    R = ctx.R;  Th = R.Th;
    [fig, bg, ctx] = new_page(ctx, '6. Thermal analysis');
    L = {};
    s = Th.sources;  rows = cell(numel(s), 4);
    for i = 1:numel(s), rows(i, :) = {s(i).name, s(i).location, fnum(s(i).Q_peak_W, '%.3f'), fnum(s(i).Q_avg_W, '%.3f')}; end
    L = [L; tbl({'heat source', 'location', 'peak W', 'average W'}, rows, [22 12 9 10], 'llrr')];
    L{end+1,1} = sprintf('Socket heat budget %.2f W; skin limit slope %.3f K per W; convection %.1f W/m2K, emissivity %.2f.', ...
        Th.limits.socket_heat_W, Th.limits.skin_K_per_W, Th.opt.h_conv_W_m2K, Th.opt.emissivity);
    L{end+1,1} = sprintf('Wrist module: surface %.4f m2, mass %.2f kg. Limits: touch %.0f C, electronics %.0f C.', ...
        Th.geometry.surface_area_m2, Th.geometry.module_mass_kg, Th.opt.touch_limit_c, Th.opt.electronics_max_c);
    L{end+1,1} = '';
    n = numel(Th.results);  rows = cell(n, 10);
    for i = 1:n
        r = Th.results(i);
        rows(i, :) = {short_name(r.name, 24), fnum(r.Q_socket_W, '%.2f'), fnum(r.Q_socket_ratio, '%.2f'), fnum(r.T_skin_C, '%.2f'), ...
            fnum(r.skin_margin_K, '%.2f'), fnum(r.T_electronics_C, '%.1f'), fnum(r.scenario(2).theta_wrist_K, '%.3f'), ...
            fnum(r.scenario(1).tau_s / 60, '%.0f'), fnum(r.duty_max, '%.2f'), yn(r.pass)};
    end
    L = [L; tbl({'material', 'Q sock W', 'ratio', 'T skin C', 'margin K', 'T el C', 'rise hot K', 'tau min', 'duty', 'ok'}, ...
        rows, [24 8 6 8 8 6 10 7 5 3], 'lrrrrrrrrl')];
    L{end+1,1} = 'Q sock = electronics heat + heat conducted along the tube; rise hot = wrist temperature rise at the maximum ambient.';
    L{end+1,1} = 'Skin and electronics temperatures use the Phase 1 baseline at nominal ambient; heat from the skin into the arm is ignored.';
    y = put_text(bg, L, 0.945, 7.2);

    [ax1, ax2] = two_axes(fig, y);
    cols = lines(max(n, 1));  h = zeros(1, n);  hold(ax1, 'on');
    for i = 1:n
        sc = Th.results(i).scenario(1);
        h(i) = plot(ax1, 1000 * sc.profile_s_m, sc.profile_T_C - sc.Ta_C, 'Color', cols(i, :), 'LineWidth', 1);
    end
    grid(ax1, 'on');  xlabel(ax1, 'distance from the socket centre (mm)');  ylabel(ax1, 'rise above ambient (K)');
    title(ax1, 'Tube temperature profile (average heat)', 'FontSize', 8);
    legend(ax1, h, cellfun(@(q) short_name(q, 14), {Th.results.name}, 'UniformOutput', false), 'FontSize', 6, 'Location', 'best', 'Interpreter', 'none');
    bar(ax2, [Th.results.Q_socket_W]);  hold(ax2, 'on');
    plot(ax2, [0.5 n + 0.5], Th.limits.socket_heat_W * [1 1], 'r--');
    set_ticks(ax2, cellfun(@(q) short_name(q, 12), {Th.results.name}, 'UniformOutput', false));
    ylabel(ax2, 'heat into the socket (W)');  title(ax2, 'Socket heat (dashed: budget)', 'FontSize', 8);
    ctx = save_page(ctx, fig);
end

function ctx = page_fatigue(ctx)
    R = ctx.R;  F = R.F;  cfg = R.cfg;
    [fig, bg, ctx] = new_page(ctx, '7. Fatigue and reliability');
    L = {};
    L{end+1,1} = sprintf('Service: %d lifts per year, %.1f years, %d cycles. Kf %.2f, reliability factor %.3f, design reliability %.2f per part (series %.3f).', ...
        F.cycles.per_year, F.cycles.service_years, F.cycles.total, F.Kf, F.k_reliability, F.reliability.target_per_component, F.reliability.system_series);
    L{end+1,1} = sprintf('Required fatigue safety factor %.1f. Goodman mean-stress correction, Miner rule, S-N line without endurance knee.', cfg.design.sf_fatigue);
    L{end+1,1} = '';
    n = numel(F.results);  rows = cell(n, 11);
    for i = 1:n
        r = F.results(i);
        rows(i, :) = {short_name(r.name, 24), fnum(r.curve.Se / 1e6, '%.0f'), fnum(r.curve.b, '%.3f'), ternary(r.curve_estimated, 'est', ''), ...
            fnum(r.tube.SF, '%.0f'), fnum(r.shaft.SF, '%.2f'), fnum(r.pin.SF, '%.1f'), fnum(1000 * r.shaft.d_required_m, '%.1f'), ...
            fnum(1000 * r.pin.d_required_m, '%.1f'), fyears(r.life_years_min), yn(r.feasible_as_sized)};
    end
    L = [L; tbl({'material', 'Se MPa', 'slope b', 'est', 'SF tube', 'SF shaft', 'SF pin', 'd sh mm', 'd pin mm', 'life yr', 'ok'}, ...
        rows, [24 7 8 4 8 8 7 7 8 8 3], 'lrrlrrrrrrl')];
    L{end+1,1} = 'Se = corrected fatigue strength at N_f; est = S-N curve estimated (no fatigue data); d sh / d pin = diameters required for the target SF.';
    L{end+1,1} = '';
    h = F.hybrid;
    L{end+1,1} = 'Lightest material per component that meets the fatigue safety factor:';
    L{end+1,1} = sprintf('  tube  : %s (%.1f g)', h.tube.name, 1000 * h.tube.mass_kg);
    L{end+1,1} = sprintf('  shaft : %s (%.1f g, at the required diameter)', h.shaft.name, 1000 * h.shaft.mass_kg);
    L{end+1,1} = sprintf('  pin   : %s (%.1f g, at the required diameter)', h.pin.name, 1000 * h.pin.mass_kg);
    L{end+1,1} = sprintf('  total : %.1f g (socket excluded)', 1000 * h.mass_without_socket_kg);
    y = put_text(bg, L, 0.945, 7);

    [ax1, ax2] = two_axes(fig, y);
    cols = lines(max(n, 1));  hh = zeros(1, n);  hold(ax1, 'on');
    for i = 1:n
        r = F.results(i);
        hh(i) = loglog(ax1, r.sn.N, r.sn.sigma_Pa / 1e6, 'Color', cols(i, :), 'LineWidth', 1);
        loglog(ax1, F.cycles.total, r.shaft.sigma_rev_Pa / 1e6, 'o', 'Color', cols(i, :), 'MarkerSize', 5);
    end
    yl = get(ax1, 'YLim');
    plot(ax1, F.cycles.total * [1 1], yl, 'k:');
    set(ax1, 'YLim', yl);  grid(ax1, 'on');
    xlabel(ax1, 'cycles N');  ylabel(ax1, 'fully reversed stress (MPa)');
    title(ax1, 'S-N curves (o: shaft stress at the service life)', 'FontSize', 8);
    legend(ax1, hh, cellfun(@(q) short_name(q, 14), {F.results.name}, 'UniformOutput', false), 'FontSize', 6, 'Location', 'southwest', 'Interpreter', 'none');
    sf = zeros(n, 3);
    for i = 1:n, sf(i, :) = [F.results(i).tube.SF, F.results(i).shaft.SF, F.results(i).pin.SF]; end
    sf(isinf(sf)) = NaN;
    bar(ax2, sf);  hold(ax2, 'on');
    plot(ax2, [0.5 n + 0.5], cfg.design.sf_fatigue * [1 1], 'r--');
    set(ax2, 'YScale', 'log');
    set_ticks(ax2, cellfun(@(q) short_name(q, 12), {F.results.name}, 'UniformOutput', false));
    ylabel(ax2, 'fatigue safety factor');  title(ax2, 'At the statically sized dimensions (dashed: required)', 'FontSize', 8);
    legend(ax2, {'tube', 'shaft', 'pin', 'required'}, 'FontSize', 6, 'Location', 'best');
    ctx = save_page(ctx, fig);
end

function ctx = page_optimization(ctx)
    R = ctx.R;  Opt = R.Opt;
    [fig, bg, ctx] = new_page(ctx, '8. Optimisation');
    L = {};
    if ~Opt.feasible
        L = wrap('No feasible design: see the warnings page.', 100, '', '');
        put_text(bg, L, 0.945, 8);
        ctx = save_page(ctx, fig);
        return
    end
    d = Opt.design;
    L{end+1,1} = sprintf('Objective (structure mass + complexity penalty): %.1f g; structure mass %.1f g; %d distinct material(s).', ...
        1000 * d.objective_kg, 1000 * d.mass_structure_kg, d.n_distinct_materials);
    rows = {'forearm tube', d.tube_material, sprintf('OD %.1f x wall %.1f mm (%s)', 1000 * d.tube_od_m, 1000 * d.tube_t_m, strrep(d.tube_governing, '_', ' ')), fnum(1000 * d.mass_tube_kg, '%.1f');
            'rotation shaft', d.shaft_material, sprintf('d %.1f mm', 1000 * d.shaft_d_m), fnum(1000 * d.mass_shaft_kg, '%.1f');
            'flexion pin', d.pin_material, sprintf('d %.1f mm', 1000 * d.pin_d_m), fnum(1000 * d.mass_pin_kg, '%.1f');
            'socket shell', d.socket_material, sprintf('wall %.1f mm', 1000 * d.socket_t_m), fnum(1000 * d.mass_socket_kg, '%.1f')};
    L = [L; tbl({'part', 'material', 'size', 'mass g'}, rows, [15 30 32 7], 'lllr')];
    L{end+1,1} = '';
    p = Opt.performance;
    L{end+1,1} = sprintf('Tube: static SF %.0f, fatigue SF %.0f, tip deflection %.3f mm, twist %.3f deg. Thermal: %s, skin %.2f C.', ...
        p.tube_SF_static, p.tube_SF_fatigue, 1000 * p.tip_deflection_m, p.twist_deg, ternary(p.thermal_pass, 'pass', 'FAIL'), p.skin_temp_C);
    L{end+1,1} = '';
    b0 = Opt.budget.reference;  b1 = Opt.budget.optimized;
    rows = {'total mass with payload (kg)', fnum(b0.m_total_kg, '%.3f'), fnum(b1.m_total_kg, '%.3f');
            'CoM from the socket (mm)', fnum(1000 * b0.com_m, '%.0f'), fnum(1000 * b1.com_m, '%.0f');
            'mass budget at that CoM (kg)', fnum(b0.mass_limit_kg, '%.3f'), fnum(b1.mass_limit_kg, '%.3f');
            'mass ratio', fnum(b0.mass_ratio, '%.2f'), fnum(b1.mass_ratio, '%.2f');
            'peak moment (N*m)', fnum(b0.moment_Nm, '%.3f'), fnum(b1.moment_Nm, '%.3f');
            'moment ratio', fnum(b0.moment_ratio, '%.2f'), fnum(b1.moment_ratio, '%.2f');
            'pull ratio', fnum(b0.pull_ratio, '%.2f'), fnum(b1.pull_ratio, '%.2f');
            'within the Phase 1 budget', yn(b0.pass), yn(b1.pass)};
    L = [L; tbl({'soft-tissue budget', 'reference', 'optimised'}, rows, [32 12 12], 'lrr')];
    L{end+1,1} = sprintf('Largest hand mass that fits with the required payload: %s kg. Largest payload with these masses: %s kg.', ...
        fnum(Opt.budget.max_hand_mass_kg, '%.3f'), fnum(Opt.budget.max_payload_kg, '%.3f'));
    L{end+1,1} = sprintf('Wrist unit length %.0f mm, available %.0f mm (%s). Wrist position: Phase 1 %.0f mm, anatomical estimate %.0f mm.', ...
        1000 * Opt.packaging.wrist_unit_length_m, 1000 * Opt.packaging.available_length_m, ternary(Opt.packaging.fits_length, 'fits', 'DOES NOT FIT'), ...
        1000 * Opt.packaging.wrist_x_phase1_m, 1000 * Opt.packaging.wrist_x_anatomical_m);
    L{end+1,1} = sprintf('Hand: palm %.0f x %.0f x %.0f mm, finger %.0f x %.0f x %.1f mm in %s.', 1000 * Opt.hand.palm_length_m, ...
        1000 * Opt.hand.palm_breadth_m, 1000 * Opt.hand.palm_thickness_m, 1000 * Opt.hand.finger_length_m, 1000 * Opt.hand.finger_width_m, ...
        1000 * Opt.hand.finger_thickness_m, Opt.hand.finger_material);
    y = put_text(bg, L, 0.945, 7.2);

    [ax1, ax2] = two_axes(fig, y);
    bar(ax1, 1000 * Opt.mass.kg);
    set_ticks(ax1, strrep(Opt.mass.names, '_', ' '));
    ylabel(ax1, 'mass (g)');
    title(ax1, sprintf('Optimised arm %.0f g (reference %.0f g)', 1000 * Opt.mass.total_kg, 1000 * Opt.mass.reference_total_kg), 'FontSize', 8);
    c = Opt.candidates;  J = 1000 * [c.J_kg];  J(~isfinite(J)) = NaN;
    plot(ax2, 1000 * [c.od_m], J, '-o', 'MarkerSize', 4);
    grid(ax2, 'on');  xlabel(ax2, 'tube outer diameter (mm)');  ylabel(ax2, 'best structure objective (g)');
    title(ax2, 'Diameter search', 'FontSize', 8);
    ctx = save_page(ctx, fig);
end

function ctx = page_actuators(ctx)
    R = ctx.R;  Opt = R.Opt;  D = R.D;
    L = {};
    L{end+1,1} = 'Actuator requirements (peak joint loads from dynamics; motor and gearbox sizes from placeholder models).';
    L{end+1,1} = '';
    a = Opt.actuators;  rows = cell(numel(a), 11);
    for i = 1:numel(a)
        rows(i, :) = {a(i).name, fnum(a(i).tau_out_Nm, '%.3f'), fnum(a(i).omega_out_rad_s, '%.2f'), fnum(a(i).N, '%.0f'), num2str(a(i).stages), ...
            fnum(a(i).motor_speed_rad_s * 60 / (2 * pi), '%.0f'), fnum(1000 * a(i).motor_torque_peak_Nm, '%.2f'), fnum(1000 * a(i).motor_torque_cont_Nm, '%.2f'), ...
            sprintf('%.1fx%.1f', 1000 * a(i).motor_D_m, 1000 * a(i).motor_L_m), sprintf('%.1fx%.1f', 1000 * a(i).gear_D_m, 1000 * a(i).gear_L_m), fnum(1000 * a(i).mass_kg, '%.0f')};
    end
    L = [L; tbl({'actuator', 'T out', 'rad/s', 'ratio', 'st', 'motor rpm', 'Tm pk', 'Tm cont', 'motor DxL', 'gear DxL', 'mass g'}, ...
        rows, [15 7 6 6 2 9 7 8 11 11 6], 'lrrrrrrrrrr')];
    L{end+1,1} = 'T out in N*m; Tm in mN*m; sizes in mm; st = gearbox stages.';
    L{end+1,1} = '';
    L{end+1,1} = sprintf('Peak electrical power (all actuators): %.2f W. Peak heat %.2f W, average heat %.3f W at duty %.2f.', ...
        D.actuators.peak_electrical_W, D.actuators.heat_peak_W, D.actuators.heat_average_W, D.opt.duty);
    L{end+1,1} = sprintf('Efficiencies: gearbox %.2f, motor %.2f. Maximum motor speed %.0f rpm.', D.opt.eta_gear, D.opt.eta_motor, Opt.opt.motor_speed_max_rad_s * 60 / (2 * pi));
    L{end+1,1} = sprintf('Grip drive: force %.1f N at the fingertip through a %.0f mm lever; closing speed %.3f m/s.', D.grip.force_N, 1000 * Opt.opt.grip_lever_m, D.grip.closing_speed_m_s);
    L = [L; wrap(['Select real motors and gearboxes from a catalogue using T out, rad/s and the continuous and peak motor torque above; ' ...
        'then update the actuator pockets in the dimension table.'], 105, 'Next step: ', '            ')];
    ctx = text_page(ctx, '9. Motor and actuator requirements', L, 7.2);
end

function ctx = page_dimensions(ctx)
    Opt = ctx.R.Opt;
    L = {};
    if ~Opt.feasible
        L{end+1,1} = 'No design dimensions: the optimisation found no feasible design.';
        ctx = text_page(ctx, '10. Estimated design dimensions', L, 8);
        return
    end
    L = [L; wrap(['Input for the SolidWorks model. Status: computed = from the analysis; estimate = placeholder models; reference = intact-side ' ...
        'anatomy or Phase 1 value; check = confirm with the design team; placeholder = assumption.'], 118, '', '')];
    L{end+1,1} = '';
    T = Opt.dimensions;  rows = cell(numel(T), 6);
    for k = 1:numel(T)
        if ischar(T(k).value), vs = T(k).value; else, vs = sprintf('%.2f', T(k).value); end
        rows(k, :) = {T(k).group, T(k).item, vs, T(k).unit, T(k).status, T(k).basis};
    end
    L = [L; tbl({'group', 'item', 'value', 'unit', 'status', 'basis'}, rows, [22 34 14 6 12 28], 'llrllll')];
    ctx = text_page(ctx, '10. Estimated design dimensions', L, 6.8);
end

function ctx = page_assumptions(ctx)
    R = ctx.R;  cfg = R.cfg;
    L = {};
    L{end+1,1} = 'Phase 1 evidence';
    ec = cfg.meta.evidence_counts;  fn = fieldnames(ec);  s = cell(1, numel(fn));
    for k = 1:numel(fn), s{k} = sprintf('%s %d', fn{k}, ec.(fn{k})); end
    L = [L; wrap(sprintf('%d model constants: %s.', cfg.meta.n_parameters, strjoin(s, ', ')), 108, '  ', '  ')];
    cov = as_array(cfg.meta.coverage);
    for k = 1:numel(cov)
        L = [L; wrap(sprintf('[%s] %s: %s', tostr(cov(k).status), tostr(cov(k).title), tostr(cov(k).caveat)), 108, '  - ', '    ')]; %#ok<AGROW>
    end
    gaps = as_array(cfg.meta.gaps);
    if ~isempty(gaps)
        L{end+1,1} = '';
        L{end+1,1} = 'Phase 1 gaps';
        for k = 1:numel(gaps)
            L = [L; wrap(sprintf('[%s] %s: %s', tostr(gaps(k).severity), tostr(gaps(k).id), tostr(gaps(k).text)), 108, '  - ', '    ')]; %#ok<AGROW>
        end
    end
    L{end+1,1} = '';
    L{end+1,1} = 'Warnings and assumptions of every module';
    wf = fieldnames(R.warnings);
    for k = 1:numel(wf)
        w = R.warnings.(wf{k});
        L{end+1,1} = ''; %#ok<AGROW>
        L{end+1,1} = sprintf('%s (%d)', wf{k}, numel(w)); %#ok<AGROW>
        for j = 1:numel(w), L = [L; wrap(w{j}, 108, '  - ', '    ')]; end %#ok<AGROW>
    end
    ctx = text_page(ctx, '11. Assumptions, gaps and warnings', L, 7.2);
end

%% =============================== page helpers ===============================
function [fig, bg, ctx] = new_page(ctx, title_str)
    ctx.page = ctx.page + 1;
    fig = figure('Visible', 'off', 'Tag', 'report_page', 'Units', 'inches', 'Position', [0 0 8.27 11.69], ...
        'PaperUnits', 'inches', 'PaperSize', [8.27 11.69], 'PaperPosition', [0 0 8.27 11.69], 'Color', 'w');
    bg = axes('Parent', fig, 'Position', [0 0 1 1], 'Visible', 'off', 'XLim', [0 1], 'YLim', [0 1]);
    text(bg, 0.06, 0.962, title_str, 'FontSize', 13, 'FontWeight', 'bold', 'Interpreter', 'none', 'VerticalAlignment', 'bottom');
    plot(bg, [0.06 0.94], [0.958 0.958], 'k-', 'LineWidth', 0.8);
    text(bg, 0.06, 0.025, 'Bio-Adaptive Mechatronic Prosthetic Arm - Phase 2 mechanical analysis (PRELIMINARY)', ...
        'FontSize', 7, 'Color', [0.3 0.3 0.3], 'Interpreter', 'none');
    text(bg, 0.94, 0.025, sprintf('Page %d  |  %s', ctx.page, ctx.date), 'FontSize', 7, 'Color', [0.3 0.3 0.3], ...
        'HorizontalAlignment', 'right', 'Interpreter', 'none');
end

function ctx = save_page(ctx, fig)
    if ctx.legacy
        print(fig, '-dpdf', sprintf('%s_page%02d.pdf', ctx.pdf(1:end-4), ctx.page));
    else
        exportgraphics(fig, ctx.pdf, 'ContentType', 'vector', 'Append', exist(ctx.pdf, 'file') == 2);
    end
    close(fig);
end

function ctx = text_page(ctx, title_str, txt, sz)
    per = floor(0.85 * 11.69 * 72 / (sz * 1.3));
    n = numel(txt);  np = max(1, ceil(n / per));
    for p = 1:np
        t = title_str;
        if p > 1, t = [title_str ' (cont.)']; end
        [fig, bg, ctx] = new_page(ctx, t);
        seg = txt((p - 1) * per + 1 : min(p * per, n));
        if ~isempty(seg), put_text(bg, seg, 0.945, sz); end
        ctx = save_page(ctx, fig);
    end
end

function y = put_text(bg, txt, y_top, sz)
    text(bg, 0.06, y_top, txt, 'VerticalAlignment', 'top', 'FontName', 'FixedWidth', 'FontSize', sz, 'Interpreter', 'none');
    y = y_top - numel(txt) * sz * 1.3 / (11.69 * 72);
end

function [ax1, ax2] = two_axes(fig, y_text_bottom)
    bot = 0.10;
    h = min(0.34, max(0.14, y_text_bottom - 0.07 - bot));
    ax1 = axes('Parent', fig, 'Position', [0.09 bot 0.38 h], 'FontSize', 7, 'Box', 'on');
    ax2 = axes('Parent', fig, 'Position', [0.57 bot 0.38 h], 'FontSize', 7, 'Box', 'on');
end

function set_ticks(ax, labels)
    set(ax, 'XTick', 1:numel(labels), 'XTickLabel', labels, 'XTickLabelRotation', 25, 'TickLabelInterpreter', 'none');
end

%% =============================== text helpers ===============================
function out = tbl(headers, rows, widths, align)
    n = numel(headers);
    if nargin < 4 || isempty(align), align = repmat('l', 1, n); end
    h = cell(1, n);  sp = cell(1, n);
    for j = 1:n
        h{j} = padc(headers{j}, widths(j), 'l');
        sp{j} = repmat('-', 1, widths(j));
    end
    out = {strjoin(h, ' '); strjoin(sp, ' ')};
    for i = 1:size(rows, 1)
        c = cell(1, n);
        for j = 1:n, c{j} = padc(rows{i, j}, widths(j), align(j)); end
        out{end+1, 1} = strjoin(c, ' '); %#ok<AGROW>
    end
end

function s = padc(s, w, al)
    s = char(s);
    if numel(s) > w
        if w > 1, s = [s(1:w - 1) '~']; else, s = s(1:w); end
    end
    pad = repmat(' ', 1, w - numel(s));
    if al == 'r', s = [pad s]; else, s = [s pad]; end
end

function out = wrap(s, width, first, rest)
    words = strsplit(char(s), ' ');
    out = {};  prefix = first;  cur = '';
    for k = 1:numel(words)
        w = words{k};
        if isempty(cur), trial = w; else, trial = [cur ' ' w]; end
        if numel(prefix) + numel(trial) > width && ~isempty(cur)
            out{end+1, 1} = [prefix cur]; %#ok<AGROW>
            prefix = rest;  cur = w;
        else
            cur = trial;
        end
    end
    out{end+1, 1} = [prefix cur];
end

function s = fnum(v, spec)
    if nargin < 2, spec = '%.3g'; end
    if isempty(v) || ~isnumeric(v) || isnan(v)
        s = '-';
    elseif isinf(v)
        s = 'inf';
    else
        s = sprintf(spec, v);
    end
end

function s = fyears(y)
    if isempty(y) || isnan(y), s = '-'; elseif y > 1000, s = '>1000'; else, s = sprintf('%.1f', y); end
end

function s = yn(b)
    if b, s = 'yes'; else, s = 'NO'; end
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end

function s = clip(s, n)
    s = char(s);
    if numel(s) > n, s = ['...' s(end - n + 4:end)]; end
end

function s = short_name(s, n)
    s = char(s);
    if numel(s) > n, s = strtrim(s(1:n)); end
end

function s = tostr(x)
    if ischar(x)
        s = x;
    elseif isstring(x)
        s = char(strjoin(x, ' '));
    elseif isnumeric(x) && ~isempty(x)
        s = num2str(x);
    else
        s = '';
    end
end

function a = as_array(x)
    a = x;
    if iscell(x)
        try
            a = [x{:}];
        catch
            a = [];
        end
    end
end