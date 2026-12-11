function T = test_analysis(varargin)
% TEST_ANALYSIS  Check the calculations and models of every analysis module.
%
%   test_analysis()                          runs main() quietly on phase1/phase1_report.json, then all checks
%   test_analysis('path/phase1_report.json')
%   T = test_analysis(..., 'verbose')        also print the detail of passing checks
%
% Result classes
%   PASS   check satisfied
%   FAIL   hard check violated (code or model error)
%   WARN   soft check violated (consistency with Phase 1 or a design outcome, not necessarily a bug)
% Without an output argument the function raises an error when any hard check fails (useful for CI).
%
% The checks compare each module with independent closed-form or numerical calculations: forward kinematics
% of known poses, inverse-kinematics round trip, parallel-axis inertia, static moment, tube stress and a
% numerical double integration of the deflection, energy balance of the thermal node, S-N curve properties,
% Miner damage, scaling laws, mass and budget roll-ups.

    here = fileparts(mfilename('fullpath'));
    addpath(fullfile(here, '..'));
    verbose = any(strcmpi(varargin, 'verbose'));
    args = varargin(~strcmpi(varargin, 'verbose'));
    R = main(args{:}, 'quiet', 'noreport', 'nosave');

    groups = { ...
        'config',       @group_config; ...
        'kinematics',   @group_kinematics; ...
        'dynamics',     @group_dynamics; ...
        'structural',   @group_structural; ...
        'materials',    @group_materials; ...
        'thermal',      @group_thermal; ...
        'fatigue',      @group_fatigue; ...
        'optimization', @group_optimization; ...
        'pipeline',     @group_pipeline};

    all_r = [];
    for g = 1:size(groups, 1)
        try
            r = groups{g, 2}(R);
        catch err
            r = res(['group raised an error: ' err.message], false, '', false);
        end
        for k = 1:numel(r), r(k).group = groups{g, 1}; end
        all_r = [all_r, r]; %#ok<AGROW>
    end

    %% Report
    n_pass = nnz([all_r.ok]);
    n_fail = nnz(~[all_r.ok] & ~[all_r.soft]);
    n_warn = nnz(~[all_r.ok] & [all_r.soft]);
    last = '';
    for k = 1:numel(all_r)
        r = all_r(k);
        if ~strcmp(r.group, last)
            fprintf('\n[%s]\n', r.group);
            last = r.group;
        end
        if r.ok
            tag = 'PASS';
        elseif r.soft
            tag = 'WARN';
        else
            tag = 'FAIL';
        end
        if r.ok && ~verbose
            fprintf('  %s  %s\n', tag, r.name);
        elseif isempty(r.detail)
            fprintf('  %s  %s\n', tag, r.name);
        else
            fprintf('  %s  %s  (%s)\n', tag, r.name, r.detail);
        end
    end
    fprintf('\n%d checks: %d passed, %d failed, %d warnings\n', numel(all_r), n_pass, n_fail, n_warn);

    T.results = all_r;
    T.n_pass = n_pass;  T.n_fail = n_fail;  T.n_warn = n_warn;
    T.R = R;
    if nargout == 0 && n_fail > 0
        error('test_analysis:failed', '%d check(s) failed.', n_fail);
    end
end

%% =============================== helpers ===============================
function s = res(name, ok, detail, soft)
    s = struct('name', name, 'ok', logical(all(ok(:))), 'detail', detail, 'soft', soft);
end

function p = tip_of(K, q)
    Fk = K.fk(q);
    p = Fk.tip(1:3, 4);
end

function ok = budget_pass(cfg, m, x, mp, xg, df, alpha)
% Independent re-implementation of the Phase 1 budget check.
    G = 9.80665;
    m_tot = sum(m) + mp;
    d_tot = (sum(m .* x) + mp * xg) / m_tot;
    lim = cfg.limits.max_total_mass_at_com(d_tot);
    M = df * G * (sum(m .* x) + mp * xg) + (sum(m .* x .^ 2) + mp * xg ^ 2) * alpha;
    ok = m_tot <= lim && M <= cfg.limits.moment_max_nm && df * G * m_tot <= cfg.limits.pull_max_n;
end

%% =============================== groups ===============================
function r = group_config(R)
    cfg = R.cfg;  b = cfg.bio;  r = [];
    sections = {'meta', 'bio', 'arm', 'limits', 'req', 'design', 'env', 'materials', 'opt', 'warnings'};
    r = [r, res('cfg has every section', all(isfield(cfg, sections)), strjoin(sections(~isfield(cfg, sections)), ', '), false)];

    need = {'anthropometry_upper_arm_length_m', 'anthropometry_forearm_length_m', 'anthropometry_hand_length_m', ...
            'anthropometry_wrist_diameter_m', 'anthropometry_hand_breadth_m', 'anthropometry_middle_finger_length_m', ...
            'limb_length_m'};
    bad = {};
    for k = 1:numel(need)
        if ~isfield(b, need{k}) || ~isfinite(b.(need{k})), bad{end+1} = need{k}; end %#ok<AGROW>
    end
    r = [r, res('required Phase 1 dimensions are finite', isempty(bad), strjoin(bad, ', '), false)];

    f = cfg.limits.max_total_mass_at_com;
    v = [f(0.10), f(0.30)];
    r = [r, res('mass budget is positive and falls with the CoM distance', all(isfinite(v)) && all(v > 0) && v(1) > v(2), ...
        sprintf('%.3f kg at 100 mm, %.3f kg at 300 mm', v(1), v(2)), false)];

    G = 9.80665;
    Fg = cfg.req.grip_safety_factor * cfg.req.payload_max_kg * G / (2 * cfg.req.grip_friction_mu);
    r = [r, res('grip force follows N = SF m g / (2 mu)', abs(cfg.req.grip_force_required_n - Fg) < 1e-9, '', false)];
    r = [r, res('total cycles = per day x 365 x years', ...
        abs(cfg.req.total_cycles - cfg.req.lift_cycles_per_day * 365 * cfg.req.service_years) < 1e-6, '', false)];

    Jp = cfg.req.joints;  ok = true;
    for k = 1:numel(Jp)
        if Jp(k).enabled && strcmp(Jp(k).type, 'revolute') && Jp(k).rom_deg(1) > Jp(k).rom_deg(2), ok = false; end
    end
    r = [r, res('enabled joints have min <= max limits', ok, '', false)];

    M = cfg.materials;
    r = [r, res('materials have positive E, density and yield', ...
        all([M.E_Pa] > 0) && all([M.rho] > 0) && all([M.sigma_y_Pa] > 0), '', false)];
    r = [r, res('warnings are a cell array of text', iscell(cfg.warnings) && all(cellfun(@ischar, cfg.warnings)), '', true)];
end

function r = group_kinematics(R)
    K = R.K;  cfg = R.cfg;  r = [];  L = K.L;
    Jp = cfg.req.joints;
    nrev = nnz([Jp.enabled] & strcmp({Jp.type}, 'revolute'));
    r = [r, res('DOF counts match the enabled revolute joints', ...
        K.dof.prosthesis_active == nrev && K.dof.chain_active == 3 + nrev, ...
        sprintf('prosthesis %d, chain %d', K.dof.prosthesis_active, K.dof.chain_active), false)];

    tol = 1e-12;
    p = tip_of(K, zeros(1, 5));
    r = [r, res('FK: neutral pose hangs straight down', norm(p - [0; 0; -(L.upper + L.fore + L.hand)]) < tol, '', false)];
    p = tip_of(K, [0 0 90 0 0]);
    r = [r, res('FK: elbow at 90 deg puts the forearm horizontal', norm(p - [L.fore + L.hand; 0; -L.upper]) < tol, '', false)];
    p = tip_of(K, [90 0 0 0 0]);
    r = [r, res('FK: shoulder flexion 90 deg puts the arm horizontal', norm(p - [L.upper + L.fore + L.hand; 0; 0]) < tol, '', false)];
    p = tip_of(K, [0 0 0 0 -90]);
    r = [r, res('FK: wrist flexion -90 deg swings the hand forward', norm(p - [L.hand; 0; -(L.upper + L.fore)]) < tol, '', false)];
    p1 = tip_of(K, [20 10 30 -40 0]);
    p2 = tip_of(K, [20 10 30 50 0]);
    r = [r, res('FK: wrist rotation does not move the fingertip (on the axis)', norm(p1 - p2) < tol, '', false)];

    lim = zeros(5, 2);
    for i = 1:5, lim(i, :) = K.joints(i).limits_deg; end
    r = [r, res('joint limits are ordered', all(lim(:, 1) <= lim(:, 2)), '', false)];

    q_true = lim(:, 1)' + 0.4 * (lim(:, 2) - lim(:, 1))';
    target = tip_of(K, q_true);
    [q, err_m, ok] = K.ik(target);
    inside = all(q >= lim(:, 1)' - 1e-9) && all(q <= lim(:, 2)' + 1e-9);
    r = [r, res('IK round trip reaches a reachable target within limits', ok && err_m < 1e-3 && inside, ...
        sprintf('error %.2e m', err_m), false)];

    W = K.workspace;
    r = [r, res('workspace reach is within the straight-arm length', W.max_reach_m <= W.straight_arm_m + 1e-9 && W.min_reach_m >= 0, '', false)];
    r = [r, res('workspace hull volume is positive', isfinite(W.hull_volume_m3) && W.hull_volume_m3 > 0, '', true)];
    r = [r, res('motion requirements are positive', all([K.motion.omega_rad_s] > 0) && all([K.motion.alpha_rad_s2] > 0), '', false)];
end

function r = group_dynamics(R)
    D = R.D;  cfg = R.cfg;  K = R.K;  r = [];
    G = 9.80665;
    c = cfg.arm.components;  m = [c.mass_kg];  x = [c.position_m];  Icm = [c.inertia_cm_kgm2];
    mp = D.opt.payload_kg;  xg = D.opt.grip_x_m;

    r = [r, res('total mass = arm + payload', abs(D.mass.total_kg - (sum(m) + mp)) < 1e-12, '', false)];
    d = (sum(m .* x) + mp * xg) / (sum(m) + mp);
    r = [r, res('total CoM = mass-weighted position', abs(D.mass.total_com_m - d) < 1e-12, '', false)];
    I_cm = sum(Icm + m .* (x - d) .^ 2) + mp * (xg - d) ^ 2;
    r = [r, res('inertia about the CoM follows the parallel-axis theorem', abs(D.mass.total_inertia_cm_kgm2 - I_cm) < 1e-9, '', false)];
    M = G * (sum(m .* x) + mp * xg);
    r = [r, res('static socket moment = sum m g x', abs(D.interface.moment_static_Nm - M) < 1e-9, '', false)];
    r = [r, res('static moment matches the Phase 1 peak moment (5 %)', ...
        abs(D.interface.moment_static_Nm - cfg.req.peak_moment_phase1_nm) <= 0.05 * cfg.req.peak_moment_phase1_nm, ...
        sprintf('%.3f vs %.3f N*m', D.interface.moment_static_Nm, cfg.req.peak_moment_phase1_nm), true)];
    r = [r, res('arm-alone budget flag agrees with Phase 1', ...
        logical(cfg.limits.ref_arm_alone_ok) == (D.mass.arm_alone_budget_ratio <= 1), ...
        sprintf('ratio %.2f', D.mass.arm_alone_budget_ratio), true)];

    cfg2 = cfg;  cfg2.design.dynamic_factor = 2 * D.opt.dynamic_factor;
    D2 = dynamics(cfg2, K, 'quiet');
    r = [r, res('pull force scales linearly with the dynamic factor', ...
        abs(D2.interface.pull_N - 2 * D.interface.pull_N) < 1e-9 * max(1, D.interface.pull_N) && ...
        D2.interface.moment_peak_Nm > D.interface.moment_peak_Nm, '', false)];

    J = D.joints;
    if isempty(J)
        r = [r, res('actuated wrist joints exist', false, 'no enabled prosthetic joint', true)];
    else
        bad = {};
        for k = 1:numel(J)
            N = J(k).gear_ratio;
            ok = abs(J(k).power_joint_W - J(k).torque_peak_Nm * J(k).omega_rad_s) < 1e-9 * max(1, J(k).power_joint_W) && ...
                 abs(N * J(k).omega_rad_s - D.opt.motor_speed_rad_s) < 1e-9 * D.opt.motor_speed_rad_s && ...
                 abs(J(k).motor_torque_Nm * N * D.opt.eta_gear - J(k).torque_peak_Nm) < 1e-9 * max(1, J(k).torque_peak_Nm) && ...
                 J(k).power_electrical_W >= J(k).power_joint_W - 1e-12 && J(k).heat_peak_W >= -1e-12;
            if ~ok, bad{end+1} = J(k).name; end %#ok<AGROW>
        end
        r = [r, res('joint power, gear ratio, motor torque and heat relations hold', isempty(bad), strjoin(bad, ', '), false)];
    end
    r = [r, res('grip power = force x closing speed', abs(D.grip.power_W - D.grip.force_N * D.grip.closing_speed_m_s) < 1e-12, '', false)];

    sec = D.sections;
    sh = [sec.shear_N];  bd = [sec.bending_Nm];  ax = [sec.axial_N];
    r = [r, res('section shear, bending and axial loads decrease towards the grip', ...
        all(diff(sh) <= 1e-12) && all(diff(bd) <= 1e-12) && all(diff(ax) <= 1e-12), '', false)];
    r = [r, res('no load beyond the grip point', abs(sh(end)) < 1e-12 && abs(bd(end)) < 1e-12, '', false)];
    r = [r, res('actuator heat average = duty x peak', ...
        abs(D.actuators.heat_average_W - D.opt.duty * D.actuators.heat_peak_W) < 1e-12, '', false)];
end

function r = group_structural(R)
    S = R.S;  D = R.D;  cfg = R.cfg;  r = [];
    G = 9.80665;  dsg = cfg.design;
    Do = S.geometry.tube_outer_diameter_m;  Lw = S.geometry.tube_length_m;  xg = S.geometry.grip_x_m;
    c = cfg.arm.components;  m = [c.mass_kg];  x = [c.position_m];
    df = D.opt.dynamic_factor;  mp = D.opt.payload_kg;
    idx = x > 0;
    Fp = [df * G * m(idx), df * G * mp];  ap = [x(idx), xg];

    bad_geo = {};  bad_str = {};  bad_sf = {};  bad_defl = {};  bad_mass = {};  bad_feas = {};
    for i = 1:numel(S.results)
        rs = S.results(i);  mt = cfg.materials(i);
        Di = rs.tube.Di_m;
        A = pi / 4 * (Do ^ 2 - Di ^ 2);
        I = pi / 64 * (Do ^ 4 - Di ^ 4);
        if abs(rs.tube.A_m2 - A) > 1e-12 || abs(rs.tube.I_m4 - I) > 1e-9 * I || Di <= 0 || rs.tube.t_m < dsg.min_wall_m - 1e-12
            bad_geo{end+1} = mt.name; %#ok<AGROW>
        end
        sb = S.loads.M0 * (Do / 2) / I;
        if abs(rs.stress_bending_Pa - sb) > 1e-9 * max(sb, 1), bad_str{end+1} = mt.name; end %#ok<AGROW>
        if rs.shaft.SF < dsg.sf_static - 1e-9 || rs.pin.SF < dsg.sf_static - 1e-9, bad_sf{end+1} = mt.name; end %#ok<AGROW>

        % deflection by numerical double integration of M/EI (clamped at the socket, rigid beyond the tube)
        xs = linspace(0, Lw, 20001);
        Mx = zeros(size(xs));
        for k = 1:numel(ap), Mx = Mx + Fp(k) * max(ap(k) - xs, 0); end
        theta = cumtrapz(xs, Mx / (mt.E_Pa * I));
        w = cumtrapz(xs, theta);
        tip = w(end) + theta(end) * (xg - Lw);
        if abs(rs.deflection_m - tip) > 1e-3 * max(abs(tip), 1e-12), bad_defl{end+1} = mt.name; end %#ok<AGROW>

        parts = rs.mass_tube_kg + rs.mass_shaft_kg + rs.mass_pin_kg + rs.socket.mass_kg;
        if abs(rs.mass_total_kg - parts) > 1e-12, bad_mass{end+1} = mt.name; end %#ok<AGROW>
        if rs.feasible && ~(rs.SF_static >= dsg.sf_static - 1e-9 && rs.SF_euler >= dsg.sf_buckling - 1e-9 && ...
                rs.SF_shell >= dsg.sf_buckling - 1e-9 && rs.deflection_m <= S.opt.defl_limit_m + 1e-12 && ...
                rs.twist_deg <= S.opt.twist_limit_deg + 1e-12)
            bad_feas{end+1} = mt.name; %#ok<AGROW>
        end
    end
    r = [r, res('tube area, inertia, wall and bore are consistent', isempty(bad_geo), strjoin(bad_geo, ', '), false)];
    r = [r, res('tube bending stress = M c / I', isempty(bad_str), strjoin(bad_str, ', '), false)];
    r = [r, res('shaft and pin meet the static safety factor', isempty(bad_sf), strjoin(bad_sf, ', '), false)];
    r = [r, res('tip deflection matches a numerical double integration', isempty(bad_defl), strjoin(bad_defl, ', '), false)];
    r = [r, res('total structural mass = sum of parts', isempty(bad_mass), strjoin(bad_mass, ', '), false)];
    r = [r, res('"feasible" tubes satisfy every criterion', isempty(bad_feas), strjoin(bad_feas, ', '), false)];
    r = [r, res('loads at the socket are at least the loads at the wrist', ...
        S.loads.M0 >= S.loads.Mw - 1e-12 && S.loads.V0 >= S.loads.Vw - 1e-12, '', false)];
    r = [r, res('at least one candidate is feasible', any([S.results.feasible]), '', true)];
end

function r = group_materials(R)
    Mt = R.Mt;  cfg = R.cfg;  r = [];
    n = numel(cfg.materials);
    w = Mt.weights;  fn = fieldnames(w);
    ws = 0;  for k = 1:numel(fn), ws = ws + w.(fn{k}); end
    r = [r, res('score weights sum to 1', abs(ws - 1) < 1e-12, '', false)];
    sc = [Mt.table.score];
    r = [r, res('scores are within 0..1', all(sc >= -1e-12) && all(sc <= 1 + 1e-12), '', false)];
    r = [r, res('ranking is a permutation of the candidates', isequal(sort(Mt.ranking), 1:n), '', false)];
    feas = [Mt.table.feasible];
    if isfinite(Mt.selected.index)
        r = [r, res('selected material is feasible and has the best score among feasible ones', ...
            feas(Mt.selected.index) && sc(Mt.selected.index) >= max(sc(feas)) - 1e-12, '', false)];
    else
        r = [r, res('a material was selected', false, 'no feasible material', true)];
    end
    r = [r, res('beam stiffness index = sqrt(E)/rho', ...
        abs(Mt.table(1).index_E_beam - sqrt(cfg.materials(1).E_Pa) / cfg.materials(1).rho) < 1e-9, '', false)];

    names = {Mt.table.name};
    iTi = find(contains(names, 'Ti-6Al-4V'), 1);
    if ~isempty(iTi)
        r = [r, res('rating words map to scores (Ti: excellent corrosion = 4, poor wear = 1)', ...
            Mt.table(iTi).corrosion_score == 4 && Mt.table(iTi).wear_score == 1, '', false)];
    end
    iAl = find(contains(names, 'Al 6061'), 1);
    if ~isempty(iAl)
        r = [r, res('rating words map to scores (Al 6061: good corrosion = 3, moderate wear = 2)', ...
            Mt.table(iAl).corrosion_score == 3 && Mt.table(iAl).wear_score == 2, '', false)];
    end
end

function r = group_thermal(R)
    Th = R.Th;  S = R.S;  cfg = R.cfg;  r = [];
    Qavg = Th.heat.actuators_avg_W;
    bad_en = {};  bad_q = {};  bad_prof = {};  bad_skin = {};
    n = numel(Th.results);
    Qc = zeros(1, n);  A = zeros(1, n);  k = zeros(1, n);
    for i = 1:n
        res_i = Th.results(i);  sc = res_i.scenario(1);
        nm = res_i.name;
        if abs(sc.theta_wrist_K * sc.G_total_W_K - Qavg) > 1e-9 * max(1, Qavg), bad_en{end+1} = nm; end %#ok<AGROW>
        if sc.Q_cond_to_socket_W < -1e-12 || sc.Q_cond_to_socket_W > Qavg + 1e-12, bad_q{end+1} = nm; end %#ok<AGROW>
        if any(diff(sc.profile_T_C) < -1e-12) || abs(sc.profile_T_C(end) - sc.T_wrist_C) > 1e-9, bad_prof{end+1} = nm; end %#ok<AGROW>
        Tskin = cfg.limits.skin_temp_in_socket_c + Th.limits.skin_K_per_W * res_i.Q_socket_W;
        if abs(res_i.T_skin_C - Tskin) > 1e-9, bad_skin{end+1} = nm; end %#ok<AGROW>
        Qc(i) = sc.Q_cond_to_socket_W;  A(i) = S.results(i).tube.A_m2;  k(i) = cfg.materials(i).k;
    end
    r = [r, res('wrist node energy balance: G x rise = average actuator heat', isempty(bad_en), strjoin(bad_en, ', '), false)];
    r = [r, res('heat conducted to the socket is between 0 and the wrist heat', isempty(bad_q), strjoin(bad_q, ', '), false)];
    r = [r, res('tube temperature profile rises towards the wrist and ends at the wrist temperature', isempty(bad_prof), strjoin(bad_prof, ', '), false)];
    r = [r, res('skin temperature = Phase 1 baseline + K/W x socket heat', isempty(bad_skin), strjoin(bad_skin, ', '), false)];

    ok = true;
    for i = 1:n
        for j = i + 1:n
            if abs(A(i) - A(j)) < 1e-12 && (k(i) - k(j)) * (Qc(i) - Qc(j)) < -1e-12, ok = false; end
        end
    end
    r = [r, res('higher conductivity conducts at least as much heat (same tube area)', ok, '', false)];
    r = [r, res('socket heat budget is respected by the electronics alone', Th.heat.electronics_W <= Th.limits.socket_heat_W, ...
        sprintf('%.2f W of %.2f W', Th.heat.electronics_W, Th.limits.socket_heat_W), true)];
    r = [r, res('at least one material passes the thermal checks', any([Th.results.pass]), '', true)];
end

function r = group_fatigue(R)
    F = R.F;  S = R.S;  cfg = R.cfg;  r = [];
    sf_req = cfg.design.sf_fatigue;  N_tot = F.cycles.total;
    n = numel(F.results);
    bad_sn = {};  bad_pt = {};  bad_d = {};  bad_miner = {};
    for i = 1:n
        fr = F.results(i);  cv = fr.curve;  nm = fr.name;
        if any(diff(fr.sn.sigma_Pa) > 1e-9), bad_sn{end+1} = nm; end %#ok<AGROW>
        if abs(cv.S1000 * (cv.Nf / 1e3) ^ cv.b - cv.Se) > 1e-6 * cv.Se, bad_pt{end+1} = nm; end %#ok<AGROW>
        for comp = {fr.shaft, fr.pin}
            q = comp{1};
            if q.d_required_m < q.d_m - 1e-12 || (q.SF < sf_req && q.SF * (q.d_required_m / q.d_m) ^ 3 < sf_req - 1e-9)
                bad_d{end+1} = nm; %#ok<AGROW>
            end
        end
        for comp = {fr.tube, fr.shaft, fr.pin}
            q = comp{1};
            if isfinite(q.life_cycles) && q.damage > 0 && abs(q.life_cycles * q.damage - N_tot) > 1e-9 * N_tot
                bad_miner{end+1} = nm; %#ok<AGROW>
            end
        end
    end
    r = [r, res('S-N curves never rise with the number of cycles', isempty(bad_sn), strjoin(bad_sn, ', '), false)];
    r = [r, res('S-N curves pass through the (N_f, corrected fatigue strength) point', isempty(bad_pt), strjoin(bad_pt, ', '), false)];
    r = [r, res('required diameters restore the fatigue safety factor (SF ~ d^3)', isempty(bad_d), strjoin(bad_d, ', '), false)];
    r = [r, res('Miner: life x damage = service cycles', isempty(bad_miner), strjoin(bad_miner, ', '), false)];

    F2 = fatigue(cfg, R.D, S, struct('spectrum', [1 1.5]), 'quiet');
    ok = true;
    for i = 1:n
        a = F.results(i);  b2 = F2.results(i);
        if isfinite(a.shaft.SF) && b2.shaft.SF > a.shaft.SF / 1.5 * (1 + 1e-9), ok = false; end
        if isfinite(a.pin.SF) && b2.pin.SF > a.pin.SF / 1.5 * (1 + 1e-9), ok = false; end
    end
    r = [r, res('a 50 % higher load lowers the safety factor by at least 1.5x', ok, '', false)];
    r = [r, res('series reliability = per-part reliability ^ parts', ...
        abs(F.reliability.system_series - F.reliability.target_per_component ^ F.reliability.n_components) < 1e-12, '', false)];
    r = [r, res('every material meets the fatigue safety factor as sized', all([F.results.feasible_as_sized]), ...
        'otherwise see Opt.design for the corrected diameters', true)];
end

function r = group_optimization(R)
    O = R.Opt;  cfg = R.cfg;  r = [];
    if ~O.feasible
        r = res('optimization found a design', false, 'no feasible combination (see Opt.warnings)', true);
        return
    end
    d = O.design;
    r = [r, res('structure mass = sum of parts', ...
        abs(d.mass_structure_kg - (d.mass_tube_kg + d.mass_shaft_kg + d.mass_pin_kg + d.mass_socket_kg)) < 1e-12, '', false)];
    r = [r, res('objective >= structure mass (penalty is not negative)', d.objective_kg >= d.mass_structure_kg - 1e-12, '', false)];
    r = [r, res('tube wall >= minimum wall and the bore is positive', ...
        d.tube_t_m >= cfg.design.min_wall_m - 1e-12 && d.tube_id_m > 0 && d.tube_od_m <= R.S.opt.D_out_m + 1e-12, '', false)];
    r = [r, res('shaft and pin are not smaller than the minimum diameter', ...
        d.shaft_d_m >= R.S.opt.min_shaft_d_m - 1e-12 && d.pin_d_m >= R.S.opt.min_shaft_d_m - 1e-12, '', false)];

    a = O.actuators;
    stages_ok = all(arrayfun(@(q) q.stages == max(0, ceil(log(q.N) / log(O.opt.stage_ratio_max) - 1e-9)), a));
    r = [r, res('actuators: ratio >= 1, motor speed within the limit, stage count consistent', ...
        all([a.N] >= 1) && all([a.motor_speed_rad_s] <= O.opt.motor_speed_max_rad_s * (1 + 1e-9) | [a.N] <= 1 + 1e-9) && stages_ok, '', false)];
    r = [r, res('actuator mass is positive', all([a.mass_kg] > 0), '', false)];

    m = O.mass;
    mp = R.D.opt.payload_kg;  xg = R.D.opt.grip_x_m;  df = R.D.opt.dynamic_factor;  alpha = R.K.swing.alpha_rad_s2;
    r = [r, res('mass roll-up and budget total are consistent', ...
        abs(m.total_kg - sum(m.kg)) < 1e-12 && abs(O.budget.optimized.m_total_kg - (m.total_kg + mp)) < 1e-12, '', false)];
    r = [r, res('budget pass flag agrees with an independent calculation', ...
        O.budget.optimized.pass == budget_pass(cfg, m.kg, m.x_m, mp, xg, df, alpha), '', false)];

    ih = find(strcmp(m.names, 'hand'), 1);
    if isfinite(O.budget.max_hand_mass_kg)
        m2 = m.kg;  m2(ih) = O.budget.max_hand_mass_kg;
        ok = budget_pass(cfg, m2, m.x_m, mp, xg, df, alpha);
        if O.budget.max_hand_mass_kg + 0.005 <= 1.0
            m3 = m.kg;  m3(ih) = O.budget.max_hand_mass_kg + 0.005;
            ok = ok && ~budget_pass(cfg, m3, m.x_m, mp, xg, df, alpha);
        end
        r = [r, res('largest hand mass is the boundary of the budget', ok, '', false)];
    else
        r = [r, res('a hand mass fits the budget with the required payload', false, ...
            'no hand mass fits: revisit payload or attachment in Phase 1', true)];
    end

    o1 = struct('n_od', 3);
    o2 = struct('n_od', 3, 'motor_speed_max_rad_s', 2 * O.opt.motor_speed_max_rad_s);
    O1 = optimization(cfg, R.K, R.D, R.S, R.Mt, R.Th, R.F, o1, 'quiet');
    O2 = optimization(cfg, R.K, R.D, R.S, R.Mt, R.Th, R.F, o2, 'quiet');
    r = [r, res('a higher motor speed limit never increases the actuator mass', ...
        sum([O2.actuators.mass_kg]) <= sum([O1.actuators.mass_kg]) + 1e-12, '', false)];
    r = [r, res('optimised arm fits the Phase 1 soft-tissue budget', O.budget.optimized.pass, ...
        sprintf('mass x%.2f, moment x%.2f', O.budget.optimized.mass_ratio, O.budget.optimized.moment_ratio), true)];
    r = [r, res('wrist unit fits the available length', O.packaging.fits_length, '', true)];
end

function r = group_pipeline(R)
    r = [];
    mods = {'cfg', 'K', 'D', 'S', 'Mt', 'Th', 'F', 'Opt', 'summary', 'timing', 'warnings'};
    r = [r, res('main returns every module result', all(isfield(R, mods)), strjoin(mods(~isfield(R, mods)), ', '), false)];
    wf = fieldnames(R.warnings);
    ok = true;  nW = 0;
    for k = 1:numel(wf)
        w = R.warnings.(wf{k});
        ok = ok && iscell(w) && all(cellfun(@ischar, w));
        nW = nW + numel(w);
    end
    r = [r, res('module warnings are cell arrays of text', ok, '', false)];
    r = [r, res('summary warning count matches the modules', R.summary.n_warnings == nW, '', false)];
    r = [r, res('summary verdict is set', ~isempty(R.summary.verdict), R.summary.verdict, false)];
end