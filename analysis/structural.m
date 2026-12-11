function S = structural(cfg, D, varargin)
% STRUCTURAL  Stress, strain, deformation, bending, torsion, shear and buckling checks, with sizing,
%             for every candidate material in cfg.materials.
%
%   S = structural(cfg, D)               D from dynamics(cfg, K)
%   S = structural(cfg, D, opt)          opt = struct overriding any field of S.opt (see section 0)
%   S = structural(cfg, D, 'quiet')
%
% Components sized (all values are PRELIMINARY, input to CAD, not a final design):
%   1. Forearm tube     load-bearing tube between the socket centre and the wrist axis (outer diameter fixed by
%                       anatomy, wall thickness solved). Checks: bending + torsion + shear (von Mises), Euler
%                       buckling, local shell buckling, tip deflection, twist, minimum wall.
%   2. Wrist rotation shaft  solid shaft, bending + torque (von Mises), diameter solved.
%   3. Wrist flexion pin     solid pin, bending + torque + double shear, diameter solved.
%   4. Socket shell     thin-wall hoop stress from interface pressure, minimum wall.
%
% Load source: D.sections (arm horizontal for bending and shear, arm hanging for axial), already including the
% dynamic factor and the Phase 1 swing acceleration.
%
% Main outputs
%   S.opt, S.loads, S.geometry
%   S.results(i)  one entry per material: wall thickness, governing criterion, safety factors, stress, strain,
%                 deflection, twist, shaft/pin/socket sizes, masses, feasibility
%   S.warnings

    quiet = any(cellfun(@(a) ischar(a) && strcmpi(a, 'quiet'), varargin));
    ovr = struct();
    for i = 1:numel(varargin)
        if isstruct(varargin{i}), ovr = varargin{i}; end
    end
    b   = cfg.bio;
    dsg = cfg.design;
    G   = 9.80665;
    W   = {};

    %% 0. Options (PLACEHOLDERS: confirm with the designer)
    opt.cover_m          = 0.004;     % cosmetic cover on each side, reduces the usable tube outer diameter
    opt.D_out_m          = b.anthropometry_wrist_diameter_m - 2 * opt.cover_m;   % tube OD limited by the wrist
    opt.Kt               = 2.0;       % stress concentration factor applied to all stresses (holes, shoulders)
    opt.push_force_N     = 50;        % axial compression when the user pushes on a surface (Phase 1 has 0)
    opt.K_euler          = 2.0;       % effective length factor, fixed-free column
    opt.shell_knockdown  = 0.4;       % knockdown factor on classical thin-cylinder buckling stress
    opt.defl_limit_m     = 0.002;     % allowed deflection at the grip point
    opt.twist_limit_deg  = 1.0;       % allowed twist of the tube under wrist rotation torque
    opt.shaft_length_m   = 0.06;      % wrist rotation shaft length (mass estimate)
    opt.pin_span_m       = 0.8 * b.anthropometry_wrist_diameter_m;   % wrist flexion pin span (two supports)
    opt.min_shaft_d_m    = 3e-3;      % smallest shaft/pin diameter that can be made
    opt.d_step_m         = 0.5e-3;    % diameters rounded up to this step
    opt.t_step_m         = 0.1e-3;    % wall thickness search step
    opt.nu_default       = 0.35;      % Poisson ratio used when a material has none (NaN)
    opt.socket_pressure_pa = cfg.limits.pressure_max_pa;       % worst-case interface pressure (guideline)
    f = fieldnames(ovr);
    for i = 1:numel(f), opt.(f{i}) = ovr.(f{i}); end
    if ~isfield(ovr, 'D_out_m')
        opt.D_out_m = b.anthropometry_wrist_diameter_m - 2 * opt.cover_m;
    end
    S.opt = opt;

    %% 1. Loads from dynamics
    sec = D.sections;
    sn  = {sec.name};
    s0  = sec(strcmp(sn, 'socket_interface'));
    sw  = sec(strcmp(sn, 'wrist'));
    if isempty(D.joints), jn = {}; else, jn = {D.joints.name}; end
    iF  = find(strcmp(jn, 'wrist_flexion'), 1);
    T_flex = 0;
    if ~isempty(iF), T_flex = D.joints(iF).torque_peak_Nm; end

    S.loads.M0 = s0.bending_Nm;  S.loads.V0 = s0.shear_N;  S.loads.T0 = s0.torsion_Nm;   % socket interface
    S.loads.Mw = sw.bending_Nm;  S.loads.Vw = sw.shear_N;  S.loads.Tw = sw.torsion_Nm;   % wrist section
    S.loads.T_flex = T_flex;
    M0 = S.loads.M0;  V0 = S.loads.V0;  T0 = S.loads.T0;
    Mw = S.loads.Mw;  Vw = S.loads.Vw;  Tw = S.loads.Tw;

    % point loads for the deflection model (arm horizontal, socket at x = 0 carries no deflection)
    c  = cfg.arm.components;
    nm = {c.name};  m = [c.mass_kg];  x = [c.position_m];
    df = D.opt.dynamic_factor;  mp = D.opt.payload_kg;  xg = D.opt.grip_x_m;
    idx = x > 0;
    Fpt = [df * G * m(idx), df * G * mp];
    apt = [x(idx), xg];
    Lw  = sw.x_m;                                       % tube length: socket centre to wrist axis
    if Lw <= 0, error('structural:badGeometry', 'Wrist position must be distal to the socket centre.'); end
    isock = find(strcmp(nm, 'socket_shell'), 1);
    ref_socket_kg = NaN;  if ~isempty(isock), ref_socket_kg = m(isock); end
    defl_unit = tip_deflection(apt, Fpt, Lw, xg);       % tip deflection times EI (EI = 1 N*m^2)

    S.geometry.tube_outer_diameter_m = opt.D_out_m;
    S.geometry.tube_length_m = Lw;
    S.geometry.grip_x_m = xg;
    S.geometry.socket_inner_radius_m = b.interface_socket_inner_radius_m;
    S.geometry.socket_length_m = b.limb_length_m;

    %% 2. Size every candidate material
    crit = {'min_wall', 'strength', 'euler_buckling', 'shell_buckling', 'deflection', 'twist'};
    mats = cfg.materials;
    for i = 1:numel(mats)
        mt  = mats(i);
        E   = mt.E_Pa;  rho = mt.rho;  sy = mt.sigma_y_Pa;
        nu  = mt.nu;
        if isnan(nu)
            nu = opt.nu_default;
            W{end+1} = sprintf('%s: Poisson ratio missing, using %.2f.', mt.name, nu); %#ok<AGROW>
        end
        Gs = E / (2 * (1 + nu));                        % shear modulus

        % ---- 2a. forearm tube, wall thickness search ----
        Do = opt.D_out_m;
        t  = (dsg.min_wall_m : opt.t_step_m : Do / 2 - 0.5e-3)';
        Di = Do - 2 * t;
        A  = pi / 4 * (Do ^ 2 - Di .^ 2);
        I  = pi / 64 * (Do ^ 4 - Di .^ 4);
        Jp = 2 * I;
        rc = Do / 2;

        sb  = M0 * rc ./ I;                             % bending stress at the outer fibre
        tT  = T0 * rc ./ Jp;                            % torsion shear at the outer fibre
        tV  = 2 * V0 ./ A;                              % peak transverse shear (thin tube), at the neutral axis
        vm1 = sqrt(sb .^ 2 + 3 * tT .^ 2);              % outer fibre: bending + torsion
        vm2 = sqrt(3) * (tT + tV);                      % neutral axis: torsion + transverse shear
        sig_nom = max(vm1, vm2);
        SF_static = sy ./ (opt.Kt * sig_nom);

        Pcr = pi ^ 2 * E * I / (opt.K_euler * Lw) ^ 2;  % Euler buckling load
        SF_euler = Pcr / opt.push_force_N;

        Rm = (Do - t) / 2;                              % mean radius
        sig_cr = opt.shell_knockdown * 0.605 * E * t ./ Rm;   % local (shell) buckling stress
        SF_shell = sig_cr ./ (sb + opt.push_force_N ./ A);

        defl  = defl_unit ./ (E * I);                   % grip-point deflection
        twist = rad2deg(T0 * Lw ./ (Gs * Jp));          % twist over the tube length

        ok = [true(size(t)), SF_static >= dsg.sf_static, SF_euler >= dsg.sf_buckling, ...
              SF_shell >= dsg.sf_buckling, defl <= opt.defl_limit_m, twist <= opt.twist_limit_deg];
        t_first = inf(1, numel(crit));
        for j = 1:numel(crit)
            k = find(ok(:, j), 1);
            if ~isempty(k), t_first(j) = t(k); end
        end
        t_first(1) = dsg.min_wall_m;
        kAll = find(all(ok, 2), 1);
        feasible = ~isempty(kAll);
        if ~feasible
            kAll = numel(t);
            W{end+1} = sprintf('%s: no wall thickness up to %.1f mm satisfies all tube checks.', mt.name, 1000 * t(end)); %#ok<AGROW>
        end
        [~, jg] = max(t_first);
        if all(isinf(t_first(2:end))), jg = find(isinf(t_first), 1); end

        % ---- 2b. wrist rotation shaft (bending + torque at the wrist section) ----
        Msh = Mw;  Tsh = Tw;
        d_sh = (32 * opt.Kt * dsg.sf_static * sqrt(Msh ^ 2 + 0.75 * Tsh ^ 2) / (pi * sy)) ^ (1 / 3);
        d_sh = round_up(max(d_sh, opt.min_shaft_d_m), opt.d_step_m);
        sig_sh = 32 / (pi * d_sh ^ 3) * sqrt(Msh ^ 2 + 0.75 * Tsh ^ 2);
        SF_shaft = sy / (opt.Kt * sig_sh);

        % ---- 2c. wrist flexion pin (bending at mid-span + torque + double shear) ----
        Mp = Vw * opt.pin_span_m / 4;
        d_bt = (32 * opt.Kt * dsg.sf_static * sqrt(Mp ^ 2 + 0.75 * T_flex ^ 2) / (pi * sy)) ^ (1 / 3);
        d_sh2 = sqrt(4 * (Vw * opt.Kt * dsg.sf_static / (2 * 0.577 * sy)) / pi);   % double shear
        d_pin = round_up(max([d_bt, d_sh2, opt.min_shaft_d_m]), opt.d_step_m);
        sig_pin = 32 / (pi * d_pin ^ 3) * sqrt(Mp ^ 2 + 0.75 * T_flex ^ 2);
        SF_pin = sy / (opt.Kt * sig_pin);

        % ---- 2d. socket shell (hoop stress from interface pressure) ----
        ri = b.interface_socket_inner_radius_m;
        t_hoop = dsg.sf_static * opt.socket_pressure_pa * ri / sy;
        t_sock = round_up(max(t_hoop, dsg.min_wall_m), opt.t_step_m);
        m_sock = rho * 2 * pi * ri * b.limb_length_m * t_sock;

        % ---- masses ----
        m_tube  = rho * A(kAll) * Lw;
        m_shaft = rho * pi / 4 * d_sh ^ 2 * opt.shaft_length_m;
        m_pin   = rho * pi / 4 * d_pin ^ 2 * opt.pin_span_m;

        r.name = mt.name;
        r.process = mt.process;
        r.feasible = feasible;
        r.tube.t_m = t(kAll);
        r.tube.Di_m = Di(kAll);
        r.tube.A_m2 = A(kAll);
        r.tube.I_m4 = I(kAll);
        r.tube.governing = crit{jg};
        r.tube.t_by_criterion_m = t_first;
        r.tube.criteria = crit;
        r.SF_static = SF_static(kAll);
        r.SF_euler = SF_euler(kAll);
        r.SF_shell = SF_shell(kAll);
        r.stress_vm_Pa = opt.Kt * sig_nom(kAll);
        r.stress_bending_Pa = sb(kAll);
        r.stress_torsion_Pa = tT(kAll);
        r.stress_shear_Pa = tV(kAll);
        r.strain_max = sig_nom(kAll) / E;
        r.deflection_m = defl(kAll);
        r.twist_deg = twist(kAll);
        r.shaft.d_m = d_sh;   r.shaft.SF = SF_shaft;
        r.pin.d_m = d_pin;    r.pin.SF = SF_pin;
        r.socket.t_m = t_sock;  r.socket.t_hoop_required_m = t_hoop;  r.socket.mass_kg = m_sock;
        r.socket.mass_vs_reference = m_sock / ref_socket_kg;
        r.mass_tube_kg = m_tube;  r.mass_shaft_kg = m_shaft;  r.mass_pin_kg = m_pin;
        r.mass_total_kg = m_tube + m_shaft + m_pin + m_sock;
        S.results(i) = r;
    end

    %% 3. Warnings
    for i = 1:numel(S.results)
        r = S.results(i);
        if strcmp(r.tube.governing, 'min_wall')
            W{end+1} = sprintf('%s: the minimum wall (%.1f mm) governs, the loads are low: strength is not the sizing driver.', ...
                r.name, 1000 * r.tube.t_m); %#ok<AGROW>
        end
        if min([r.SF_static, r.shaft.SF, r.pin.SF]) < cfg.design.sf_static
            W{end+1} = sprintf('%s: a safety factor is below the required %.1f.', r.name, cfg.design.sf_static); %#ok<AGROW>
        end
    end
    W{end+1} = sprintf(['Compression %.0f N, Kt %.1f, knockdown %.2f, deflection %.1f mm and twist %.1f deg limits are ' ...
        'placeholders; hand, fingers and fasteners are not sized here.'], opt.push_force_N, opt.Kt, opt.shell_knockdown, ...
        1000 * opt.defl_limit_m, opt.twist_limit_deg);
    S.warnings = W;

    %% 4. Console summary
    if ~quiet
        fprintf('[structural] tube OD %.1f mm x %.0f mm, loads at socket: M %.2f N*m, V %.1f N, T %.3f N*m\n', ...
            1000 * opt.D_out_m, 1000 * Lw, M0, V0, T0);
        for i = 1:numel(S.results)
            r = S.results(i);
            fprintf('  %-30s t %.1f mm (%s)  SF %.1f  defl %.3f mm  shaft %.1f mm  pin %.1f mm  socket %.1f mm  mass %.0f g%s\n', ...
                r.name, 1000 * r.tube.t_m, r.tube.governing, r.SF_static, 1000 * r.deflection_m, 1000 * r.shaft.d_m, ...
                1000 * r.pin.d_m, 1000 * r.socket.t_m, 1000 * r.mass_total_kg, ternary(r.feasible, '', '  NOT FEASIBLE'));
        end
        for i = 1:numel(W), fprintf('  warning: %s\n', W{i}); end
    end
end

%% =============================== local functions ===============================
function out = ternary(c, a, b)
    if c, out = a; else, out = b; end
end

function v = round_up(v, step)
    v = ceil(v / step - 1e-9) * step;
end

function d = tip_deflection(a, F, Lw, xtip)
% Deflection at xtip of a cantilever tube of length Lw (EI = 1), point loads F at positions a.
% Beyond Lw the structure is treated as rigid (hand), so loads there act as force + moment at Lw.
    d_end = 0;  th_end = 0;
    for k = 1:numel(a)
        if a(k) <= Lw
            d_end  = d_end  + F(k) * a(k) ^ 2 * (3 * Lw - a(k)) / 6;
            th_end = th_end + F(k) * a(k) ^ 2 / 2;
        else
            d_end  = d_end  + F(k) * Lw ^ 2 * (3 * a(k) - Lw) / 6;
            th_end = th_end + F(k) * Lw * (2 * a(k) - Lw) / 2;
        end
    end
    d = d_end + th_end * (xtip - Lw);
end