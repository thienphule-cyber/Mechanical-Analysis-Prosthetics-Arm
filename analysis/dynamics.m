function D = dynamics(cfg, K, varargin)
% DYNAMICS  Mass properties, loads, torque and power of the prosthetic arm.
%
%   D = dynamics(cfg, K)                 K from kinematics(cfg)
%   D = dynamics(cfg, K, opt)            opt = struct overriding any field of D.opt (see section 0)
%   D = dynamics(cfg, K, 'quiet')
%
% Conventions (same as Phase 1): positions are measured from the socket centre, positive distal.
% Worst cases: arm horizontal for bending moment and shear, arm hanging for axial pull.
%
% Main outputs
%   D.mass        arm and payload mass, centre of mass, inertia about the socket and about the CoM
%   D.interface   pull force and moment at the socket vs the Phase 1 budgets (utilisation, allowed payload)
%   D.joints      torque, power, gear ratio, motor torque and electrical power per wrist joint
%   D.grip        grip force, closing speed, power
%   D.actuators   totals (peak electrical power, average heat)
%   D.sections    shear, bending, axial and torsion loads at stations along the arm (input to structural.m)
%   D.warnings

    quiet = any(cellfun(@(a) ischar(a) && strcmpi(a, 'quiet'), varargin));
    ovr = struct();
    for i = 1:numel(varargin)
        if isstruct(varargin{i}), ovr = varargin{i}; end
    end
    G = 9.80665;                                        % m/s^2
    b = cfg.bio;
    W = {};

    %% 0. Options (PLACEHOLDERS unless noted: confirm with the designer)
    opt.payload_kg        = cfg.req.payload_max_kg;           % from Phase 1
    opt.grip_x_m          = b.scenario_grip_position_m;       % from Phase 1
    opt.wrist_x_m         = NaN;                              % NaN = position of 'wrist_rotator' component
    opt.payload_offset_m  = 0.03;                             % payload centre off the forearm axis
    opt.hand_radius_m     = b.anthropometry_hand_breadth_m / 2;   % hand modelled as a solid cylinder
    opt.motor_speed_rad_s = 6000 * 2 * pi / 60;               % motor shaft speed at peak joint speed
    opt.eta_gear          = 0.7;                              % transmission efficiency
    opt.eta_motor         = 0.8;                              % motor efficiency at the peak point
    opt.duty              = 0.10;                             % fraction of time at peak power (heat estimate)
    opt.dynamic_factor    = cfg.design.dynamic_factor;        % applied to static loads (Phase 1 uses 1.0)
    f = fieldnames(ovr);
    for i = 1:numel(f), opt.(f{i}) = ovr.(f{i}); end
    D.opt = opt;
    df = opt.dynamic_factor;

    %% 1. Mass properties
    c   = cfg.arm.components;
    nm  = {c.name};
    m   = [c.mass_kg];
    x   = [c.position_m];
    Icm = [c.inertia_cm_kgm2];
    iw = find(strcmp(nm, 'wrist_rotator'), 1);
    ih = find(strcmp(nm, 'hand'), 1);
    if isempty(iw) || isempty(ih)
        error('dynamics:missingComponent', 'Reference arm needs components named "wrist_rotator" and "hand".');
    end
    xw = opt.wrist_x_m;  if isnan(xw), xw = x(iw); end
    xg = opt.grip_x_m;
    mp = opt.payload_kg;

    m_arm   = sum(m);
    com_arm = sum(m .* x) / m_arm;
    I_arm_s = sum(Icm + m .* x .^ 2);                   % about the socket centre, no payload
    m_tot   = m_arm + mp;
    com_tot = (sum(m .* x) + mp * xg) / m_tot;
    I_tot_s = I_arm_s + mp * xg ^ 2;
    I_tot_cm = I_tot_s - m_tot * com_tot ^ 2;

    D.mass.components   = nm;
    D.mass.arm_kg       = m_arm;       D.mass.arm_com_m = com_arm;   D.mass.arm_inertia_socket_kgm2 = I_arm_s;
    D.mass.total_kg     = m_tot;       D.mass.total_com_m = com_tot;
    D.mass.total_inertia_socket_kgm2 = I_tot_s;
    D.mass.total_inertia_cm_kgm2     = I_tot_cm;
    D.mass.budget_kg    = cfg.limits.max_total_mass_at_com(com_tot);
    D.mass.budget_ratio = m_tot / D.mass.budget_kg;
    D.mass.arm_alone_budget_kg    = cfg.limits.max_total_mass_at_com(com_arm);
    D.mass.arm_alone_budget_ratio = m_arm / D.mass.arm_alone_budget_kg;

    %% 2. Interface loads at the socket vs the Phase 1 budgets
    alpha_sw = K.swing.alpha_rad_s2;
    W_tot    = m_tot * G;
    M_static = G * (sum(m .* x) + mp * xg);             % arm horizontal
    M_peak   = df * M_static + I_tot_s * alpha_sw;
    F_pull   = df * W_tot;                              % arm hanging, tension at the interface

    D.interface.pull_N          = F_pull;
    D.interface.pull_limit_N    = cfg.limits.pull_max_n;
    D.interface.pull_ratio      = F_pull / cfg.limits.pull_max_n;
    D.interface.moment_static_Nm = M_static;
    D.interface.moment_peak_Nm  = M_peak;
    D.interface.moment_limit_Nm = cfg.limits.moment_max_nm;
    D.interface.moment_ratio    = M_peak / cfg.limits.moment_max_nm;
    D.interface.phase1_peak_moment_Nm = cfg.req.peak_moment_phase1_nm;      % check: equals M_static
    D.interface.phase1_peak_pull_N    = cfg.req.peak_pull_phase1_n;
    % largest payload that keeps the moment within the budget
    num = cfg.limits.moment_max_nm - df * G * sum(m .* x) - I_arm_s * alpha_sw;
    den = df * G * xg + xg ^ 2 * alpha_sw;
    D.interface.payload_allowed_by_moment_kg = max(0, num / den);
    D.interface.pass = D.interface.pull_ratio <= 1 && D.interface.moment_ratio <= 1 && D.mass.budget_ratio <= 1;

    %% 3. Wrist joint loads, torque and power
    r   = opt.hand_radius_m;
    Lh  = b.anthropometry_hand_length_m;
    mh  = m(ih);
    lh  = x(ih) - xw;                                   % hand CoM lever from the wrist
    lp  = xg - xw;                                      % payload lever from the wrist
    Icm_h = Icm(ih);
    if Icm_h <= 0
        Icm_h = mh * (3 * r ^ 2 + Lh ^ 2) / 12;         % solid cylinder about a transverse axis (rough)
        W{end+1} = 'Hand inertia is 0 in Phase 1: estimated as a solid cylinder (hand breadth and length).';
    end
    I_flex = Icm_h + mh * lh ^ 2 + mp * lp ^ 2;         % about the wrist flexion axis
    I_rot  = 0.5 * mh * r ^ 2 + mp * opt.payload_offset_m ^ 2;   % about the forearm axis
    tau_flex_static = G * (mh * lh + mp * lp);          % forearm horizontal
    tau_rot_static  = G * mp * opt.payload_offset_m;    % payload centre off-axis

    J = [];
    for k = 1:numel(K.motion)
        switch K.motion(k).name
            case 'wrist_flexion',  I = I_flex;  ts = tau_flex_static;
            case 'wrist_rotation', I = I_rot;   ts = tau_rot_static;
            otherwise, continue
        end
        w = K.motion(k).omega_rad_s;   a = K.motion(k).alpha_rad_s2;
        tau_dyn  = I * a;
        tau_peak = df * ts + tau_dyn;                   % static and inertial peaks assumed simultaneous
        P_joint  = tau_peak * w;
        N        = opt.motor_speed_rad_s / w;           % reduction ratio
        P_shaft  = P_joint / opt.eta_gear;
        P_elec   = P_shaft / opt.eta_motor;
        row.name = K.motion(k).name;
        row.inertia_kgm2 = I;
        row.torque_static_Nm = ts;
        row.torque_inertial_Nm = tau_dyn;
        row.torque_peak_Nm = tau_peak;
        row.omega_rad_s = w;
        row.alpha_rad_s2 = a;
        row.power_joint_W = P_joint;
        row.gear_ratio = N;
        row.motor_torque_Nm = tau_peak / (N * opt.eta_gear);
        row.power_electrical_W = P_elec;
        row.heat_peak_W = P_elec - P_joint;
        J = [J, row]; %#ok<AGROW>
    end
    D.joints = J;

    %% 4. Grip
    F_grip  = cfg.req.grip_force_required_n;
    v_close = cfg.req.grip_aperture_m / cfg.req.grip_close_time_s;     % one moving jaw travels the full aperture
    D.grip.force_N          = F_grip;
    D.grip.actuator_force_N = F_grip / opt.eta_gear;
    D.grip.closing_speed_m_s = v_close;
    D.grip.power_W          = F_grip * v_close;
    D.grip.power_electrical_W = D.grip.power_W / (opt.eta_gear * opt.eta_motor);
    D.grip.heat_peak_W      = D.grip.power_electrical_W - D.grip.power_W;

    %% 5. Actuator totals
    if isempty(J), Pe = 0; Hp = 0; else, Pe = sum([J.power_electrical_W]); Hp = sum([J.heat_peak_W]); end
    D.actuators.peak_electrical_W = Pe + D.grip.power_electrical_W;
    D.actuators.heat_peak_W       = Hp + D.grip.heat_peak_W;
    D.actuators.heat_average_W    = opt.duty * D.actuators.heat_peak_W;
    D.actuators.socket_heat_limit_W = cfg.limits.socket_heat_max_w;

    %% 6. Section loads (input to structural.m): shear, bending, axial, torsion
    st_x    = [0, xw, xg];
    st_name = {'socket_interface', 'wrist', 'grip_point'};
    if isempty(J), T_rot = 0; else, T_rot = J(strcmp({J.name}, 'wrist_rotation')).torque_peak_Nm; end
    S = [];
    for k = 1:numel(st_x)
        s  = st_x(k);
        d  = x > s;                                     % arm components distal to the section
        pd = double(xg > s);                            % payload distal to the section
        md = sum(m(d)) + pd * mp;
        Mg = G * (sum(m(d) .* (x(d) - s)) + pd * mp * (xg - s));
        Mi = alpha_sw * (sum(m(d) .* x(d) .* (x(d) - s)) + pd * mp * xg * (xg - s));
        Vi = alpha_sw * (sum(m(d) .* x(d)) + pd * mp * xg);
        sec.name = st_name{k};
        sec.x_m = s;
        sec.distal_mass_kg = md;
        sec.shear_N = df * G * md + Vi;                 % arm horizontal
        sec.bending_Nm = df * Mg + Mi;                  % arm horizontal
        sec.axial_N = df * G * md;                      % arm hanging
        sec.torsion_Nm = T_rot * double(s < xg);        % wrist rotation torque reacted along the forearm
        S = [S, sec]; %#ok<AGROW>
    end
    D.sections = S;

    %% 7. Warnings
    if D.mass.budget_ratio > 1
        W{end+1} = sprintf('Total mass %.2f kg is %.2fx the soft-tissue mass budget (%.2f kg at CoM %.0f mm).', ...
            m_tot, D.mass.budget_ratio, D.mass.budget_kg, 1000 * com_tot);
    end
    if D.mass.arm_alone_budget_ratio > 1
        W{end+1} = sprintf('The arm alone (%.2f kg) exceeds the mass budget (%.2f kg) before any payload.', ...
            m_arm, D.mass.arm_alone_budget_kg);
    end
    if D.interface.moment_ratio > 1
        W{end+1} = sprintf('Peak moment %.2f N*m exceeds the budget %.2f N*m; allowed payload %.2f kg.', ...
            M_peak, cfg.limits.moment_max_nm, D.interface.payload_allowed_by_moment_kg);
    end
    if D.interface.pull_ratio > 1
        W{end+1} = sprintf('Pull force %.1f N exceeds the budget %.1f N.', F_pull, cfg.limits.pull_max_n);
    end
    if abs(M_static - cfg.req.peak_moment_phase1_nm) > 0.05 * cfg.req.peak_moment_phase1_nm
        W{end+1} = 'Static moment differs from the Phase 1 peak moment by more than 5 %: check payload and positions.';
    end
    if D.actuators.heat_average_W > cfg.limits.socket_heat_max_w
        W{end+1} = sprintf(['Average actuator heat %.2f W is above the socket heat budget %.2f W: keep actuators ' ...
            'out of the socket or reduce duty.'], D.actuators.heat_average_W, cfg.limits.socket_heat_max_w);
    end
    D.warnings = W;

    %% 8. Console summary
    if ~quiet
        fprintf('[dynamics] arm %.3f kg (CoM %.0f mm), total %.3f kg (CoM %.0f mm), budget %.3f kg (x%.2f)\n', ...
            m_arm, 1000 * com_arm, m_tot, 1000 * com_tot, D.mass.budget_kg, D.mass.budget_ratio);
        fprintf('[dynamics] socket moment: static %.3f (Phase 1: %.3f), peak %.3f, limit %.3f N*m (x%.2f)\n', ...
            M_static, cfg.req.peak_moment_phase1_nm, M_peak, cfg.limits.moment_max_nm, D.interface.moment_ratio);
        fprintf('[dynamics] socket pull: %.1f N, limit %.1f N (x%.2f)\n', F_pull, cfg.limits.pull_max_n, D.interface.pull_ratio);
        for k = 1:numel(J)
            fprintf('  %-15s tau_peak %.3f N*m  omega %.2f rad/s  P %.2f W  gear %.0f:1  motor %.4f N*m  Pel %.2f W\n', ...
                J(k).name, J(k).torque_peak_Nm, J(k).omega_rad_s, J(k).power_joint_W, J(k).gear_ratio, ...
                J(k).motor_torque_Nm, J(k).power_electrical_W);
        end
        fprintf('  %-15s F %.1f N  v %.3f m/s  P %.2f W\n', 'grip', F_grip, v_close, D.grip.power_W);
        fprintf('[dynamics] peak electrical %.1f W, average heat %.2f W (socket limit %.2f W)\n', ...
            D.actuators.peak_electrical_W, D.actuators.heat_average_W, cfg.limits.socket_heat_max_w);
        for i = 1:numel(W), fprintf('  warning: %s\n', W{i}); end
    end
end