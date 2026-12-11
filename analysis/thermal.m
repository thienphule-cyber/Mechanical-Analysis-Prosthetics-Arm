function Th = thermal(cfg, D, S, varargin)
% THERMAL  Heat generation, conduction, convection, radiation and temperature distribution of the arm.
%
%   Th = thermal(cfg, D, S)              D from dynamics(), S from structural()
%   Th = thermal(cfg, D, S, opt)         opt = struct overriding any field of Th.opt (see section 0)
%   Th = thermal(cfg, D, S, 'quiet')
%
% Model (steady state, linear, per candidate material):
%   Heat sources   actuator losses at the wrist/hand module (average = duty * peak, from dynamics.m) and
%                  electronics/battery losses inside the socket.
%   Wrist node     the wrist/hand housing loses heat by convection + radiation (conductance G_conv) and by
%                  conduction along the forearm tube (fin with convection + radiation) towards the socket.
%   Fin equation   temperature rise along the tube: theta(s) = theta_w * sinh(m*s) / sinh(m*L),
%                  s = 0 at the socket centre, s = L at the wrist. Socket end = baseline (superposition).
%   Socket         heat reaching the socket (electronics + conduction) is compared with the Phase 1 heat
%                  budget; the skin temperature uses the Phase 1 sensitivity (skin limit margin / heat budget).
%
% Main outputs
%   Th.sources        heat sources (peak and average W, location)
%   Th.results(i)     one entry per material: scenario(1..2) nominal / hot ambient, socket heat, skin and
%                     electronics temperature, allowed duty, pass flags
%   Th.warnings
%
% Simplifications: superposition on the Phase 1 baseline (heat the skin sends into the arm is ignored, which is
% conservative for the skin), uniform convection coefficient, radiation linearised, lumped transient.

    quiet = any(cellfun(@(a) ischar(a) && strcmpi(a, 'quiet'), varargin));
    ovr = struct();
    for i = 1:numel(varargin)
        if isstruct(varargin{i}), ovr = varargin{i}; end
    end
    b = cfg.bio;
    W = {};

    %% 0. Options (PLACEHOLDERS: confirm with the designer)
    opt.h_conv_W_m2K          = 8;      % natural convection coefficient, outer surface
    opt.emissivity            = 0.8;    % surface emissivity (coating dependent)
    opt.touch_limit_c         = 43;     % maximum external surface temperature (confirm the applicable standard)
    opt.electronics_max_c     = 45;     % maximum battery / electronics temperature
    opt.R_electronics_skin_K_W = 5;     % electronics case to skin thermal resistance
    opt.quiescent_W           = 0.3;    % electronics heat at idle
    opt.loss_fraction         = 0.15;   % share of the average electrical power lost in converters and battery
    opt.burst_s               = 30;     % duration of a peak-power burst
    opt.A_surface_m2          = NaN;    % external area of wrist + hand housing (NaN = hand modelled as a cylinder)
    opt.wrist_module_mass_kg  = NaN;    % thermal mass of the wrist module (NaN = wrist_rotator + hand components)
    f = fieldnames(ovr);
    for i = 1:numel(f), opt.(f{i}) = ovr.(f{i}); end
    Th.opt = opt;

    %% 1. Heat generation
    duty = D.opt.duty;
    Q_act_peak = D.actuators.heat_peak_W;
    Q_act_avg  = D.actuators.heat_average_W;
    P_avg_el   = duty * D.actuators.peak_electrical_W;
    Q_elec     = opt.quiescent_W + opt.loss_fraction * P_avg_el;      % electronics + battery, inside the socket

    src = struct('name', {}, 'location', {}, 'Q_peak_W', {}, 'Q_avg_W', {});
    for k = 1:numel(D.joints)
        src(end+1) = struct('name', D.joints(k).name, 'location', 'wrist/hand', ...
            'Q_peak_W', D.joints(k).heat_peak_W, 'Q_avg_W', duty * D.joints(k).heat_peak_W); %#ok<AGROW>
    end
    src(end+1) = struct('name', 'grip', 'location', 'wrist/hand', ...
        'Q_peak_W', D.grip.heat_peak_W, 'Q_avg_W', duty * D.grip.heat_peak_W);
    src(end+1) = struct('name', 'electronics_battery', 'location', 'socket', ...
        'Q_peak_W', Q_elec, 'Q_avg_W', Q_elec);
    Th.sources = src;
    Th.heat.actuators_peak_W = Q_act_peak;
    Th.heat.actuators_avg_W  = Q_act_avg;
    Th.heat.electronics_W    = Q_elec;

    %% 2. Geometry and limits
    c  = cfg.arm.components;  nm = {c.name};  m = [c.mass_kg];
    Do = S.geometry.tube_outer_diameter_m;
    Lw = S.geometry.tube_length_m;
    r_h = b.anthropometry_hand_breadth_m / 2;
    L_h = b.anthropometry_hand_length_m;
    A_surf = opt.A_surface_m2;
    if isnan(A_surf), A_surf = 2 * pi * r_h * L_h; end
    m_mod = opt.wrist_module_mass_kg;
    if isnan(m_mod), m_mod = sum(m(ismember(nm, {'wrist_rotator', 'hand'}))); end
    Th.geometry.surface_area_m2 = A_surf;
    Th.geometry.module_mass_kg  = m_mod;

    Qs_max    = cfg.limits.socket_heat_max_w;                 % Phase 1 heat budget of the socket wall
    Tskin0    = cfg.limits.skin_temp_in_socket_c;             % Phase 1 steady skin temperature, no arm heat
    Tskin_max = cfg.limits.skin_temp_max_c;
    dTdQ      = (Tskin_max - Tskin0) / Qs_max;                % K per W of heat entering the socket (linear)
    Th.limits.socket_heat_W = Qs_max;
    Th.limits.skin_K_per_W  = dTdQ;

    Ta_list = [cfg.env.ambient_nominal_c, cfg.env.ambient_max_c];
    names   = {'nominal', 'hot'};

    %% 3. Per material
    mats = cfg.materials;
    for i = 1:numel(mats)
        rs = S.results(i);
        C  = m_mod * mats(i).cp;                              % lumped heat capacity of the wrist module
        for j = 1:2
            cs = solve_case(Ta_list(j), mats(i).k, rs.tube.A_m2, Do, Lw, A_surf, Q_act_avg, Q_act_peak, C, opt);
            cs.name = names{j};
            sc(j) = cs; %#ok<AGROW>
        end
        res.name = mats(i).name;
        res.scenario = sc;

        % socket side (nominal ambient: the Phase 1 skin baseline was computed there)
        Q_cond   = max(0, max([sc.Q_cond_to_socket_W]));
        Q_socket = Q_elec + Q_cond;
        T_skin   = Tskin0 + dTdQ * Q_socket;
        T_elec   = T_skin + Q_elec * opt.R_electronics_skin_K_W;
        res.Q_socket_W        = Q_socket;
        res.Q_socket_ratio    = Q_socket / Qs_max;
        res.T_skin_C          = T_skin;
        res.skin_margin_K     = Tskin_max - T_skin;
        res.T_electronics_C   = T_elec;

        % allowed heat at the wrist (average W)
        hot = sc(2);  nom = sc(1);
        Q_allow_touch = (opt.touch_limit_c - hot.Ta_C) * hot.G_total_W_K;
        if nom.k_A_m_W_K * nom.csch > 0
            Q_allow_socket = max(0, Qs_max - Q_elec) * nom.G_total_W_K / (nom.k_A_m_W_K * nom.csch);
        else
            Q_allow_socket = Inf;                              % tube does not conduct to the socket
        end
        res.Q_allowed_wrist_W = min(Q_allow_touch, Q_allow_socket);
        res.duty_max = min(1, res.Q_allowed_wrist_W / max(Q_act_peak, eps));

        res.checks.skin        = T_skin <= Tskin_max;
        res.checks.socket_heat = Q_socket <= Qs_max;
        res.checks.electronics = T_elec <= opt.electronics_max_c;
        res.checks.touch       = all([sc.T_burst_C] <= opt.touch_limit_c);
        res.pass = res.checks.skin && res.checks.socket_heat && res.checks.electronics && res.checks.touch;
        Th.results(i) = res;
    end

    %% 4. Warnings
    W{end+1} = ['Skin and electronics temperatures use the Phase 1 baseline at nominal ambient; at hot ambient the skin ' ...
        'baseline is higher and is NOT modelled.'];
    W{end+1} = 'Heat sent by the skin into the arm is ignored (conservative for the skin); the baseline model is superposed.';
    W{end+1} = sprintf(['Convection %.1f W/m2K, emissivity %.2f, touch limit %.0f C, electronics limit %.0f C, ' ...
        'electronics losses and duty %.2f are placeholders.'], opt.h_conv_W_m2K, opt.emissivity, opt.touch_limit_c, ...
        opt.electronics_max_c, duty);
    if Q_elec > 0.5 * Qs_max
        W{end+1} = sprintf('Electronics heat (%.2f W) uses %.0f %% of the socket heat budget (%.2f W).', ...
            Q_elec, 100 * Q_elec / Qs_max, Qs_max);
    end
    for i = 1:numel(Th.results)
        if ~Th.results(i).pass
            W{end+1} = sprintf('%s: thermal check failed (skin %d, socket heat %d, electronics %d, touch %d).', ...
                Th.results(i).name, Th.results(i).checks.skin, Th.results(i).checks.socket_heat, ...
                Th.results(i).checks.electronics, Th.results(i).checks.touch); %#ok<AGROW>
        end
    end
    Th.warnings = W;

    %% 5. Console summary
    if ~quiet
        fprintf('[thermal] heat: actuators peak %.2f W, average %.2f W; electronics %.2f W (socket budget %.2f W)\n', ...
            Q_act_peak, Q_act_avg, Q_elec, Qs_max);
        for i = 1:numel(Th.results)
            r = Th.results(i);
            fprintf('  %-30s socket %.2f W, skin %.2f C, electronics %.1f C, wrist rise %.2f K, tau %.0f s, duty max %.2f  %s\n', ...
                r.name, r.Q_socket_W, r.T_skin_C, r.T_electronics_C, r.scenario(2).theta_wrist_K, r.scenario(1).tau_s, ...
                r.duty_max, ternary(r.pass, '', 'FAIL'));
        end
        for i = 1:numel(W), fprintf('  warning: %s\n', W{i}); end
    end
end

%% =============================== local functions ===============================
function out = ternary(c, a, b)
    if c, out = a; else, out = b; end
end

function cs = solve_case(Ta, k, A, Do, Lw, A_surf, Q_avg, Q_peak, C, opt)
% Wrist node + fin (forearm tube) at one ambient temperature.
    SB = 5.670374e-8;
    Tm = Ta + 5 + 273.15;                                % mean surface temperature for linearised radiation
    h_rad = 4 * opt.emissivity * SB * Tm ^ 3;
    h = opt.h_conv_W_m2K + h_rad;
    P = pi * Do;                                         % outer perimeter of the tube
    mf  = sqrt(h * P / (k * A));                         % fin parameter m, 1/m
    kAm = k * A * mf;                                    % W/K
    mL  = mf * Lw;
    if mL > 300
        cth = 1;  csch = 0;                              % very long fin: no heat reaches the socket
    else
        cth = cosh(mL) / sinh(mL);  csch = 1 / sinh(mL);
    end
    G_conv  = h * A_surf;                                % wrist/hand surface to ambient
    G_total = G_conv + kAm * cth;                        % wrist node to ambient, including the tube
    th_w    = Q_avg / G_w_guard(G_total);                % wrist temperature rise (average heat)
    s = linspace(0, Lw, 21);

    cs.Ta_C = Ta;
    cs.h_rad_W_m2K = h_rad;
    cs.h_total_W_m2K = h;
    cs.m_per_m = mf;
    cs.mL = mL;
    cs.k_A_m_W_K = kAm;
    cs.csch = csch;
    cs.G_conv_W_K = G_conv;
    cs.G_total_W_K = G_total;
    cs.theta_wrist_K = th_w;
    cs.T_wrist_C = Ta + th_w;
    cs.Q_cond_to_socket_W = kAm * th_w * csch;           % heat conducted along the tube into the socket
    cs.tau_s = C / G_w_guard(G_total);
    cs.dT_burst_K = min(Q_peak * opt.burst_s / C, Q_peak / G_w_guard(G_total));   % burst on top of steady state
    cs.T_burst_C = Ta + th_w + cs.dT_burst_K;
    cs.profile_s_m = s;
    cs.profile_T_C = Ta + th_w * sinh_ratio(mf * s, mL); % temperature along the tube (rise due to arm heat)
end

function g = G_w_guard(g)
    g = max(g, eps);
end

function r = sinh_ratio(z, mL)
    if mL > 300
        r = exp(z - mL);
    else
        r = sinh(z) / sinh(mL);
    end
end