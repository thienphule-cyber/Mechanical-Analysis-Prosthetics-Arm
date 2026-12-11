function cfg = config(varargin)
% CONFIG  Inputs and design limits for the Phase 2 mechanical analysis.
%
%   cfg = config()                          reads phase1/phase1_report.json (next to this file)
%   cfg = config('path/phase1_report.json')
%   cfg = config(..., 'quiet')              no console output
%
% Sections of cfg
%   cfg.meta                 Phase 1 file, schema, evidence counts, coverage, gaps
%   cfg.bio                  every Phase 1 parameter, flat, SI units. Field = id with '.' -> '_',
%                            e.g. 'limb.length_m' -> cfg.bio.limb_length_m. NaN = missing in Phase 1.
%   cfg.bio_status/.bio_unit same field names: evidence status and unit of each value
%   cfg.arm                  reference arm components from Phase 1
%   cfg.limits               design limits derived from the Phase 1 load and heat budgets
%   cfg.req                  mechanical requirements (section B), cfg.req_status = where each value comes from
%   cfg.design               safety factors, dynamic factor, manufacturing limits (placeholders)
%   cfg.env                  environmental conditions (placeholders)
%   cfg.materials            candidate materials (typical handbook values, NOT verified)
%   cfg.opt                  optimization settings
%   cfg.warnings             readiness problems found in the inputs (also printed unless 'quiet')
%
% Evidence status used everywhere: literature | background | assumed | user_supplied | computed |
% scenario | simulated | missing (Phase 1), plus from_phase1 | placeholder | user (section B).
% Anything "assumed", "background", "computed", "placeholder" or "missing" is provisional.

    quiet = any(strcmpi(varargin, 'quiet'));
    files = varargin(~strcmpi(varargin, 'quiet'));
    root  = fileparts(mfilename('fullpath'));
    file  = locate_phase1(files, root);

    P   = read_phase1(file);
    bio = P.v;
    raw = P.raw;
    W   = {};                 % warnings
    G   = 9.80665;            % m/s^2

    %% ---------------- meta ----------------
    cfg.meta.phase1_file          = file;
    cfg.meta.schema_version       = raw.schema_version;
    cfg.meta.phase1_generated_utc = raw.generated_utc;
    cfg.meta.phase1_software      = raw.software;
    cfg.meta.n_parameters         = raw.evidence.n_parameters;
    cfg.meta.evidence_counts      = raw.evidence.counts;
    cfg.meta.assumed_fraction     = raw.evidence.fractions.assumed;
    cfg.meta.coverage             = raw.coverage;
    cfg.meta.gaps                 = raw.gaps;
    cfg.meta.disclaimer           = raw.disclaimer;

    %% ---------------- A. biological constraints (from Phase 1) ----------------
    cfg.bio        = bio;
    cfg.bio_status = P.status;
    cfg.bio_unit   = P.unit;

    comps = raw.reference_arm_components;
    if iscell(comps), comps = [comps{:}]; end
    cfg.arm.components = comps;

    %% ---------------- design limits derived from the Phase 1 budgets ----------------
    lb  = raw.load_budget;
    mb  = lb.mass_by_com;
    if iscell(mb), mb = [mb{:}]; end
    com    = [mb.com_distance_m];
    mass   = [mb.value];
    mstat  = {mb.status};
    usable = strcmp(mstat, 'limited');                 % capped or infeasible rows are not usable
    cfg.limits.mass_budget_com_m  = com;
    cfg.limits.mass_budget_kg     = mass;
    cfg.limits.mass_budget_status = mstat;
    if nnz(usable) >= 2
        % mass*CoM distance is nearly constant (moment-limited), so interpolate that product
        cap = mass(usable) .* com(usable);
        cfg.limits.max_total_mass_at_com = @(d) max(0, interp1(com(usable), cap, d, 'linear', 'extrap') ./ d);
    else
        cfg.limits.max_total_mass_at_com = @(d) NaN(size(d));
        W{end+1} = 'Mass budget has fewer than 2 usable rows: no mass limit as a function of CoM.';
    end
    cfg.limits.pull_max_n            = lb.max_pull_force_n.value;
    cfg.limits.moment_max_nm         = lb.max_moment_nm.value;
    cfg.limits.pull_limited_by       = lb.max_pull_force_n.limiting;
    cfg.limits.moment_limited_by     = lb.max_moment_nm.limiting;
    cfg.limits.socket_heat_max_w     = lb.heat.max_heat_w;
    cfg.limits.skin_temp_max_c       = lb.heat.skin_limit_c;
    cfg.limits.skin_temp_in_socket_c = lb.heat.skin_temp_in_socket_steady_c;
    cfg.limits.pressure_max_pa       = bio.tissue_limits_pressure_guideline_pa;
    cfg.limits.shear_range_max_pa    = bio.tissue_limits_shear_range_max_pa;
    cfg.limits.phase1_dynamic_factor = lb.options.dynamic_factor;
    cfg.limits.ref_arm_alone_ok      = lb.reference_arm.arm_alone_within_budget;

    m_a = bio.scenario_arm_mass_kg;  x_a = bio.scenario_arm_com_m;
    x_p = bio.scenario_grip_position_m;  p_max = bio.scenario_payload_max_kg;
    m_tot = m_a + p_max;
    d_tot = (m_a * x_a + p_max * x_p) / m_tot;
    cfg.limits.ref_total_mass_kg   = m_tot;
    cfg.limits.ref_total_com_m     = d_tot;
    cfg.limits.ref_mass_limit_kg   = cfg.limits.max_total_mass_at_com(d_tot);
    cfg.limits.ref_over_budget     = m_tot / cfg.limits.ref_mass_limit_kg;   % > 1 means over the budget

    %% ---------------- B. mechanical requirements ----------------
    % Values come from Phase 1 where it has them; the rest are PLACEHOLDERS to be decided by the designer.
    req.level = 'transradial';          st.level = 'placeholder';   % matches the Phase 1 residual limb (own elbow kept)
    req.payload_max_kg   = p_max;                    st.payload_max_kg   = 'from_phase1';
    req.arm_mass_estimate_kg = m_a;                  st.arm_mass_estimate_kg = 'from_phase1';
    req.arm_com_estimate_m   = x_a;                  st.arm_com_estimate_m   = 'from_phase1';
    req.peak_moment_phase1_nm = bio.scenario_peak_moment_nm;       st.peak_moment_phase1_nm = 'from_phase1';
    req.peak_pull_phase1_n    = bio.scenario_peak_axial_pull_n;    st.peak_pull_phase1_n    = 'from_phase1';
    req.arm_swing_speed_rad_s = bio.scenario_peak_angular_velocity_rad_s;  st.arm_swing_speed_rad_s = 'from_phase1';
    req.arm_swing_accel_rad_s2 = bio.scenario_peak_angular_acceleration_rad_s2; st.arm_swing_accel_rad_s2 = 'from_phase1';

    % Joints (human ROM limits come from Phase 1 user input and are NOT verified against any source)
    pro = bio.joint_limits_forearm_pronation_max_deg;
    sup = bio.joint_limits_forearm_supination_max_deg;
    wfl = bio.joint_limits_wrist_flexion_max_deg;
    wex = bio.joint_limits_wrist_extension_max_deg;
    J(1) = make_joint('wrist_rotation', 'revolute', true,  [-pro, sup], 90, 'from_phase1 (pronation/supination)');
    J(2) = make_joint('wrist_flexion',  'revolute', false, [-wfl, wex], 60, 'from_phase1 (flexion/extension)');
    J(3) = make_joint('hand_grip',      'grip',     true,  [0, 0],      0,  'placeholder');
    req.joints  = J;                                 st.joints = 'placeholder';
    req.dof_active = sum([J.enabled]);               st.dof_active = 'placeholder';
    req.grip_aperture_m   = 0.100;                   st.grip_aperture_m   = 'placeholder';
    req.grip_close_time_s = 1.0;                     st.grip_close_time_s = 'placeholder';
    req.grip_friction_mu  = 0.5;                     st.grip_friction_mu  = 'placeholder';
    req.grip_safety_factor = 2.0;                    st.grip_safety_factor = 'placeholder';
    % two opposing contacts: N >= SF * m*g / (2*mu)
    req.grip_force_required_n = req.grip_safety_factor * p_max * G / (2 * req.grip_friction_mu);
    st.grip_force_required_n = 'computed (placeholder inputs)';

    req.lift_cycles_per_day = 500;                   st.lift_cycles_per_day = 'placeholder';
    req.service_years       = 3;                     st.service_years       = 'placeholder';
    req.total_cycles = req.lift_cycles_per_day * 365 * req.service_years;
    st.total_cycles  = 'computed (placeholder inputs)';
    cfg.req = req;   cfg.req_status = st;

    %% ---------------- design factors and manufacturing limits (placeholders) ----------------
    cfg.design.dynamic_factor   = cfg.limits.phase1_dynamic_factor;   % keep equal to the factor used in Phase 1
    cfg.design.sf_static        = 2.0;    % on yield
    cfg.design.sf_fatigue       = 1.5;    % on fatigue strength
    cfg.design.sf_buckling      = 3.0;
    cfg.design.min_wall_m       = 1.5e-3;
    cfg.design.min_fillet_m     = 0.5e-3;
    cfg.design.status = 'placeholder (no standard consulted: confirm the applicable standard and factors)';

    %% ---------------- environment (placeholders) ----------------
    cfg.env.ambient_nominal_c = bio.thermal_ambient_c;     % from Phase 1 run
    cfg.env.ambient_min_c     = 0;
    cfg.env.ambient_max_c     = 40;
    cfg.env.external_rh       = 0.5;
    cfg.env.socket_rh_max     = bio.interface_rh_max;
    cfg.env.sweat_exposure    = true;
    cfg.env.status = 'placeholder (nominal ambient and socket humidity come from Phase 1)';

    %% ---------------- candidate materials ----------------
    % Typical handbook values recalled from background knowledge: VERIFY with supplier datasheets (or MatWeb)
    % before relying on them. sigma_f = fatigue strength at N_f cycles (NaN = not provided).
    M = struct('name', {}, 'process', {}, 'E_Pa', {}, 'nu', {}, 'rho', {}, 'sigma_y_Pa', {}, 'sigma_u_Pa', {}, ...
               'sigma_f_Pa', {}, 'N_f', {}, 'k', {}, 'cp', {}, 'hardness', {}, 'corrosion', {}, 'wear', {}, ...
               'status', {}, 'note', {});
    M(end+1) = make_material('Al 6061-T6', 'CNC', 68.9e9, 0.33, 2700, 276e6, 310e6, 96.5e6, 5e8, 167, 896, ...
                        'HB 95', 'good', 'moderate; anodising improves it', 'typical value for the T6 temper');
    M(end+1) = make_material('Al 7075-T6', 'CNC', 71.7e9, 0.33, 2810, 503e6, 572e6, 159e6, 5e8, 130, 960, ...
                        'HB 150', 'fair (susceptible to stress corrosion; coat it)', 'moderate; anodising improves it', ...
                        'higher strength than 6061, less corrosion resistant');
    M(end+1) = make_material('Ti-6Al-4V (grade 5, annealed)', 'CNC', 113.8e9, 0.342, 4430, 880e6, 950e6, 510e6, 1e7, 6.7, 526, ...
                        'HB 334', 'excellent', 'poor (galling tendency)', 'fatigue value depends strongly on surface finish and R ratio');
    M(end+1) = make_material('PA12 (MJF/SLS printed)', 'additive', 1.8e9, NaN, 1010, 48e6, 48e6, NaN, NaN, 0.25, 1700, ...
                        'not provided', 'good (no corrosion; absorbs moisture)', 'moderate', ...
                        'anisotropic; modulus and strength are XY-direction values; k and cp are rough polyamide values; yield taken equal to UTS');
    cfg.materials = M;

    %% ---------------- optimization ----------------
    cfg.opt.objective = 'min_mass';
    cfg.opt.tolerance = 1e-3;
    cfg.opt.max_iter  = 200;

    %% ---------------- readiness checks ----------------
    if ~strcmp(raw.schema_version, '1.0')
        W{end+1} = sprintf('Phase 1 schema version is %s (config.m was written for 1.0).', raw.schema_version);
    end
    cov = raw.coverage;  if iscell(cov), cov = [cov{:}]; end
    for i = 1:numel(cov)
        if ~strcmp(cov(i).status, 'ready')
            W{end+1} = sprintf('Phase 1 category "%s" is %s: %s', cov(i).title, cov(i).status, cov(i).caveat); %#ok<AGROW>
        end
    end
    if cfg.meta.assumed_fraction > 0.5
        W{end+1} = sprintf('%.0f %% of the Phase 1 model constants (%d of %d) are placeholders.', ...
            100 * cfg.meta.assumed_fraction, cfg.meta.evidence_counts.assumed, cfg.meta.n_parameters);
    end
    gaps = raw.gaps;  if iscell(gaps), gaps = [gaps{:}]; end
    for i = 1:numel(gaps)
        if strcmp(gaps(i).severity, 'high')
            W{end+1} = sprintf('Phase 1 gap [%s]: %s', gaps(i).id, gaps(i).text); %#ok<AGROW>
        end
    end
    f = fieldnames(bio);
    isUser = cellfun(@(n) strncmp(n, 'anthropometry_', 14) || strncmp(n, 'joint_limits_', 13), f);
    nMiss = 0;
    for i = find(isUser)'
        v = bio.(f{i});
        if isnumeric(v) && isscalar(v) && isnan(v), nMiss = nMiss + 1; end
    end
    if nMiss > 0
        W{end+1} = sprintf('%d anthropometry/joint-limit values are missing (NaN): kinematics and dimension sizing cannot use them.', nMiss);
    end
    W{end+1} = '"user_supplied" values are only range-checked in Phase 1: confirm that anthropometry and joint limits are measured or sourced.';
    if cfg.limits.ref_over_budget > 1
        W{end+1} = sprintf(['Reference arm + payload (%.2f kg at CoM %.0f mm) is %.1fx the soft-tissue budget (%.2f kg). ' ...
            'Sizing against this arm is not feasible for the Phase 1 fit: reduce mass or move the CoM proximally, ' ...
            'or revisit the fit and attachment in Phase 1.'], m_tot, 1000 * d_tot, cfg.limits.ref_over_budget, cfg.limits.ref_mass_limit_kg);
    end
    if req.peak_moment_phase1_nm > cfg.limits.moment_max_nm
        W{end+1} = sprintf('Peak moment of the Phase 1 motion (%.2f N*m) exceeds the moment budget (%.2f N*m, limited by %s).', ...
            req.peak_moment_phase1_nm, cfg.limits.moment_max_nm, join_text(cfg.limits.moment_limited_by));
    end
    if cfg.limits.socket_heat_max_w < 5
        W{end+1} = sprintf('Heat that may be dissipated in the socket wall is only %.2f W (steady state): electronics in the socket must stay below it.', ...
            cfg.limits.socket_heat_max_w);
    end
    cfg.warnings = W;

    if ~quiet
        fprintf('[config] Phase 1 report: %s\n', file);
        fprintf('[config] generated %s, schema %s, %d parameters, %.0f %% placeholders\n', ...
            raw.generated_utc, raw.schema_version, cfg.meta.n_parameters, 100 * cfg.meta.assumed_fraction);
        fprintf('[config] %d warning(s):\n', numel(W));
        for i = 1:numel(W), fprintf('  - %s\n', W{i}); end
    end
end

%% =============================== local functions ===============================
function file = locate_phase1(files, root)
    if isempty(files)
        cand = {fullfile(root, 'phase1', 'phase1_report.json'), fullfile(root, 'phase1_report.json')};
        file = '';
        for i = 1:numel(cand)
            if exist(cand{i}, 'file') == 2, file = cand{i}; break; end
        end
        if isempty(file)
            error('config:noPhase1', ['Phase 1 report not found. Put phase1_report.json in "%s" ' ...
                  'or call config(''path/to/phase1_report.json'').'], fullfile(root, 'phase1'));
        end
    else
        file = files{1};
        if exist(file, 'file') ~= 2, error('config:noPhase1', 'File not found: %s', file); end
    end
end

function P = read_phase1(file)
    raw = jsondecode(fileread(file));
    if ~isfield(raw, 'parameters') || ~isfield(raw, 'load_budget')
        error('config:badReport', '%s is not a Phase 1 report (missing "parameters" or "load_budget").', file);
    end
    recs = raw.parameters;
    if iscell(recs), recs = [recs{:}]; end
    P.raw = raw;  P.v = struct();  P.status = struct();  P.unit = struct();
    for k = 1:numel(recs)
        r = recs(k);
        key = matlab.lang.makeValidName(strrep(r.id, '.', '_'));
        val = r.value;
        if ischar(val)
            % keep text (e.g. attachment type)
        elseif (isnumeric(val) || islogical(val)) && isscalar(val)
            % number or boolean
        else
            val = NaN;              % null (missing) or unsupported type
        end
        P.v.(key) = val;
        P.status.(key) = r.status;
        P.unit.(key) = r.unit;
    end
end

function t = join_text(c)
    if ischar(c)
        t = c;
    elseif iscell(c)
        t = strjoin(c(:)', ', ');
    else
        t = '';            % empty list (e.g. nothing limiting)
    end
end

function j = make_joint(name, kind, enabled, rom_deg, speed_deg_s, source)
    j = struct('name', name, 'type', kind, 'enabled', enabled, 'rom_deg', rom_deg, ...
               'speed_deg_s', speed_deg_s, 'source', source);
end

function m = make_material(name, process, E, nu, rho, sy, su, sf, Nf, k, cp, hardness, corrosion, wear, note)
    m = struct('name', name, 'process', process, 'E_Pa', E, 'nu', nu, 'rho', rho, 'sigma_y_Pa', sy, ...
               'sigma_u_Pa', su, 'sigma_f_Pa', sf, 'N_f', Nf, 'k', k, 'cp', cp, 'hardness', hardness, ...
               'corrosion', corrosion, 'wear', wear, 'status', 'background', 'note', note);
end