function F = fatigue(cfg, D, S, varargin)
% FATIGUE  Cyclic loading, S-N curve, fatigue life, safety factor and reliability of the load-bearing parts.
%
%   F = fatigue(cfg, D, S)               D from dynamics(), S from structural()
%   F = fatigue(cfg, D, S, opt)          opt = struct overriding any field of F.opt (see section 0)
%   F = fatigue(cfg, D, S, 'quiet')
%
% Components checked, at the dimensions sized by structural.m:
%   tube    bending cycles 0 -> max with each lift (R = min_load_fraction), torsion fully reversed
%   shaft   wrist rotation shaft: bending fully reversed (the shaft turns in a fixed gravity field), torsion reversed
%   pin     wrist flexion pin: bending cycles 0 -> max, torque reversed
%
% Method
%   - Equivalent (von Mises) alternating and mean stress, fatigue notch factor Kf = 1 + q (Kt - 1).
%   - S-N curve per material through (1e3 cycles, 0.9 Su) and (N_f, k_total * sigma_f), log-log straight line,
%     k_total = surface * size * reliability factors. No endurance knee: the line continues beyond N_f.
%   - Goodman mean stress correction, Miner's rule over the load spectrum.
%   - Safety factor at the service cycles = S-N strength / equivalent reversed stress.
%   - Required diameter for the shaft and pin scales with (SF_required / SF)^(1/3) (stress ~ 1/d^3).
%
% Main outputs
%   F.cycles, F.results(i), F.hybrid (lightest material per component that meets the fatigue safety factor),
%   F.reliability, F.warnings

    quiet = any(cellfun(@(a) ischar(a) && strcmpi(a, 'quiet'), varargin));
    ovr = struct();
    for i = 1:numel(varargin)
        if isstruct(varargin{i}), ovr = varargin{i}; end
    end
    W = {};

    %% 0. Options (PLACEHOLDERS: confirm with the designer)
    opt.min_load_fraction     = 0;           % minimum / maximum load in a lift cycle (0 = unloaded arm hanging)
    opt.Kf_q                  = 0.8;         % notch sensitivity
    opt.ka_machined           = 0.8;         % surface factors by process
    opt.ka_additive           = 0.6;
    opt.ka_other              = 0.7;
    opt.kb                    = 0.9;         % size factor
    opt.reliability           = 0.99;        % design reliability per component
    opt.polymer_fatigue_ratio = 0.25;        % sigma_f / Su at polymer_Nf when a material has no fatigue data (ESTIMATE)
    opt.polymer_Nf            = 1e7;
    opt.spectrum              = [1.0, 1.0];  % rows [fraction of cycles, load scale]; one block at maximum load = conservative
    opt.n_series_components   = 3;           % parts counted in the series reliability
    f = fieldnames(ovr);
    for i = 1:numel(f), opt.(f{i}) = ovr.(f{i}); end
    spec = opt.spectrum;
    spec(:, 1) = spec(:, 1) / sum(spec(:, 1));
    F.opt = opt;

    %% 1. Cycle counts
    N_tot = cfg.req.total_cycles;
    cpy   = cfg.req.lift_cycles_per_day * 365;
    F.cycles.per_year = cpy;
    F.cycles.service_years = cfg.req.service_years;
    F.cycles.total = N_tot;
    F.dynamic_factor = D.opt.dynamic_factor;
    sf_req = cfg.design.sf_fatigue;
    Kf = 1 + opt.Kf_q * (S.opt.Kt - 1);
    Rtab = [0.50 0.90 0.95 0.99 0.999 0.9999];
    ktab = [1.000 0.897 0.868 0.814 0.753 0.702];
    ke = interp1(Rtab, ktab, min(max(opt.reliability, 0.5), 0.9999));
    F.Kf = Kf;  F.k_reliability = ke;

    %% 2. Loads from structural
    L = S.loads;
    span = S.opt.pin_span_m;
    frac = opt.min_load_fraction;

    %% 3. Per material
    mats = cfg.materials;
    n = numel(mats);
    for i = 1:n
        mt = mats(i);
        rs = S.results(i);
        [cv, estimated] = make_curve(mt, opt, ke);

        % --- tube: bending 0 -> max, torsion reversed ---
        sb = rs.stress_bending_Pa;
        tube = assess((1 - frac) * sb / 2, (1 + frac) * sb / 2, rs.stress_torsion_Pa, 0, Kf, cv, N_tot, spec, cpy);

        % --- wrist rotation shaft: bending and torsion fully reversed ---
        d = rs.shaft.d_m;
        sb_sh  = 32 * L.Mw / (pi * d ^ 3);
        tau_sh = 16 * L.Tw / (pi * d ^ 3);
        shaft = assess(sb_sh, 0, tau_sh, 0, Kf, cv, N_tot, spec, cpy);
        shaft.d_m = d;
        shaft.d_required_m = req_diameter(d, shaft.SF, sf_req, S.opt.d_step_m);
        shaft.mass_adjusted_kg = rs.mass_shaft_kg * (shaft.d_required_m / d) ^ 2;

        % --- wrist flexion pin: bending 0 -> max, torque reversed ---
        dp = rs.pin.d_m;
        Mp = L.Vw * span / 4;
        sb_p  = 32 * Mp / (pi * dp ^ 3);
        tau_p = 16 * L.T_flex / (pi * dp ^ 3);
        pin = assess((1 - frac) * sb_p / 2, (1 + frac) * sb_p / 2, tau_p, 0, Kf, cv, N_tot, spec, cpy);
        pin.d_m = dp;
        pin.d_required_m = req_diameter(dp, pin.SF, sf_req, S.opt.d_step_m);
        pin.mass_adjusted_kg = rs.mass_pin_kg * (pin.d_required_m / dp) ^ 2;

        r.name = mt.name;
        r.curve = cv;
        r.curve_estimated = estimated;
        N = logspace(3, 9, 61);
        r.sn.N = N;
        r.sn.sigma_Pa = arrayfun(@(x) sn_stress(x, cv), N);
        r.tube = tube;  r.shaft = shaft;  r.pin = pin;
        r.SF_min = min([tube.SF, shaft.SF, pin.SF]);
        r.life_years_min = min([tube.life_years, shaft.life_years, pin.life_years]);
        r.feasible_as_sized = r.SF_min >= sf_req;
        F.results(i) = r;
    end

    %% 4. Lightest material per component that meets the fatigue safety factor
    comp = {'tube', 'shaft', 'pin'};
    mass_field = {'mass_tube_kg', 'mass_shaft_kg', 'mass_pin_kg'};
    total = 0;
    for k = 1:3
        mk = inf(1, n);
        for i = 1:n
            r = F.results(i);
            if strcmp(comp{k}, 'tube')
                if r.tube.SF >= sf_req, mk(i) = S.results(i).(mass_field{k}); end
            else
                mk(i) = r.(comp{k}).mass_adjusted_kg;
            end
        end
        [mm, im] = min(mk);
        if isinf(mm)
            F.hybrid.(comp{k}) = struct('name', '', 'index', NaN, 'mass_kg', NaN);
            W{end+1} = sprintf('No candidate meets the fatigue safety factor for the %s: change thickness or material.', comp{k}); %#ok<AGROW>
        else
            F.hybrid.(comp{k}) = struct('name', mats(im).name, 'index', im, 'mass_kg', mm);
            total = total + mm;
        end
    end
    F.hybrid.mass_without_socket_kg = total;

    %% 5. Reliability (series model, independent parts, each designed at the target reliability)
    F.reliability.target_per_component = opt.reliability;
    F.reliability.n_components = opt.n_series_components;
    F.reliability.system_series = opt.reliability ^ opt.n_series_components;

    %% 6. Warnings
    for i = 1:n
        r = F.results(i);
        if r.curve_estimated
            W{end+1} = sprintf(['%s: no fatigue data, S-N curve ESTIMATED as %.2f x Su at %.0e cycles: ' ...
                'test coupons before relying on it.'], r.name, opt.polymer_fatigue_ratio, opt.polymer_Nf); %#ok<AGROW>
        end
        if ~r.feasible_as_sized
            W{end+1} = sprintf('%s: fatigue safety factor %.2f is below %.2f at the statically sized dimensions.', ...
                r.name, r.SF_min, sf_req); %#ok<AGROW>
        end
    end
    W{end+1} = ['Load spectrum, R ratios, Kf, surface and size factors are placeholders. Hand, fingers, fasteners, socket, ' ...
        'bearings, gears and motors are NOT checked; the S-N line has no endurance knee.'];
    if size(spec, 1) == 1
        W{end+1} = 'Single load block at maximum payload: conservative. Define opt.spectrum for the real usage.';
    end
    F.warnings = W;

    %% 7. Console summary
    if ~quiet
        fprintf('[fatigue] %d cycles over %.1f years (%d per year), Kf %.2f, reliability %.2f per part (series %.3f)\n', ...
            N_tot, cfg.req.service_years, cpy, Kf, opt.reliability, F.reliability.system_series);
        for i = 1:n
            r = F.results(i);
            fprintf('  %-30s SF tube %.1f  shaft %.2f (d>=%.1f mm)  pin %.1f   min life %s years  %s\n', ...
                r.name, r.tube.SF, r.shaft.SF, 1000 * r.shaft.d_required_m, r.pin.SF, fmt_years(r.life_years_min), ...
                ternary(r.feasible_as_sized, '', 'FAIL as sized'));
        end
        fprintf('[fatigue] lightest per component: tube %s, shaft %s, pin %s (%.0f g, socket excluded)\n', ...
            F.hybrid.tube.name, F.hybrid.shaft.name, F.hybrid.pin.name, 1000 * F.hybrid.mass_without_socket_kg);
        for i = 1:numel(W), fprintf('  warning: %s\n', W{i}); end
    end
end

%% =============================== local functions ===============================
function out = ternary(c, a, b)
    if c, out = a; else, out = b; end
end

function s = fmt_years(y)
    if y > 1000, s = '>1000'; else, s = sprintf('%.1f', y); end
end

function [cv, estimated] = make_curve(mt, opt, ke)
% S-N line through (1e3, 0.9 Su) and (N_f, k_total * sigma_f).
    su = mt.sigma_u_Pa;  sf = mt.sigma_f_Pa;  Nf = mt.N_f;
    estimated = false;
    if isnan(sf) || isnan(Nf)
        sf = opt.polymer_fatigue_ratio * su;
        Nf = opt.polymer_Nf;
        estimated = true;
    end
    tl = lower(mt.process);
    if contains(tl, 'cnc'),          ka = opt.ka_machined;
    elseif contains(tl, 'additive'), ka = opt.ka_additive;
    else,                            ka = opt.ka_other;
    end
    kt = ka * opt.kb * ke;
    S1000 = 0.9 * su;
    Se = kt * sf;
    b = log10(Se / S1000) / log10(Nf / 1e3);
    if b > -1e-3, b = -1e-3; end                         % guard: the curve must fall with cycles
    cv = struct('su', su, 'S1000', S1000, 'b', b, 'Se', Se, 'Nf', Nf, 'k_total', kt);
end

function s = sn_stress(N, cv)
% Fully reversed strength at N cycles.
    s = min(cv.S1000 * (max(N, 1) / 1e3) ^ cv.b, cv.su);
end

function N = sn_life(sig, cv)
% Cycles to failure at fully reversed amplitude sig.
    if sig <= 0
        N = Inf;
    elseif sig >= cv.su
        N = 1;
    else
        N = 1e3 * (sig / cv.S1000) ^ (1 / cv.b);
    end
end

function sar = reversed_equiv(sa, sm, su)
% Goodman: equivalent fully reversed amplitude for alternating sa and mean sm.
    if sm >= su
        sar = Inf;
    else
        sar = sa / (1 - sm / su);
    end
end

function a = assess(sa_b, sm_b, ta, tm, Kf, cv, N_tot, spec, cpy)
% Equivalent von Mises stresses, Miner damage over the spectrum and safety factor at the service cycles.
    sa = sqrt(sa_b ^ 2 + 3 * ta ^ 2) * Kf;
    sm = sqrt(sm_b ^ 2 + 3 * tm ^ 2) * Kf;
    D_tot = 0;
    for j = 1:size(spec, 1)
        s = spec(j, 2);
        sar = reversed_equiv(sa * s, sm * s, cv.su);
        D_tot = D_tot + spec(j, 1) * N_tot / sn_life(sar, cv);
    end
    smax = max(spec(:, 2));
    sar_max = reversed_equiv(sa * smax, sm * smax, cv.su);
    a.sigma_a_Pa = sa;
    a.sigma_m_Pa = sm;
    a.sigma_rev_Pa = sar_max;
    a.SF = sn_stress(N_tot, cv) / sar_max;
    a.damage = D_tot;
    if D_tot > 0, a.life_cycles = N_tot / D_tot; else, a.life_cycles = Inf; end
    a.life_years = a.life_cycles / cpy;
end

function d_req = req_diameter(d, SF, sf_req, step)
% Stress scales with 1/d^3, so SF scales with d^3.
    if SF >= sf_req
        d_req = d;
    else
        d_req = ceil(d * (sf_req / SF) ^ (1 / 3) / step - 1e-9) * step;
    end
end