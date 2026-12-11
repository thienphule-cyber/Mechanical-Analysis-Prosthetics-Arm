function Mt = materials(cfg, S, varargin)
% MATERIALS  Compare and rank the candidate materials in cfg.materials.
%
%   Mt = materials(cfg, S)               S from structural(cfg, D); use S = [] for properties only
%   Mt = materials(cfg, S, opt)          opt.weights = struct overriding the score weights
%   Mt = materials(cfg, S, 'quiet')
%
% Evidence used per material
%   - intrinsic indices: sqrt(E)/rho (light stiff beam), sigma_y^(2/3)/rho (light strong beam),
%     fatigue strength / rho, thermal conductivity, corrosion and wear ratings, process
%   - from structural.m: sized structural mass, safety factor, feasibility
% Score = weighted sum of min-max normalised criteria (0..1). Infeasible materials are never selected.
%
% Main outputs
%   Mt.table      one entry per material (indices, ratings, scores, mass, feasibility, missing data)
%   Mt.ranking    indices into Mt.table, best first (feasible materials first)
%   Mt.selected   best feasible material (name, index, score)
%   Mt.weights, Mt.warnings

    quiet = any(cellfun(@(a) ischar(a) && strcmpi(a, 'quiet'), varargin));
    ovr = struct();
    for i = 1:numel(varargin)
        if isstruct(varargin{i}), ovr = varargin{i}; end
    end
    W    = {};
    mats = cfg.materials;
    n    = numel(mats);

    %% 0. Weights (PLACEHOLDERS: decide with the design team; they are normalised to sum to 1)
    w = struct('mass', 0.30, 'stiffness', 0.15, 'strength', 0.10, 'fatigue', 0.10, ...
               'corrosion', 0.10, 'wear', 0.10, 'thermal', 0.05, 'process', 0.10);
    if isfield(ovr, 'weights')
        f = fieldnames(ovr.weights);
        for i = 1:numel(f), w.(f{i}) = ovr.weights.(f{i}); end
    end
    wf = fieldnames(w);
    wsum = 0;
    for i = 1:numel(wf), wsum = wsum + w.(wf{i}); end
    for i = 1:numel(wf), w.(wf{i}) = w.(wf{i}) / wsum; end
    Mt.weights = w;

    %% 1. Intrinsic properties and indices
    E   = [mats.E_Pa];      rho = [mats.rho];
    sy  = [mats.sigma_y_Pa];  su = [mats.sigma_u_Pa];
    sf  = [mats.sigma_f_Pa];  k  = [mats.k];
    idx.E_beam   = sqrt(E) ./ rho;                      % stiffness index, beam in bending
    idx.sy_beam  = sy .^ (2 / 3) ./ rho;                % strength index, beam in bending
    idx.sf_spec  = sf ./ rho;                           % fatigue strength per density (NaN if not provided)
    idx.k        = k;
    corr  = cellfun(@rate_text, {mats.corrosion});
    wear  = cellfun(@rate_text, {mats.wear});
    proc  = cellfun(@rate_process, {mats.process});
    hard  = cellfun(@parse_number, {mats.hardness});    % HB number when given

    %% 2. Structural results (optional)
    haveS = ~isempty(S) && isfield(S, 'results') && numel(S.results) == n;
    if haveS
        mass = [S.results.mass_total_kg];
        feas = [S.results.feasible];
        sf_static = [S.results.SF_static];
    else
        mass = NaN(1, n);  feas = true(1, n);  sf_static = NaN(1, n);
        W{end+1} = 'No structural results supplied: the mass criterion uses specific strength instead.';
    end

    %% 3. Scores
    s.mass = nrm(mass, false);
    if ~haveS, s.mass = nrm(idx.sy_beam, true); end
    s.stiffness = nrm(idx.E_beam, true);
    s.strength  = nrm(idx.sy_beam, true);
    s.fatigue   = nrm(idx.sf_spec, true);               % missing data scores 0
    s.corrosion = nrm(corr, true);
    s.wear      = nrm(wear, true);
    s.thermal   = nrm(log10(k), true);
    s.process   = nrm(proc, true);

    score = zeros(1, n);
    for i = 1:numel(wf), score = score + w.(wf{i}) * s.(wf{i}); end

    %% 4. Table, ranking, selection
    for i = 1:n
        T.name = mats(i).name;
        T.process = mats(i).process;
        T.density_kg_m3 = rho(i);
        T.E_GPa = E(i) / 1e9;
        T.sigma_y_MPa = sy(i) / 1e6;
        T.sigma_f_MPa = sf(i) / 1e6;
        T.N_f = mats(i).N_f;
        T.hardness_HB = hard(i);
        T.index_E_beam = idx.E_beam(i);
        T.index_sy_beam = idx.sy_beam(i);
        T.index_sf_spec = idx.sf_spec(i);
        T.k_W_mK = k(i);
        T.corrosion = mats(i).corrosion;  T.corrosion_score = corr(i);
        T.wear = mats(i).wear;            T.wear_score = wear(i);
        T.mass_kg = mass(i);
        T.SF_static = sf_static(i);
        T.feasible = feas(i);
        T.score = score(i);
        T.status = mats(i).status;
        T.note = mats(i).note;
        miss = {};
        if isnan(sf(i)),   miss{end+1} = 'fatigue strength'; end %#ok<AGROW>
        if isnan(hard(i)), miss{end+1} = 'hardness'; end %#ok<AGROW>
        if isnan(mats(i).nu), miss{end+1} = 'Poisson ratio'; end %#ok<AGROW>
        T.missing_data = miss;
        Mt.table(i) = T;
    end
    [~, ord] = sortrows([double(~feas(:)), -score(:)]);   % feasible first, then highest score
    Mt.ranking = ord(:)';
    best = find(feas, 1);
    if isempty(best)
        W{end+1} = 'No feasible material: check the structural results and the load budgets.';
        Mt.selected = struct('name', '', 'index', NaN, 'score', NaN);
    else
        b1 = Mt.ranking(1);
        Mt.selected = struct('name', mats(b1).name, 'index', b1, 'score', score(b1));
    end

    %% 5. Warnings
    if any(strcmp({mats.status}, 'background'))
        W{end+1} = 'Material properties are handbook values recalled from background knowledge: verify with supplier datasheets.';
    end
    for i = 1:n
        if ~isempty(Mt.table(i).missing_data)
            W{end+1} = sprintf('%s: missing %s (scored 0 where used).', mats(i).name, strjoin(Mt.table(i).missing_data, ', ')); %#ok<AGROW>
        end
    end
    if any(strcmp({mats.process}, 'additive'))
        W{end+1} = 'Printed materials are anisotropic and their properties depend on build direction: test coupons before relying on them.';
    end
    W{end+1} = ['Fatigue strengths are given at different cycle counts (N_f) and are not directly comparable; ' ...
        'skin contact, biocompatibility and cost are NOT evaluated here.'];
    Mt.warnings = W;

    %% 6. Console summary
    if ~quiet
        fprintf('[materials] ranking (feasible first):\n');
        for j = 1:n
            i = Mt.ranking(j);
            fprintf('  %d. %-30s score %.2f  mass %s  SF %s  %s\n', j, mats(i).name, score(i), ...
                num_or_dash(1000 * mass(i), '%.0f g'), num_or_dash(sf_static(i), '%.1f'), ternary(feas(i), '', 'NOT FEASIBLE'));
        end
        if ~isempty(Mt.selected.name)
            fprintf('[materials] selected: %s (score %.2f)\n', Mt.selected.name, Mt.selected.score);
        end
        for i = 1:numel(W), fprintf('  warning: %s\n', W{i}); end
    end
end

%% =============================== local functions ===============================
function out = ternary(c, a, b)
    if c, out = a; else, out = b; end
end

function s = num_or_dash(v, fmt)
    if isnan(v), s = '-'; else, s = sprintf(fmt, v); end
end

function s = nrm(v, higher)
% Min-max normalisation to 0..1, NaN scores 0.
    s = zeros(size(v));
    ok = ~isnan(v);
    if ~any(ok), return; end
    lo = min(v(ok));  hi = max(v(ok));
    if hi == lo
        s(ok) = 1;
    else
        s(ok) = (v(ok) - lo) / (hi - lo);
    end
    if ~higher, s(ok) = 1 - s(ok); end
end

function sc = rate_text(txt)
% Rating from the first word of a text such as 'good (no corrosion)' or 'moderate; anodising helps'.
    sc = NaN;
    tok = regexp(lower(strtrim(txt)), '^(\w+)', 'tokens', 'once');
    if isempty(tok), return; end
    switch tok{1}
        case 'excellent', sc = 4;
        case 'good',      sc = 3;
        case {'moderate', 'fair'}, sc = 2;
        case 'poor',      sc = 1;
    end
end

function sc = rate_process(txt)
% Manufacturability score (PLACEHOLDER judgement): machined metal 3, additive 2, other 1.
    t = lower(txt);
    if ~isempty(strfind(t, 'cnc')),       sc = 3; %#ok<STREMP>
    elseif ~isempty(strfind(t, 'additive')), sc = 2; %#ok<STREMP>
    else, sc = 1;
    end
end

function v = parse_number(txt)
    v = NaN;
    tok = regexp(txt, '(\d+\.?\d*)', 'tokens', 'once');
    if ~isempty(tok), v = str2double(tok{1}); end
end