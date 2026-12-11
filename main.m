function R = main(varargin)
% MAIN  Run the complete Phase 2 mechanical analysis and collect the results.
%
%   R = main()                              Phase 1 report at phase1/phase1_report.json
%   R = main('path/phase1_report.json')
%   R = main(..., 'verbose')                show the console output of every module
%   R = main(..., 'quiet')                  no console output at all
%   R = main(..., 'noreport')               skip generate_report
%   R = main(..., 'nosave')                 do not write the results/ folder
%   R = main(..., ovr)                      ovr = struct with optional fields materials, dynamics, structural,
%                                           thermal, fatigue, optimization; each a struct of option overrides
%                                           for that module, e.g. struct('dynamics', struct('duty', 0.2))
%
% Order: config -> kinematics -> dynamics -> structural -> materials -> thermal -> fatigue -> optimization
%        -> (generate_report). Every module runs with its default options plus the overrides in ovr.
%
% Output R: cfg, K, D, S, Mt, Th, F, Opt, warnings (per module), summary, timing, outdir.
% Files written (unless 'nosave'): results/results.mat, results/design_dimensions.csv.

    root = fileparts(mfilename('fullpath'));
    addpath(root, fullfile(root, 'analysis'), fullfile(root, 'report'), fullfile(root, 'tests'));

    %% 0. Arguments
    phase1 = {};  verbose = false;  quiet = false;  noreport = false;  nosave = false;
    names = {'materials', 'dynamics', 'structural', 'thermal', 'fatigue', 'optimization'};
    ovr = struct();
    for k = 1:numel(names), ovr.(names{k}) = struct(); end
    for i = 1:numel(varargin)
        a = varargin{i};
        if isstruct(a)
            fn = fieldnames(a);
            for j = 1:numel(fn), ovr.(fn{j}) = a.(fn{j}); end
        elseif ischar(a)
            switch lower(a)
                case 'verbose',  verbose = true;
                case 'quiet',    quiet = true;
                case 'noreport', noreport = true;
                case 'nosave',   nosave = true;
                otherwise,       phase1 = {a};
            end
        end
    end
    modq = {};
    if quiet || ~verbose, modq = {'quiet'}; end
    if ~quiet, fprintf('=== Phase 2 mechanical analysis ===\n'); end

    %% 1. Run the modules
    t = struct();
    [cfg, t.config]     = run_step('config',     @() config(phase1{:}, modq{:}), quiet);
    [K,   t.kinematics] = run_step('kinematics', @() kinematics(cfg, modq{:}), quiet);
    [D,   t.dynamics]   = run_step('dynamics',   @() dynamics(cfg, K, ovr.dynamics, modq{:}), quiet);
    [S,   t.structural] = run_step('structural', @() structural(cfg, D, ovr.structural, modq{:}), quiet);
    [Mt,  t.materials]  = run_step('materials',  @() materials(cfg, S, ovr.materials, modq{:}), quiet);
    [Th,  t.thermal]    = run_step('thermal',    @() thermal(cfg, D, S, ovr.thermal, modq{:}), quiet);
    [F,   t.fatigue]    = run_step('fatigue',    @() fatigue(cfg, D, S, ovr.fatigue, modq{:}), quiet);
    [Opt, t.optimization] = run_step('optimization', ...
        @() optimization(cfg, K, D, S, Mt, Th, F, ovr.optimization, modq{:}), quiet);

    R.cfg = cfg;  R.K = K;  R.D = D;  R.S = S;  R.Mt = Mt;  R.Th = Th;  R.F = F;  R.Opt = Opt;
    R.timing = t;

    %% 2. Warnings of every module
    R.warnings = struct('config', {cfg.warnings}, 'kinematics', {K.warnings}, 'dynamics', {D.warnings}, ...
        'structural', {S.warnings}, 'materials', {Mt.warnings}, 'thermal', {Th.warnings}, ...
        'fatigue', {F.warnings}, 'optimization', {Opt.warnings});
    wf = fieldnames(R.warnings);
    nW = 0;
    for k = 1:numel(wf), nW = nW + numel(R.warnings.(wf{k})); end

    %% 3. Summary
    sm.phase1_file = cfg.meta.phase1_file;
    sm.assumed_fraction = cfg.meta.assumed_fraction;
    sm.n_warnings = nW;
    sm.dof_prosthesis = K.dof.prosthesis_active;
    sm.reach_max_m = K.workspace.max_reach_m;
    sm.reference_arm_kg = D.mass.arm_kg;
    sm.reference_mass_ratio = D.mass.budget_ratio;
    sm.reference_moment_ratio = D.interface.moment_ratio;
    sm.reference_within_budget = D.interface.pass;
    sm.optimization_feasible = Opt.feasible;
    sm.within_budget = false;
    if Opt.feasible
        sm.design = Opt.design;
        sm.arm_mass_optimized_kg = Opt.mass.total_kg;
        sm.optimized_mass_ratio = Opt.budget.optimized.mass_ratio;
        sm.optimized_moment_ratio = Opt.budget.optimized.moment_ratio;
        sm.within_budget = Opt.budget.optimized.pass;
        sm.max_hand_mass_kg = Opt.budget.max_hand_mass_kg;
        sm.max_payload_kg = Opt.budget.max_payload_kg;
        sm.thermal_pass = Opt.performance.thermal_pass;
        sm.tube_SF_static = Opt.performance.tube_SF_static;
        sm.tube_SF_fatigue = Opt.performance.tube_SF_fatigue;
    end
    if ~Opt.feasible
        sm.verdict = 'NO FEASIBLE DESIGN: see Opt.warnings';
    elseif ~sm.within_budget
        sm.verdict = ['DESIGN SIZED, BUT OVER THE PHASE 1 SOFT-TISSUE BUDGET: revisit payload, hand mass or ' ...
                      'attachment in Phase 1'];
    else
        sm.verdict = 'DESIGN SIZED AND WITHIN THE PHASE 1 BUDGET (preliminary)';
    end
    R.summary = sm;

    %% 4. Save
    root_out = fullfile(root, 'results');
    R.outdir = root_out;
    if ~nosave
        if exist(root_out, 'dir') ~= 7, mkdir(root_out); end
        try
            save(fullfile(root_out, 'results.mat'), 'R');
        catch err
            warning('main:save', 'Could not save results.mat: %s', err.message);
        end
        if Opt.feasible
            try
                T = Opt.dimensions;
                C = cell(numel(T), 6);
                for k = 1:numel(T)
                    if ischar(T(k).value), vs = T(k).value; else, vs = sprintf('%.4g', T(k).value); end
                    C(k, :) = {T(k).group, T(k).item, vs, T(k).unit, T(k).basis, T(k).status};
                end
                writetable(cell2table(C, 'VariableNames', {'group', 'item', 'value', 'unit', 'basis', 'status'}), ...
                    fullfile(root_out, 'design_dimensions.csv'));
            catch err
                warning('main:csv', 'Could not write design_dimensions.csv: %s', err.message);
            end
        end
    end

    %% 5. Report (generate_report.m is written separately)
    R.report_file = '';
    if ~noreport
        if exist('generate_report', 'file') == 2
            R.report_file = generate_report(R, root_out);
        elseif ~quiet
            fprintf('  generate_report.m not found: report skipped.\n');
        end
    end

    %% 6. Console summary
    if ~quiet
        fprintf('\n--- Summary ---\n');
        fprintf('Phase 1 report : %s (%.0f %% of model constants are placeholders)\n', sm.phase1_file, 100 * sm.assumed_fraction);
        fprintf('Kinematics     : %d active prosthetic DOF, max reach %.3f m\n', sm.dof_prosthesis, sm.reach_max_m);
        fprintf('Reference arm  : %.2f kg, mass x%.2f, moment x%.2f of the Phase 1 budget (%s)\n', sm.reference_arm_kg, ...
            sm.reference_mass_ratio, sm.reference_moment_ratio, ternary(sm.reference_within_budget, 'within', 'OVER'));
        if Opt.feasible
            d = sm.design;
            fprintf('Design         : tube %s %.1f x %.1f mm, shaft %s %.1f mm, pin %s %.1f mm, socket %s %.1f mm\n', ...
                d.tube_material, 1000 * d.tube_od_m, 1000 * d.tube_t_m, d.shaft_material, 1000 * d.shaft_d_m, ...
                d.pin_material, 1000 * d.pin_d_m, d.socket_material, 1000 * d.socket_t_m);
            fprintf('Safety factors : tube static %.1f, tube fatigue %.1f, thermal %s\n', sm.tube_SF_static, ...
                sm.tube_SF_fatigue, ternary(sm.thermal_pass, 'pass', 'FAIL'));
            fprintf('Optimised arm  : %.2f kg, mass x%.2f, moment x%.2f; largest hand %s kg, largest payload %s kg\n', ...
                sm.arm_mass_optimized_kg, sm.optimized_mass_ratio, sm.optimized_moment_ratio, ...
                num_or_dash(sm.max_hand_mass_kg), num_or_dash(sm.max_payload_kg));
        end
        fprintf('Warnings       : %d (see R.warnings)\n', nW);
        fprintf('Verdict        : %s\n', sm.verdict);
        if ~nosave, fprintf('Results saved  : %s\n', root_out); end
        fprintf('Total time     : %.1f s\n', sum(structfun(@(x) x, t)));
    end
end

%% =============================== local functions ===============================
function [out, dt] = run_step(name, fh, quiet)
    t0 = tic;
    try
        out = fh();
    catch err
        where = '';
        if ~isempty(err.stack), where = sprintf(' (%s, line %d)', err.stack(1).name, err.stack(1).line); end
        error('main:stepFailed', 'Step "%s" failed: %s%s', name, err.message, where);
    end
    dt = toc(t0);
    if ~quiet, fprintf('  [%-12s] done in %.2f s\n', name, dt); end
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end

function s = num_or_dash(v)
    if isnan(v), s = 'none'; else, s = sprintf('%.3f', v); end
end