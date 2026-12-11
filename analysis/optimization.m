function Opt = optimization(cfg, K, D, S, Mt, Th, F, varargin)
% OPTIMIZATION  Weight, dimension, material and actuator optimisation, and the design-dimension table for CAD.
%
%   Opt = optimization(cfg, K, D, S, Mt, Th, F)
%   Opt = optimization(cfg, K, D, S, Mt, Th, F, opt)     opt = struct overriding any field of Opt.opt
%   Opt = optimization(..., 'quiet')
%
% Inputs: K kinematics, D dynamics, S structural, Mt materials, Th thermal, F fatigue (all with default options).
%
% What is optimised
%   1. Actuators   gear ratio of each wrist joint and the grip drive: minimum motor + gearbox mass, subject to the
%                  maximum motor speed (placeholder motor / gearbox models: replace with a catalogue).
%   2. Structure   forearm tube outer diameter (grid) and one material per part (tube, shaft, pin, socket), by
%                  enumeration. Objective: structural mass + complexity penalty per extra material.
%                  Constraints: static and fatigue safety factors (structural.m / fatigue.m re-run at every
%                  diameter), thermal pass, corrosion and wear scores, actuator packaging.
%   3. Hand        finger link thickness from the grip force (static + fatigue), palm and finger dimensions
%                  from the anatomy.
%   4. Mass check  rolled-up arm mass against the Phase 1 soft-tissue budget, largest hand mass and payload that fit.
%
% Main outputs
%   Opt.actuators    sized actuators (peak torque, speed, ratio, motor and gearbox size, mass)
%   Opt.design       chosen diameter, materials, thicknesses, masses
%   Opt.dimensions   struct array of every estimated dimension (group, item, value, unit, basis, status)
%   Opt.table        same as a MATLAB table (writetable(Opt.table, 'dimensions.csv'))
%   Opt.mass, Opt.budget, Opt.performance, Opt.candidates, Opt.warnings

    quiet = any(cellfun(@(a) ischar(a) && strcmpi(a, 'quiet'), varargin));
    ovr = struct();
    for i = 1:numel(varargin)
        if isstruct(varargin{i}), ovr = varargin{i}; end
    end
    b   = cfg.bio;
    dsg = cfg.design;
    W   = {};

    %% 0. Options (PLACEHOLDERS: replace with catalogue data and decisions)
    opt.eta_gear                  = D.opt.eta_gear;
    opt.motor_torque_density_Nm_m3 = 1.0e3;    % continuous motor torque per motor volume
    opt.motor_peak_to_cont        = 3;         % peak / continuous torque ratio of the motor
    opt.motor_aspect              = 1.5;       % motor length / diameter
    opt.motor_density             = 5500;      % kg/m^3, motor as a whole
    opt.motor_min_diameter_m      = 6e-3;
    opt.motor_speed_max_rad_s     = 10000 * 2 * pi / 60;
    opt.gear_torque_density_Nm_m3 = 5e4;       % gearbox output torque per volume
    opt.gear_density              = 4000;      % kg/m^3, gearbox as a whole
    opt.gear_aspect               = 1.0;       % gearbox length / diameter
    opt.stage_ratio_max           = 5;         % maximum ratio per stage
    opt.stage_penalty             = 0.2;       % extra gearbox volume per additional stage
    opt.N_max                     = 2000;      % maximum reduction ratio
    opt.grip_lever_m              = 0.04;      % lever from the grip actuator to the fingertip
    opt.clearance_m               = 0.5e-3;    % radial clearance of a motor pocket
    opt.housing_mass_factor       = 0.3;       % bearings, fasteners, covers as a fraction of shaft+pin+actuators
    opt.min_corrosion_score       = 2;         % sweat exposure; scores from materials.m (4 excellent .. 1 poor)
    opt.min_wear_score_shaft      = 2;         % sliding parts; 'poor' needs a coating (set to 1 to allow it)
    opt.complexity_penalty_kg     = 0.003;     % cost of each extra distinct material, in kg equivalent
    opt.n_od                      = 10;        % tube outer-diameter grid points
    opt.min_od_fraction           = 0.6;       % smallest tube OD as a fraction of the intact wrist diameter
    opt.liner_density             = 1100;      % kg/m^3, silicone liner
    opt.hand_mass_kg              = NaN;       % NaN = Phase 1 reference hand mass (hand not designed here)
    opt.n_fingers_loaded          = 2;         % fingers sharing one grip contact
    opt.finger_width_ratio        = 0.2;       % finger width / hand breadth
    opt.palm_thickness_ratio      = 0.45;      % palm thickness / hand breadth
    opt.phalanx_ratio             = [0.45 0.30 0.25];
    opt.mount_bolt_m              = 2e-3;
    f = fieldnames(ovr);
    for i = 1:numel(f), opt.(f{i}) = ovr.(f{i}); end
    Opt.opt = opt;

    mats = cfg.materials;
    n    = numel(mats);
    corr = [Mt.table.corrosion_score];
    wear = [Mt.table.wear_score];
    sf_req = dsg.sf_fatigue;
    duty = D.opt.duty;

    %% 1. Actuators: gear ratio that minimises motor + gearbox mass
    act = [];
    for k = 1:numel(D.joints)
        a = size_actuator(D.joints(k).torque_peak_Nm, D.joints(k).omega_rad_s, opt, duty);
        a.name = D.joints(k).name;
        act = [act, a]; %#ok<AGROW>
    end
    ag = size_actuator(D.grip.force_N * opt.grip_lever_m, D.grip.closing_speed_m_s / opt.grip_lever_m, opt, duty);
    ag.name = 'grip';
    act = [act, ag];
    Opt.actuators = act;
    an = {act.name};
    irot = find(strcmp(an, 'wrist_rotation'), 1);
    iflx = find(strcmp(an, 'wrist_flexion'), 1);
    D_rot = 0;  L_rot = 0;  D_flx = 0;
    if ~isempty(irot), D_rot = act(irot).module_D_m;  L_rot = act(irot).module_L_m; end
    if ~isempty(iflx), D_flx = act(iflx).module_D_m; end
    od_act = D_rot + 2 * (dsg.min_wall_m + opt.clearance_m);     % tube must hold the rotation actuator

    %% 2. Structure: tube outer diameter grid x material per part
    od_hi = S.opt.D_out_m;
    od_lo = max(od_act, opt.min_od_fraction * b.anthropometry_wrist_diameter_m);
    if od_lo >= od_hi
        ods = od_hi;
        W{end+1} = sprintf('Actuator packaging (%.1f mm) leaves no diameter range: using the default tube OD %.1f mm.', ...
            1000 * od_lo, 1000 * od_hi);
    else
        ods = linspace(od_lo, od_hi, opt.n_od);
    end

    best.J = inf;
    cand = struct('od_m', {}, 'J_kg', {}, 'feasible', {});
    for q = 1:numel(ods)
        od = ods(q);
        if abs(od - S.opt.D_out_m) < 1e-9
            Sq = S;  Fq = F;  Tq = Th;
        else
            oS = S.opt;   oS.D_out_m = od;
            Sq = structural(cfg, D, oS, 'quiet');
            Fq = fatigue(cfg, D, Sq, F.opt, 'quiet');
            Tq = thermal(cfg, D, Sq, Th.opt, 'quiet');
        end
        mt = inf(1, n);  ms = inf(1, n);  mpn = inf(1, n);  mk = inf(1, n);
        for i = 1:n
            r = Sq.results(i);  fr = Fq.results(i);
            okc = corr(i) >= opt.min_corrosion_score;
            if okc && r.feasible && fr.tube.SF >= sf_req && Tq.results(i).pass
                mt(i) = r.mass_tube_kg;
            end
            if okc && wear(i) >= opt.min_wear_score_shaft
                ms(i)  = fr.shaft.mass_adjusted_kg;
                mpn(i) = fr.pin.mass_adjusted_kg;
            end
            if okc, mk(i) = r.socket.mass_kg; end
        end
        Jq = inf;
        for iT = find(isfinite(mt))
            for iS = find(isfinite(ms))
                for iP = find(isfinite(mpn))
                    for iK = find(isfinite(mk))
                        nd = numel(unique([iT iS iP iK]));
                        Jv = mt(iT) + ms(iS) + mpn(iP) + mk(iK) + opt.complexity_penalty_kg * (nd - 1);
                        if Jv < Jq, Jq = Jv; end
                        if Jv < best.J
                            best = struct('J', Jv, 'od', od, 'iT', iT, 'iS', iS, 'iP', iP, 'iK', iK, ...
                                          'S', Sq, 'F', Fq, 'Th', Tq);
                        end
                    end
                end
            end
        end
        cand(q).od_m = od;  cand(q).J_kg = Jq;  cand(q).feasible = isfinite(Jq);
    end
    Opt.candidates = cand;

    if isinf(best.J)
        Opt.feasible = false;  Opt.design = [];
        W{end+1} = ['No material and diameter combination meets all constraints: relax the corrosion / wear scores, ' ...
            'check thermal and fatigue results, or revisit the loads.'];
        Opt.warnings = W;
        if ~quiet, fprintf('[optimization] NO FEASIBLE DESIGN\n  warning: %s\n', W{end}); end
        return
    end
    Opt.feasible = true;
    Sb = best.S;  Fb = best.F;  Tb = best.Th;

    %% 3. Chosen design
    rT = Sb.results(best.iT);
    rS = Fb.results(best.iS);
    rP = Fb.results(best.iP);
    rK = Sb.results(best.iK);
    des.tube_material   = mats(best.iT).name;
    des.shaft_material  = mats(best.iS).name;
    des.pin_material    = mats(best.iP).name;
    des.socket_material = mats(best.iK).name;
    des.n_distinct_materials = numel(unique([best.iT best.iS best.iP best.iK]));
    des.tube_od_m   = best.od;
    des.tube_t_m    = rT.tube.t_m;
    des.tube_id_m   = rT.tube.Di_m;
    des.tube_length_m = Sb.geometry.tube_length_m;
    des.tube_governing = rT.tube.governing;
    des.shaft_d_m   = rS.shaft.d_required_m;
    des.pin_d_m     = rP.pin.d_required_m;
    des.socket_t_m  = rK.socket.t_m;
    des.mass_tube_kg   = rT.mass_tube_kg;
    des.mass_shaft_kg  = rS.shaft.mass_adjusted_kg;
    des.mass_pin_kg    = rP.pin.mass_adjusted_kg;
    des.mass_socket_kg = rK.socket.mass_kg;
    des.mass_structure_kg = des.mass_tube_kg + des.mass_shaft_kg + des.mass_pin_kg + des.mass_socket_kg;
    des.objective_kg = best.J;
    Opt.design = des;

    Opt.performance.tube_SF_static   = rT.SF_static;
    Opt.performance.tube_SF_fatigue  = Fb.results(best.iT).tube.SF;
    Opt.performance.shaft_SF_fatigue = max(rS.shaft.SF, sf_req);      % at the required diameter
    Opt.performance.pin_SF_fatigue   = max(rP.pin.SF, sf_req);
    Opt.performance.tip_deflection_m = rT.deflection_m;
    Opt.performance.twist_deg        = rT.twist_deg;
    Opt.performance.thermal_pass     = Tb.results(best.iT).pass;
    Opt.performance.skin_temp_C      = Tb.results(best.iT).T_skin_C;

    %% 4. Hand and fingers (sized from the grip force; the hand itself is not designed here)
    Lf = b.anthropometry_middle_finger_length_m;
    wf = opt.finger_width_ratio * b.anthropometry_hand_breadth_m;
    Fn = D.grip.force_N / opt.n_fingers_loaded;
    Mf = Fn * Lf;                                        % bending moment at the finger root
    N_tot = F.cycles.total;
    mf = inf(1, n);  hf = zeros(1, n);
    for i = 1:n
        cv = F.results(i).curve;
        sig_N = min(cv.S1000 * (N_tot / 1e3) ^ cv.b, cv.su);
        h_st = sqrt(6 * Mf * S.opt.Kt * dsg.sf_static / (wf * mats(i).sigma_y_Pa));
        h_fa = sqrt(6 * Mf * F.Kf * sf_req / (wf * sig_N));               % treated as fully reversed: conservative
        hf(i) = ceil(max([h_st, h_fa, dsg.min_wall_m]) / 1e-4 - 1e-9) * 1e-4;
        if corr(i) >= opt.min_corrosion_score, mf(i) = mats(i).rho * wf * hf(i) * Lf; end
    end
    if all(isinf(mf)), mf = [mats.rho] .* wf .* hf .* Lf; end
    [mf_best, i_f] = min(mf);
    hand.finger_material = mats(i_f).name;
    hand.finger_thickness_m = hf(i_f);
    hand.finger_width_m = wf;
    hand.finger_length_m = Lf;
    hand.phalanx_lengths_m = opt.phalanx_ratio / sum(opt.phalanx_ratio) * Lf;
    hand.finger_mass_kg = mf_best;
    hand.palm_length_m = b.anthropometry_hand_length_m - Lf;
    hand.palm_breadth_m = b.anthropometry_hand_breadth_m;
    hand.palm_thickness_m = opt.palm_thickness_ratio * b.anthropometry_hand_breadth_m;
    hand.finger_tip_load_N = Fn;
    Opt.hand = hand;

    %% 5. Mass roll-up and Phase 1 budget
    c  = cfg.arm.components;  nm = {c.name};  mref = [c.mass_kg];  xref = [c.position_m];
    ie = find(strcmp(nm, 'electronics_battery'), 1);
    ih = find(strcmp(nm, 'hand'), 1);
    m_elec = 0;  x_elec = 0;
    if ~isempty(ie), m_elec = mref(ie);  x_elec = xref(ie); end
    m_hand = mref(ih);  x_hand = xref(ih);
    if ~isnan(opt.hand_mass_kg), m_hand = opt.hand_mass_kg; end
    xw = D.sections(strcmp({D.sections.name}, 'wrist')).x_m;
    ri = S.geometry.socket_inner_radius_m;
    Ls = S.geometry.socket_length_m;
    m_liner = opt.liner_density * 2 * pi * ri * Ls * b.interface_liner_thickness_m;
    joint_acts = act(~strcmp(an, 'grip'));
    m_acts = 0;  if ~isempty(joint_acts), m_acts = sum([joint_acts.mass_kg]); end
    m_hw = opt.housing_mass_factor * (des.mass_shaft_kg + des.mass_pin_kg + m_acts);
    m_wrist = des.mass_shaft_kg + des.mass_pin_kg + m_acts + m_hw;

    mass.names = {'socket_structure', 'socket_liner', 'electronics_battery', 'forearm_tube', 'wrist_unit', 'hand'};
    mass.kg    = [des.mass_socket_kg, m_liner, m_elec, des.mass_tube_kg, m_wrist, m_hand];
    mass.x_m   = [0, 0, x_elec, xw / 2, xw, x_hand];
    mass.total_kg = sum(mass.kg);
    mass.reference_total_kg = sum(mref);
    mass.note = 'Electronics and hand use the Phase 1 reference values (not designed here).';
    Opt.mass = mass;

    mp = D.opt.payload_kg;  xg = D.opt.grip_x_m;  df = D.opt.dynamic_factor;  alpha = K.swing.alpha_rad_s2;
    Opt.budget.reference = budget_check(cfg, mref, xref, mp, xg, df, alpha);
    Opt.budget.optimized = budget_check(cfg, mass.kg, mass.x_m, mp, xg, df, alpha);
    best_mh = NaN;
    for mh = 0:0.005:1.0
        m2 = mass.kg;  m2(6) = mh;
        if budget_check(cfg, m2, mass.x_m, mp, xg, df, alpha).pass, best_mh = mh; end
    end
    best_mp = NaN;
    for mp2 = 0:0.005:2.0
        if budget_check(cfg, mass.kg, mass.x_m, mp2, xg, df, alpha).pass, best_mp = mp2; end
    end
    Opt.budget.max_hand_mass_kg = best_mh;                % with the required payload
    Opt.budget.max_payload_kg   = best_mp;                % with the current masses

    %% 6. Packaging checks
    L_flx_axial = D_flx;                                  % flexion actuator sits across the axis
    wrist_unit_len = L_rot + L_flx_axial + 2 * dsg.min_wall_m;
    avail = K.space.distal_forearm_m;
    Opt.packaging.wrist_unit_length_m = wrist_unit_len;
    Opt.packaging.available_length_m  = avail;
    Opt.packaging.fits_length = wrist_unit_len <= avail;
    Opt.packaging.flexion_module_vs_palm = D_flx <= hand.palm_thickness_m;
    xw_anat = b.anthropometry_forearm_length_m - Ls / 2;  % wrist position if the socket centre is mid residual limb
    Opt.packaging.wrist_x_phase1_m = xw;
    Opt.packaging.wrist_x_anatomical_m = xw_anat;

    %% 7. Dimension table (input to SolidWorks)
    T = struct('group', {}, 'item', {}, 'value', {}, 'unit', {}, 'basis', {}, 'status', {});
    mm = 1000;
    T = add_item(T, 'anatomy', 'upper arm length', mm * b.anthropometry_upper_arm_length_m, 'mm', 'intact side (own limb)', 'reference');
    T = add_item(T, 'anatomy', 'upper arm diameter', mm * b.anthropometry_upper_arm_diameter_m, 'mm', 'intact side (own limb)', 'reference');
    T = add_item(T, 'anatomy', 'forearm length', mm * b.anthropometry_forearm_length_m, 'mm', 'intact side, target for the prosthesis', 'reference');
    T = add_item(T, 'anatomy', 'forearm diameter', mm * b.anthropometry_forearm_diameter_m, 'mm', 'intact side, cosmetic envelope', 'reference');
    T = add_item(T, 'anatomy', 'wrist diameter', mm * b.anthropometry_wrist_diameter_m, 'mm', 'intact side', 'reference');
    T = add_item(T, 'socket', 'inner diameter', mm * 2 * ri, 'mm', 'Phase 1 socket geometry', 'from Phase 1');
    T = add_item(T, 'socket', 'wall thickness', mm * des.socket_t_m, 'mm', 'hoop stress / minimum wall', 'computed');
    T = add_item(T, 'socket', 'outer diameter', mm * 2 * (ri + des.socket_t_m), 'mm', 'inner + 2 x wall', 'computed');
    T = add_item(T, 'socket', 'length', mm * Ls, 'mm', 'residual limb length', 'from Phase 1');
    T = add_item(T, 'socket', 'liner thickness', mm * b.interface_liner_thickness_m, 'mm', 'Phase 1', 'from Phase 1');
    T = add_item(T, 'socket', 'material', des.socket_material, '', 'optimisation', 'computed');
    T = add_item(T, 'forearm tube', 'outer diameter', mm * des.tube_od_m, 'mm', 'optimised, wrist diameter minus cover', 'computed');
    T = add_item(T, 'forearm tube', 'wall thickness', mm * des.tube_t_m, 'mm', ['governed by ' strrep(des.tube_governing, '_', ' ')], 'computed');
    T = add_item(T, 'forearm tube', 'inner diameter', mm * des.tube_id_m, 'mm', 'outer - 2 x wall', 'computed');
    T = add_item(T, 'forearm tube', 'length (socket centre to wrist axis)', mm * des.tube_length_m, 'mm', 'Phase 1 wrist position', 'check');
    T = add_item(T, 'forearm tube', 'material', des.tube_material, '', 'optimisation', 'computed');
    T = add_item(T, 'wrist', 'rotation shaft diameter', mm * des.shaft_d_m, 'mm', 'static and fatigue sizing', 'computed');
    T = add_item(T, 'wrist', 'rotation shaft length', mm * S.opt.shaft_length_m, 'mm', 'placeholder', 'placeholder');
    T = add_item(T, 'wrist', 'rotation shaft material', des.shaft_material, '', 'optimisation', 'computed');
    T = add_item(T, 'wrist', 'flexion pin diameter', mm * des.pin_d_m, 'mm', 'static and fatigue sizing', 'computed');
    T = add_item(T, 'wrist', 'flexion pin span', mm * S.opt.pin_span_m, 'mm', '0.8 x wrist diameter', 'placeholder');
    T = add_item(T, 'wrist', 'flexion pin material', des.pin_material, '', 'optimisation', 'computed');
    T = add_item(T, 'wrist', 'wrist unit length required', mm * wrist_unit_len, 'mm', 'rotation actuator + flexion actuator + walls', 'estimate');
    T = add_item(T, 'wrist', 'length available distal to socket', mm * avail, 'mm', 'intact forearm length - residual limb', 'estimate');
    T = add_item(T, 'wrist', 'rotation range', K.joints(4).range_deg, 'deg', 'Phase 1 joint limits', 'user supplied');
    T = add_item(T, 'wrist', 'flexion range', K.joints(5).range_deg, 'deg', 'Phase 1 joint limits', 'user supplied');
    for k = 1:numel(act)
        a = act(k);
        g = ['actuator: ' strrep(a.name, '_', ' ')];
        T = add_item(T, g, 'reduction ratio', a.N, ':1', sprintf('%d stage(s), motor %.0f rpm', a.stages, a.motor_speed_rad_s * 60 / (2 * pi)), 'estimate');
        T = add_item(T, g, 'output torque (peak)', a.tau_out_Nm, 'N*m', 'dynamics.m', 'computed');
        T = add_item(T, g, 'motor diameter x length', sprintf('%.1f x %.1f', mm * a.motor_D_m, mm * a.motor_L_m), 'mm', 'torque-density model', 'estimate');
        T = add_item(T, g, 'gearbox diameter x length', sprintf('%.1f x %.1f', mm * a.gear_D_m, mm * a.gear_L_m), 'mm', 'torque-density model', 'estimate');
        T = add_item(T, g, 'mount pocket diameter', mm * (a.module_D_m + 2 * opt.clearance_m), 'mm', 'module + clearance', 'estimate');
        T = add_item(T, g, 'mount pocket depth', mm * a.module_L_m, 'mm', 'motor + gearbox length', 'estimate');
        T = add_item(T, g, 'mass', 1000 * a.mass_kg, 'g', 'motor + gearbox model', 'estimate');
    end
    T = add_item(T, 'actuator mounting', 'fastener size', 1000 * opt.mount_bolt_m, 'mm (M)', 'placeholder', 'placeholder');
    T = add_item(T, 'hand', 'palm length', mm * hand.palm_length_m, 'mm', 'hand length - middle finger', 'computed');
    T = add_item(T, 'hand', 'palm breadth', mm * hand.palm_breadth_m, 'mm', 'intact side', 'reference');
    T = add_item(T, 'hand', 'palm thickness', mm * hand.palm_thickness_m, 'mm', 'ratio of breadth', 'placeholder');
    T = add_item(T, 'hand', 'finger length', mm * hand.finger_length_m, 'mm', 'intact middle finger', 'reference');
    T = add_item(T, 'hand', 'finger width', mm * hand.finger_width_m, 'mm', 'ratio of breadth', 'placeholder');
    T = add_item(T, 'hand', 'finger link thickness', mm * hand.finger_thickness_m, 'mm', 'grip force, static + fatigue', 'computed');
    T = add_item(T, 'hand', 'phalanx lengths', sprintf('%.1f / %.1f / %.1f', mm * hand.phalanx_lengths_m), 'mm', 'proportions of the finger', 'placeholder');
    T = add_item(T, 'hand', 'finger material', hand.finger_material, '', 'lightest that passes', 'computed');
    T = add_item(T, 'hand', 'grip aperture', mm * cfg.req.grip_aperture_m, 'mm', 'requirement', 'placeholder');
    Opt.dimensions = T;
    try
        Opt.table = struct2table(T);
    catch
        Opt.table = [];
    end

    %% 8. Warnings
    bo = Opt.budget.optimized;
    if ~bo.pass
        W{end+1} = sprintf(['Optimised arm + payload %.2f kg at CoM %.0f mm is %.2fx the soft-tissue mass budget ' ...
            '(%.2f kg), moment x%.2f, pull x%.2f. Reduce hand/electronics mass, move mass proximally, lower the payload, ' ...
            'or change the attachment in Phase 1.'], bo.m_total_kg, 1000 * bo.com_m, bo.mass_ratio, bo.mass_limit_kg, ...
            bo.moment_ratio, bo.pull_ratio);
        if isnan(best_mh)
            W{end+1} = 'Even with a massless hand the required payload does not fit the Phase 1 budget.';
        else
            W{end+1} = sprintf('Largest hand mass that fits with the required payload: %.3f kg.', best_mh);
        end
        W{end+1} = sprintf('Largest payload that fits with these masses: %.3f kg (required %.3f kg).', best_mp, mp);
    end
    if ~Opt.packaging.fits_length
        W{end+1} = sprintf('Wrist unit needs %.0f mm but only %.0f mm is available distal to the socket.', ...
            1000 * wrist_unit_len, 1000 * avail);
    end
    if ~Opt.packaging.flexion_module_vs_palm
        W{end+1} = sprintf('Flexion actuator module (%.0f mm) is thicker than the palm (%.0f mm).', 1000 * D_flx, ...
            1000 * hand.palm_thickness_m);
    end
    if abs(xw - xw_anat) > 0.02
        W{end+1} = sprintf(['Phase 1 wrist position (%.0f mm from the socket centre) differs from the anatomical estimate ' ...
            '(%.0f mm, assumes the socket centre is mid residual limb): update the Phase 1 arm scenario.'], ...
            1000 * xw, 1000 * xw_anat);
    end
    W{end+1} = ['Motor and gearbox sizes come from placeholder torque-density models: pick real parts from a catalogue. ' ...
        'Hand, electronics, battery, fasteners and cosmetic cover are not optimised.'];
    Opt.warnings = W;

    %% 9. Console summary
    if ~quiet
        fprintf('[optimization] objective %.3f kg: tube %s OD %.1f x %.1f mm, shaft %s %.1f mm, pin %s %.1f mm, socket %s %.1f mm\n', ...
            des.objective_kg, des.tube_material, 1000 * des.tube_od_m, 1000 * des.tube_t_m, des.shaft_material, ...
            1000 * des.shaft_d_m, des.pin_material, 1000 * des.pin_d_m, des.socket_material, 1000 * des.socket_t_m);
        for k = 1:numel(act)
            fprintf('  actuator %-15s %.3f N*m @ %.2f rad/s -> %.0f:1 (%d st), motor %.1f x %.1f mm, %.0f g\n', ...
                act(k).name, act(k).tau_out_Nm, act(k).omega_out_rad_s, act(k).N, act(k).stages, ...
                1000 * act(k).motor_D_m, 1000 * act(k).motor_L_m, 1000 * act(k).mass_kg);
        end
        fprintf('[optimization] arm %.3f kg (reference %.3f kg); with payload %.3f kg, budget %.3f kg (x%.2f)\n', ...
            mass.total_kg, mass.reference_total_kg, bo.m_total_kg, bo.mass_limit_kg, bo.mass_ratio);
        fprintf('[optimization] design dimensions:\n');
        for k = 1:numel(T)
            if ischar(T(k).value), vs = T(k).value; else, vs = sprintf('%.2f', T(k).value); end
            fprintf('  %-26s %-38s %12s %-6s %s\n', T(k).group, T(k).item, vs, T(k).unit, T(k).status);
        end
        for i = 1:numel(W), fprintf('  warning: %s\n', W{i}); end
    end
end

%% =============================== local functions ===============================
function T = add_item(T, group, item, value, unit, basis, status)
    T(end+1) = struct('group', group, 'item', item, 'value', value, 'unit', unit, 'basis', basis, 'status', status);
end

function a = size_actuator(tau_out, omega_out, opt, duty)
% Choose the reduction ratio that minimises motor + gearbox mass (placeholder torque-density models).
    omega_out = max(omega_out, eps);
    N_hi  = max(1, min(opt.N_max, opt.motor_speed_max_rad_s / omega_out));
    Ngrid = logspace(0, log10(N_hi), 80);
    V_min = pi / 4 * opt.motor_min_diameter_m ^ 2 * opt.motor_aspect * opt.motor_min_diameter_m;
    best_mass = inf;
    for N = Ngrid
        tau_pk = tau_out / (N * opt.eta_gear);                              % motor peak torque
        tau_ct = max(sqrt(duty) * tau_pk, tau_pk / opt.motor_peak_to_cont); % motor continuous torque (RMS or peak rating)
        V_m = max(tau_ct / opt.motor_torque_density_Nm_m3, V_min);
        D_m = (4 * V_m / (pi * opt.motor_aspect)) ^ (1 / 3);
        L_m = opt.motor_aspect * D_m;
        stages = max(0, ceil(log(N) / log(opt.stage_ratio_max) - 1e-9));
        if stages > 0
            V_g = tau_out / opt.gear_torque_density_Nm_m3 * (1 + opt.stage_penalty * (stages - 1));
            D_g = (4 * V_g / (pi * opt.gear_aspect)) ^ (1 / 3);
            L_g = opt.gear_aspect * D_g;
        else
            V_g = 0;  D_g = 0;  L_g = 0;
        end
        mass = opt.motor_density * V_m + opt.gear_density * V_g;
        if mass < best_mass - 1e-12
            best_mass = mass;
            a = struct('name', '', 'N', N, 'stages', stages, 'tau_out_Nm', tau_out, 'omega_out_rad_s', omega_out, ...
                'motor_speed_rad_s', N * omega_out, 'motor_torque_peak_Nm', tau_pk, 'motor_torque_cont_Nm', tau_ct, ...
                'motor_D_m', D_m, 'motor_L_m', L_m, 'gear_D_m', D_g, 'gear_L_m', L_g, ...
                'module_D_m', max(D_m, D_g), 'module_L_m', L_m + L_g, 'mass_kg', mass);
        end
    end
end

function bc = budget_check(cfg, m, x, mp, xg, df, alpha)
% Phase 1 soft-tissue budget check for a set of masses m at positions x (from the socket centre) plus the payload.
    G = 9.80665;
    m_tot = sum(m) + mp;
    d_tot = (sum(m .* x) + mp * xg) / m_tot;
    lim   = cfg.limits.max_total_mass_at_com(d_tot);
    I_arm = sum(m .* x .^ 2);
    M_peak = df * G * (sum(m .* x) + mp * xg) + (I_arm + mp * xg ^ 2) * alpha;
    bc.m_total_kg = m_tot;
    bc.com_m = d_tot;
    bc.mass_limit_kg = lim;
    bc.mass_ratio = m_tot / lim;
    bc.moment_Nm = M_peak;
    bc.moment_ratio = M_peak / cfg.limits.moment_max_nm;
    bc.pull_N = df * G * m_tot;
    bc.pull_ratio = bc.pull_N / cfg.limits.pull_max_n;
    bc.pass = bc.mass_ratio <= 1 && bc.moment_ratio <= 1 && bc.pull_ratio <= 1;
end