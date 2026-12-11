function K = kinematics(cfg, varargin)
% KINEMATICS  Kinematic analysis of the prosthetic arm (transradial, own elbow and shoulder kept).
%
%   K = kinematics(cfg)            cfg from config.m
%   K = kinematics(cfg, 'quiet')   no console output
%
% Kinematic chain (5 joints, base frame at the shoulder, x forward, y left, z up, arm hangs along -z):
%   1 shoulder_flexion    human       Ry(-q)   q >= 0 = flexion (arm swings forward)
%   2 shoulder_abduction  human       Rx(+q)   q >= 0 = abduction
%   3 elbow_flexion       human       Ry(-q)   q >= 0 = flexion
%   4 wrist_rotation      prosthesis  Rz(q)    negative = pronation, positive = supination (config.m sign)
%   5 wrist_flexion       prosthesis  Ry(q)    negative = flexion,   positive = extension  (config.m sign)
% Joints that are disabled in cfg.req.joints are locked at 0.
%
% Main outputs
%   K.dof        degrees of freedom (prosthesis, grip, whole chain)
%   K.L          segment lengths (upper arm, forearm to wrist, hand)
%   K.space      length available distal to the socket for wrist + hand
%   K.joints     name, source, limits, speed, enabled flag
%   K.workspace  reach, bounding box, hull volume, point clouds
%   K.wrist      wrist-only tip cloud and maximum tilt angle
%   K.motion     joint speed / acceleration requirements (input to dynamics.m)
%   K.fk, K.ik   function handles: forward kinematics, numerical inverse kinematics (position only)
%   K.assumptions, K.warnings

    quiet = any(cellfun(@(a) ischar(a) && strcmpi(a, 'quiet'), varargin));
    b = cfg.bio;
    W = {};

    %% 1. Geometry (intact-side anthropometry is the symmetry target of the prosthesis)
    L.upper = b.anthropometry_upper_arm_length_m;       % shoulder -> elbow
    L.fore  = b.anthropometry_forearm_length_m;         % elbow -> wrist centre
    L.hand  = b.anthropometry_hand_length_m;            % wrist centre -> fingertip
    if any(isnan([L.upper, L.fore, L.hand]))
        error('kinematics:missingInput', 'Upper arm, forearm and hand length are required (Phase 1 anthropometry).');
    end

    % Length left for the wrist and hand mounting after the residual limb + socket (assumes the
    % residual limb length in Phase 1 is measured from the elbow).
    K.space.distal_forearm_m = L.fore - b.limb_length_m;
    if K.space.distal_forearm_m <= 0
        W{end+1} = 'Residual limb is as long as the intact forearm: no room for a wrist unit (check limb length).';
    end

    %% 2. Joints and limits
    names  = {'shoulder_flexion', 'shoulder_abduction', 'elbow_flexion', 'wrist_rotation', 'wrist_flexion'};
    source = {'human', 'human', 'human', 'prosthesis', 'prosthesis'};
    qlim   = zeros(5, 2);                               % [min max] in degrees
    qlim(1, :) = [0, b.joint_limits_shoulder_flexion_max_deg];
    qlim(2, :) = [0, b.joint_limits_shoulder_abduction_max_deg];
    qlim(3, :) = [0, b.joint_limits_elbow_flexion_max_deg];
    active = false(5, 1);  active(1:3) = true;
    speed  = zeros(5, 1);                               % deg/s, prosthesis joints only

    Jp = cfg.req.joints;
    for k = 1:numel(Jp)
        idx = find(strcmp(names, Jp(k).name), 1);
        if ~isempty(idx) && strcmp(Jp(k).type, 'revolute') && Jp(k).enabled
            qlim(idx, :) = Jp(k).rom_deg;
            active(idx)  = true;
            speed(idx)   = Jp(k).speed_deg_s;
        end
    end
    if any(isnan(qlim(:)))
        error('kinematics:missingInput', 'Joint limits contain NaN (Phase 1 joint limits missing).');
    end

    for i = 1:5
        K.joints(i).name    = names{i};
        K.joints(i).source  = source{i};
        K.joints(i).enabled = active(i);
        K.joints(i).limits_deg = qlim(i, :);
        K.joints(i).range_deg  = qlim(i, 2) - qlim(i, 1);
        K.joints(i).speed_deg_s = speed(i);
    end

    %% 3. Degrees of freedom
    isProsthesisRevolute = active & strcmp(source(:), 'prosthesis');
    K.dof.prosthesis_active = nnz(isProsthesisRevolute);
    K.dof.grip              = double(any(strcmp({Jp.type}, 'grip') & [Jp.enabled]));
    K.dof.prosthesis_total  = K.dof.prosthesis_active + K.dof.grip;
    K.dof.chain_active      = nnz(active);              % human shoulder/elbow joints + prosthesis joints
    K.L = L;

    %% 4. Workspace of the fingertip (Monte Carlo over the joint limits)
    n = 20000;
    s = rng;  rng(1, 'twister');                        % reproducible, global RNG state restored below
    X = rand(n, 5);
    rng(s);
    Q = repmat(qlim(:, 1)', n, 1) + X .* repmat((qlim(:, 2) - qlim(:, 1))', n, 1);

    P = zeros(n, 3);
    for i = 1:n
        P(i, :) = tip_position(Q(i, :), L)';
    end
    Q0 = Q;  Q0(:, 4:5) = 0;                            % same sampling with the wrist locked
    P0 = zeros(n, 3);
    for i = 1:n
        P0(i, :) = tip_position(Q0(i, :), L)';
    end

    R = sqrt(sum(P .^ 2, 2));
    K.workspace.n_samples     = n;
    K.workspace.max_reach_m   = max(R);
    K.workspace.min_reach_m   = min(R);
    K.workspace.straight_arm_m = L.upper + L.fore + L.hand;
    K.workspace.bbox_min_m    = min(P, [], 1);
    K.workspace.bbox_max_m    = max(P, [], 1);
    K.workspace.hull_volume_m3         = hull_volume(P);
    K.workspace.hull_volume_locked_m3  = hull_volume(P0);
    K.workspace.wrist_gain_pct = 100 * (K.workspace.hull_volume_m3 / K.workspace.hull_volume_locked_m3 - 1);
    K.workspace.points_m = P;
    K.workspace.q_deg    = Q;
    K.workspace.note = 'Joint limits are applied independently, so the hull is an upper bound of the real workspace.';

    %% 5. Wrist-only tip cloud (relative to the wrist centre)
    [PSI, TH] = meshgrid(linspace(qlim(4, 1), qlim(4, 2), 41), linspace(qlim(5, 1), qlim(5, 2), 41));
    Pw = zeros(numel(PSI), 3);
    for i = 1:numel(PSI)
        T = rot_z(deg2rad(PSI(i))) * rot_y(deg2rad(TH(i))) * trans(0, 0, -L.hand);
        Pw(i, :) = T(1:3, 4)';
    end
    K.wrist.tip_points_m   = Pw;
    K.wrist.max_tilt_deg   = max(abs(qlim(5, :)));
    K.wrist.rotation_range_deg = qlim(4, 2) - qlim(4, 1);
    K.wrist.tip_speed_flex_m_s = deg2rad(speed(5)) * L.hand;    % tip speed from wrist flexion

    %% 6. Motion requirements for dynamics.m
    t_acc = 0.25;                                       % s, time to reach the joint speed (PLACEHOLDER)
    m = 0;
    for i = 4:5
        if active(i)
            m = m + 1;
            K.motion(m).name         = names{i};
            K.motion(m).omega_rad_s  = deg2rad(speed(i));
            K.motion(m).alpha_rad_s2 = deg2rad(speed(i)) / t_acc;
            K.motion(m).range_deg    = qlim(i, 2) - qlim(i, 1);
            K.motion(m).t_full_range_s = (qlim(i, 2) - qlim(i, 1)) / max(speed(i), eps);
        end
    end
    if m == 0, K.motion = struct('name', {}, 'omega_rad_s', {}, 'alpha_rad_s2', {}, 'range_deg', {}, 't_full_range_s', {}); end
    K.swing.omega_rad_s  = cfg.req.arm_swing_speed_rad_s;     % whole-arm swing about the socket (Phase 1)
    K.swing.alpha_rad_s2 = cfg.req.arm_swing_accel_rad_s2;

    %% 7. Function handles
    K.fk = @(q_deg) fk_frames(q_deg, L);                % structure of 4x4 transforms (elbow, wrist, tip)
    K.ik = @(target_xyz, varargin) ik_solve(target_xyz, qlim, active, L, varargin{:});

    %% 8. Assumptions and warnings
    K.assumptions = { ...
        'Segment lengths equal the intact-side anthropometry (symmetric prosthesis).', ...
        'Shoulder is modelled as flexion then abduction (Ry*Rx); extension and adduction are ignored.', ...
        'Wrist deviation (radial/ulnar) is not part of the prosthesis chain (not enabled in config.m).', ...
        sprintf('Joint acceleration = speed / %.2f s (placeholder acceleration time).', t_acc)};
    if K.dof.prosthesis_active < 2
        W{end+1} = 'Fewer than 2 active prosthetic wrist DOF: reach is limited to the elbow and shoulder.';
    end
    if K.workspace.wrist_gain_pct < 1
        W{end+1} = 'The wrist adds almost no workspace volume (expected: it mainly adds orientation).';
    end
    K.warnings = W;

    if ~quiet
        fprintf('[kinematics] active prosthesis DOF: %d (+%d grip), chain DOF: %d\n', ...
            K.dof.prosthesis_active, K.dof.grip, K.dof.chain_active);
        fprintf('[kinematics] L upper/fore/hand = %.3f / %.3f / %.3f m, room distal to socket = %.3f m\n', ...
            L.upper, L.fore, L.hand, K.space.distal_forearm_m);
        for i = 1:5
            fprintf('  %-19s %-10s [%7.1f %7.1f] deg  %s\n', names{i}, source{i}, qlim(i, 1), qlim(i, 2), ...
                ternary(active(i), 'active', 'locked'));
        end
        fprintf('[kinematics] reach %.3f..%.3f m (straight arm %.3f m), hull volume %.3f m^3 (wrist gain %.1f %%)\n', ...
            K.workspace.min_reach_m, K.workspace.max_reach_m, K.workspace.straight_arm_m, ...
            K.workspace.hull_volume_m3, K.workspace.wrist_gain_pct);
        for i = 1:numel(W), fprintf('  warning: %s\n', W{i}); end
    end
end

%% =============================== local functions ===============================
function out = ternary(c, a, b)
    if c, out = a; else, out = b; end
end

function T = trans(x, y, z)
    T = eye(4);  T(1:3, 4) = [x; y; z];
end

function T = rot_x(a)
    T = eye(4);  T(2:3, 2:3) = [cos(a) -sin(a); sin(a) cos(a)];
end

function T = rot_y(a)
    T = eye(4);  T([1 3], [1 3]) = [cos(a) sin(a); -sin(a) cos(a)];
end

function T = rot_z(a)
    T = eye(4);  T(1:2, 1:2) = [cos(a) -sin(a); sin(a) cos(a)];
end

function F = fk_frames(q_deg, L)
    q = deg2rad(q_deg(:));
    T_el  = rot_y(-q(1)) * rot_x(q(2)) * trans(0, 0, -L.upper) * rot_y(-q(3));    % elbow frame
    T_wr  = T_el * trans(0, 0, -L.fore) * rot_z(q(4)) * rot_y(q(5));              % wrist frame
    T_tip = T_wr * trans(0, 0, -L.hand);                                          % fingertip frame
    F.elbow = T_el;  F.wrist = T_wr;  F.tip = T_tip;
end

function p = tip_position(q_deg, L)
    F = fk_frames(q_deg, L);
    p = F.tip(1:3, 4);
end

function Jm = jac_position(q_deg, L, free)
    h  = 1e-3;                                          % deg
    p0 = tip_position(q_deg, L);
    Jm = zeros(3, numel(free));
    for k = 1:numel(free)
        qh = q_deg;  qh(free(k)) = qh(free(k)) + h;
        Jm(:, k) = (tip_position(qh, L) - p0) / deg2rad(h);                      % m/rad
    end
end

function [q, err_m, ok] = ik_solve(target, qlim, active, L, q_init)
% Damped least-squares IK, position only, multi-start, joint limits enforced by clamping.
    target = target(:);
    free   = find(active)';
    s = rng;  rng(2, 'twister');
    starts = cell(1, 15);
    if nargin >= 5 && ~isempty(q_init), starts{1} = q_init(:)'; else, starts{1} = mean(qlim, 2)'; end
    for k = 2:15
        starts{k} = (qlim(:, 1) + rand(5, 1) .* (qlim(:, 2) - qlim(:, 1)))';
    end
    rng(s);

    best_err = inf;  best_q = starts{1};
    for k = 1:numel(starts)
        q = min(max(starts{k}, qlim(:, 1)'), qlim(:, 2)');
        for it = 1:200
            e = target - tip_position(q, L);
            if norm(e) < 1e-4, break; end
            Jm = jac_position(q, L, free);
            dq = Jm' * ((Jm * Jm' + 0.05 ^ 2 * eye(3)) \ e);                     % rad
            q(free) = q(free) + rad2deg(dq)';
            q = min(max(q, qlim(:, 1)'), qlim(:, 2)');
        end
        err = norm(target - tip_position(q, L));
        if err < best_err, best_err = err;  best_q = q; end
        if best_err < 1e-4, break; end
    end
    q = best_q;  err_m = best_err;  ok = best_err < 1e-3;
end

function v = hull_volume(P)
    try
        [~, v] = convhulln(P);
    catch
        v = NaN;
    end
end