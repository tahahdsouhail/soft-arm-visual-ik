function out = arm_static_forward_step2_tuned(q, P)
%ARM_STATIC_FORWARD_STEP2_TUNED
% Tuned version of the Step-1 reduced quasi-static model.
%
% Purpose:
% - preserve the paper topology
% - keep the same 6-channel / 2-section mapping
% - reduce unrealistically large per-gap rotations
% - make the scaffold more useful before full Simscape build
%
% Usage:
%   P = build_params_static_shape_control();
%   out = arm_static_forward_step2_tuned([120;25;25;25;120;25], P);

    if nargin < 2
        error('Usage: out = arm_static_forward_step2_tuned(q, P)');
    end

    if numel(q) ~= P.num_channels
        error('q must be %d-by-1.', P.num_channels);
    end

    % -------- Tuning constants for the reduced scaffold --------
    bending_scale = 0.12;   % << main fix: reduce rx, ry strongly
    axial_scale   = 0.60;   % mild reduction of axial compression
    max_rot_rad   = 0.12;   % clamp each gap rotation to sane range
    min_gap_frac  = 0.35;   % prevent excessive compression
    % ----------------------------------------------------------

    % Clamp forces
    q = min(max(q(:), P.actuation.q_min_N), P.actuation.q_max_N);

    nG = P.num_gaps;
    nD = P.num_disks;
    L  = P.geom.gap_length_m;
    k  = P.spring.k_N_per_m;

    % Local attachment coordinates
    xy = P.geom.attach_pts_local(:,1:2);   % 3x2
    x  = xy(:,1);
    y  = xy(:,2);

    % Small-deformation map:
    % delta_j = dz - y_j*rx + x_j*ry
    A = [ones(3,1), -y, x];

    T = zeros(4,4,nD);
    T(:,:,1) = eye(4);

    disk_pos = zeros(nD,3);
    gap_state = repmat(struct( ...
        'forces',[],'dz',0,'rx',0,'ry',0, ...
        'section',0,'channels',[]), nG, 1);

    for g = 1:nG
        ch = P.channel_map(g,:);
        f  = q(ch);

        % Force-driven spring compression
        delta = -(f(:) / k);

        % Solve local generalized displacement
        gen = A \ delta;

        dz_raw = gen(1);
        rx_raw = gen(2);
        ry_raw = gen(3);

        % Tuned reduced-model scaling
        dz = axial_scale * dz_raw;
        rx = bending_scale * rx_raw;
        ry = bending_scale * ry_raw;

        % Clamp rotation to avoid explosive curvature
        rx = max(min(rx,  max_rot_rad), -max_rot_rad);
        ry = max(min(ry,  max_rot_rad), -max_rot_rad);

        % Prevent impossible over-compression
        min_gap = min_gap_frac * L;
        dz = max(dz, min_gap - L);

        Rloc = rotx_local(rx) * roty_local(ry);
        tloc = [0; 0; L + dz];

        Tloc = [Rloc, tloc; 0 0 0 1];
        T(:,:,g+1) = T(:,:,g) * Tloc;

        disk_pos(g+1,:) = T(1:3,4,g+1).';

        gap_state(g).forces   = f(:).';
        gap_state(g).dz       = dz;
        gap_state(g).rx       = rx;
        gap_state(g).ry       = ry;
        gap_state(g).section  = ceil(g / P.gaps_per_section);
        gap_state(g).channels = ch;
    end

    % Disk rings for plotting
    nPts = 60;
    th = linspace(0, 2*pi, nPts);
    ringLocal = [ ...
        P.geom.disk_radius_m*cos(th); ...
        P.geom.disk_radius_m*sin(th); ...
        zeros(1,nPts); ...
        ones(1,nPts)];

    disk_rings = cell(nD,1);
    for d = 1:nD
        W = T(:,:,d) * ringLocal;
        disk_rings{d} = W(1:3,:);
    end

    out.q_clamped  = q;
    out.disk_pos   = disk_pos;
    out.T          = T;
    out.gap_state  = gap_state;
    out.disk_rings = disk_rings;
end

function R = rotx_local(a)
    ca = cos(a); sa = sin(a);
    R = [1 0 0; 0 ca -sa; 0 sa ca];
end

function R = roty_local(a)
    ca = cos(a); sa = sin(a);
    R = [ca 0 sa; 0 1 0; -sa 0 ca];
end