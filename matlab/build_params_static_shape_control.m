function P = build_params_static_shape_control()
%BUILD_PARAMS_STATIC_SHAPE_CONTROL
% Step-1 parameter scaffold for reproducing the simulation arm in
% "Static Shape Control of Soft Continuum Robots Using Deep Visual Inverse Kinematic Models".
%
% This file does NOT build the Simulink model automatically.
% It defines a clean, paper-consistent parameter structure for the robot model:
%   - 10 rigid disks
%   - 2 sections
%   - 5 module gaps per section
%   - 3 compliant links (spring-damper elements) per gap
%   - 6 actuator channels total (3 per section)
%
% Output:
%   P  struct with geometry, spring, damping, channel-map, and naming data.
%
% Suggested usage:
%   P = build_params_static_shape_control();
%   save('robot_params.mat','P');
%
% Then in Simulink/Simscape, use P to wire the model.
%
% Notes:
% - Paper-fixed values kept here:
%       spring stiffness = 10e3 N/m
%       damping          = 10   N*s/m
%       force limits     = [0, 150] N
% - Missing geometric values are reconstruction choices intended to produce
%   a stable, visibly bending quasi-static arm.
%
% Authoring style: explicit and traceable.

%% -------------------------
% 1) Top-level model settings
% --------------------------
P.model_name              = 'continuum_arm_10disk';
P.num_sections            = 2;
P.gaps_per_section        = 5;
P.num_gaps                = P.num_sections * P.gaps_per_section;   % = 10 gaps
P.num_disks               = P.num_gaps + 1;                        % base disk + 10 moving disks = 11 physical frames
P.num_channels_per_section= 3;
P.num_channels            = P.num_sections * P.num_channels_per_section; % = 6
P.num_links_per_gap       = 3;

% IMPORTANT:
% The paper language says "10 modules" grouped into "2 sections of 5 modules".
% For implementation in a serial chain, the cleanest choice is to interpret
% each module interface as one compliant gap. That yields 10 compliant gaps.
% If you prefer exactly 10 moving disks instead, you can adapt this to:
%   num_disks = 10, num_gaps = 9
% But the scaffold below uses 10 compliant gaps because it matches the
% 2x5 grouping most directly.

%% -------------------------------------------
% 2) Reconstruction geometry (tunable, not paper-fixed)
% --------------------------------------------
P.geom.disk_radius_m      = 0.015;   % 15 mm, reconstruction choice
P.geom.disk_thickness_m   = 0.004;   % 4 mm
P.geom.gap_length_m       = 0.025;   % 25 mm center-to-center spacing
P.geom.attach_radius_m    = 0.012;   % spring attachment circle radius
P.geom.section_boundary_after_gap = 5; % section-1 = gaps 1:5, section-2 = gaps 6:10

% Three attachment points at 120 degrees around each disk.
P.geom.attach_angles_deg  = [0, 120, 240];
P.geom.attach_angles_rad  = deg2rad(P.geom.attach_angles_deg);

% Attachment points in local disk coordinates.
P.geom.attach_pts_local = zeros(3,3); % [x y z] for each of 3 links
for j = 1:3
    th = P.geom.attach_angles_rad(j);
    P.geom.attach_pts_local(j,:) = [ ...
        P.geom.attach_radius_m * cos(th), ...
        P.geom.attach_radius_m * sin(th), ...
        0];
end

%% -------------------------
% 3) Disk inertial properties
% --------------------------
% Reconstruction choices. Start simple and tune only if needed.
P.disk.mass_kg            = 0.020;   % 20 g per moving disk, reconstruction choice
P.disk.Ixx_kgm2           = 1.0e-6;
P.disk.Iyy_kgm2           = 1.0e-6;
P.disk.Izz_kgm2           = 1.6e-6;

%% -------------------------
% 4) Spring-damper parameters
% --------------------------
% These are paper-fixed values.
P.spring.k_N_per_m        = 10e3;    % 10 kN/m
P.spring.c_Ns_per_m       = 10;      % 10 N*s/m
P.actuation.q_min_N       = 0;
P.actuation.q_max_N       = 150;

% Optional small preload / nominal length choices for initialization.
P.spring.rest_length_m    = P.geom.gap_length_m;
P.spring.preload_N        = 0;

%% -------------------------
% 5) Gravity / mounting
% --------------------------
% The paper states gravity points from base to tip to emulate downward mounting.
% In Simscape you may realize this by rotating the world/base frame so the arm's
% local +Z axis aligns with the gravity direction.
P.gravity.vector_world_mps2 = [0 0 -9.81];
P.gravity.comment = ['Set base/world orientation so the arm axis is aligned with gravity ' ...
                     'as intended by the paper.'];

%% -------------------------
% 6) Gap-by-gap channel map
% --------------------------
% Same-index links within each section share a common actuation channel.
% Section 1: channels 1,2,3
% Section 2: channels 4,5,6
%
% channel_map(gap_idx, link_idx) -> actuator channel number
P.channel_map = zeros(P.num_gaps, P.num_links_per_gap);
for g = 1:P.num_gaps
    sec = gap_to_section(g, P.gaps_per_section);
    ch_offset = (sec - 1) * P.num_channels_per_section;
    P.channel_map(g,:) = ch_offset + (1:P.num_links_per_gap);
end

%% -------------------------
% 7) Names for Simulink blocks/signals
% --------------------------
P.names.gap = arrayfun(@(g) sprintf('Gap_%02d',g), 1:P.num_gaps, 'UniformOutput', false);
P.names.disk = arrayfun(@(d) sprintf('Disk_%02d',d), 1:P.num_disks, 'UniformOutput', false);
P.names.channel = arrayfun(@(c) sprintf('u_%d',c), 1:P.num_channels, 'UniformOutput', false);

% Per-gap per-link naming table.
P.names.link = cell(P.num_gaps, P.num_links_per_gap);
for g = 1:P.num_gaps
    for j = 1:P.num_links_per_gap
        P.names.link{g,j} = sprintf('G%02d_L%d', g, j);
    end
end

%% -------------------------
% 8) Recommended joint-DOF interpretation
% --------------------------
P.kinematics.allowed_relative_dofs = {'Pz','Rx','Ry'};
P.kinematics.locked_relative_dofs  = {'Px','Py','Rz'};
P.kinematics.comment = ['Use a custom joint arrangement or equivalent constraints so each inter-disk ' ...
                        'connection effectively has translation along Z and rotations about X/Y only.'];

%% -------------------------
% 9) Suggested Simulink subsystem layout
% --------------------------
P.layout.subsystems = { ...
    'Actuation_Input_6ch', ...
    'Section_Channel_Broadcast', ...
    'Continuum_Arm_Multibody', ...
    'Renderer_Camera', ...
    'Image_Postprocess', ...
    'Logging'};

%% -------------------------
% 10) Gap table for quick inspection
% --------------------------
P.gap_table = struct([]);
for g = 1:P.num_gaps
    sec = gap_to_section(g, P.gaps_per_section);
    P.gap_table(g).gap_index = g;
    P.gap_table(g).section   = sec;
    P.gap_table(g).disk_a    = g;
    P.gap_table(g).disk_b    = g + 1;
    P.gap_table(g).channels  = P.channel_map(g,:);
    P.gap_table(g).links     = P.names.link(g,:);
end

%% -------------------------
% 11) Console summary
% --------------------------
fprintf('\n=== Static Shape Control robot parameter scaffold ===\n');
fprintf('Disks                : %d\n', P.num_disks);
fprintf('Compliant gaps       : %d\n', P.num_gaps);
fprintf('Sections             : %d\n', P.num_sections);
fprintf('Gaps per section     : %d\n', P.gaps_per_section);
fprintf('Links per gap        : %d\n', P.num_links_per_gap);
fprintf('Actuator channels    : %d\n', P.num_channels);
fprintf('k                    : %.1f N/m\n', P.spring.k_N_per_m);
fprintf('c                    : %.1f N*s/m\n', P.spring.c_Ns_per_m);
fprintf('Force range          : [%.1f, %.1f] N\n', P.actuation.q_min_N, P.actuation.q_max_N);
fprintf('Gap length           : %.3f m\n', P.geom.gap_length_m);
fprintf('Attachment radius    : %.3f m\n', P.geom.attach_radius_m);
fprintf('Attach angles (deg)  : [%g %g %g]\n', P.geom.attach_angles_deg);
fprintf('===============================================\n\n');

end

function sec = gap_to_section(g, gaps_per_section)
sec = ceil(g / gaps_per_section);
end
