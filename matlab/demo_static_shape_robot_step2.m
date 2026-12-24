function demo_static_shape_robot_step2(q)
%DEMO_STATIC_SHAPE_ROBOT_STEP2
% Tuned demo for the reduced quasi-static scaffold.

    if nargin < 1 || isempty(q)
        q = [120; 25; 25; 25; 120; 25];
    end

    if exist('robot_params.mat','file')
        S = load('robot_params.mat','P');
        P = S.P;
    else
        P = build_params_static_shape_control();
    end

    out = arm_static_forward_step2_tuned(q, P);

    fprintf('\n=== STEP 2 TUNED STATIC ROBOT CHECK ===\n');
    fprintf('Input q (requested)  : [%s]\n', num2str(q(:).', '%.1f '));
    fprintf('Input q (clamped)    : [%s]\n', num2str(out.q_clamped(:).', '%.1f '));
    fprintf('Tip position [m]     : [%.4f %.4f %.4f]\n', ...
        out.disk_pos(end,1), out.disk_pos(end,2), out.disk_pos(end,3));
    fprintf('=======================================\n\n');

    for g = 1:P.num_gaps
        s = out.gap_state(g);
        fprintf(['Gap %02d | sec %d | ch [%d %d %d] | ', ...
                 'f = [%6.1f %6.1f %6.1f] N | ', ...
                 'dz = %+8.5f m | rx = %+8.5f rad | ry = %+8.5f rad\n'], ...
            g, s.section, s.channels(1), s.channels(2), s.channels(3), ...
            s.forces(1), s.forces(2), s.forces(3), s.dz, s.rx, s.ry);
    end

    figure('Color','w','Name','Static Shape Control - Step 2 Tuned Scaffold');
    hold on; grid on; axis equal;
    view(35,25);
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
    title('Step 2 tuned quasi-static scaffold');

    % Disk rings
    hRing = [];
    for d = 1:P.num_disks
        ring = out.disk_rings{d};
        h = plot3(ring(1,:), ring(2,:), ring(3,:), 'LineWidth', 1.0);
        if d == 1
            hRing = h;
        end
    end

    % Centerline
    hCenter = plot3(out.disk_pos(:,1), out.disk_pos(:,2), out.disk_pos(:,3), ...
        'k.-', 'LineWidth', 2.0, 'MarkerSize', 18);

    % Base / tip
    hBase = plot3(out.disk_pos(1,1), out.disk_pos(1,2), out.disk_pos(1,3), ...
        'go', 'MarkerSize', 10, 'LineWidth', 2);
    hTip = plot3(out.disk_pos(end,1), out.disk_pos(end,2), out.disk_pos(end,3), ...
        'ro', 'MarkerSize', 10, 'LineWidth', 2);

    % Section boundary marker
    boundaryDisk = P.gaps_per_section + 1;
    hSplit = plot3(out.disk_pos(boundaryDisk,1), out.disk_pos(boundaryDisk,2), out.disk_pos(boundaryDisk,3), ...
        'bs', 'MarkerSize', 8, 'LineWidth', 2);

    legend([hRing hCenter hBase hTip hSplit], ...
        {'disk rings','centerline','base','tip','section boundary'}, ...
        'Location','best');

    txt = {
        sprintf('q = [%s] N', num2str(out.q_clamped(:).', '%.0f ')), ...
        sprintf('tip = [%.3f, %.3f, %.3f] m', ...
        out.disk_pos(end,1), out.disk_pos(end,2), out.disk_pos(end,3))
        };
    text(out.disk_pos(end,1), out.disk_pos(end,2), out.disk_pos(end,3), ...
        txt, 'VerticalAlignment','bottom');
end