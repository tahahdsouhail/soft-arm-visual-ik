function preview_reference_shape_library_step3(DB, idx)
%PREVIEW_REFERENCE_SHAPE_LIBRARY_STEP3
% Preview one saved sample from the Step-3 reference library.
%
% Usage:
%   load('step3_reference_library/reference_shape_library.mat','DB');
%   preview_reference_shape_library_step3(DB, 1)

    if nargin < 2
        idx = 1;
    end

    if idx < 1 || idx > height(DB.table)
        error('idx must be between 1 and %d', height(DB.table));
    end

    row = DB.table(idx,:);
    I   = DB.images{idx};
    out = DB.shapes{idx};

    figure('Color','w','Name',sprintf('Reference shape %d', idx));

    subplot(1,2,1);
    imshow(I, []);
    title(sprintf('ID %d | %s', row.id, string(row.family)), 'Interpreter', 'none');

    subplot(1,2,2);
    hold on; grid on; axis equal;
    view(35,25);
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
    title('Reduced scaffold geometry');

    for d = 1:numel(out.disk_rings)
        ring = out.disk_rings{d};
        plot3(ring(1,:), ring(2,:), ring(3,:), 'LineWidth', 1.0);
    end

    plot3(out.disk_pos(:,1), out.disk_pos(:,2), out.disk_pos(:,3), ...
        'k.-', 'LineWidth', 2, 'MarkerSize', 18);

    plot3(out.disk_pos(1,1), out.disk_pos(1,2), out.disk_pos(1,3), ...
        'go', 'MarkerSize', 10, 'LineWidth', 2);
    plot3(out.disk_pos(end,1), out.disk_pos(end,2), out.disk_pos(end,3), ...
        'ro', 'MarkerSize', 10, 'LineWidth', 2);

    q = [row.q1 row.q2 row.q3 row.q4 row.q5 row.q6];
    txt = sprintf('q = [%.0f %.0f %.0f %.0f %.0f %.0f] N', q);
    text(out.disk_pos(end,1), out.disk_pos(end,2), out.disk_pos(end,3), txt, ...
        'VerticalAlignment', 'bottom');
end