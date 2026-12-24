function preview_closed_loop_target_step7(LOG, idx)
%PREVIEW_CLOSED_LOOP_TARGET_STEP7
% Visualize one step of the closed-loop rollout.

    if nargin < 2 || isempty(idx)
        idx = LOG.best_step;
    end

    idx = max(1, min(idx, height(LOG.table)));

    row = LOG.table(idx,:);
    I_target = LOG.target_image;
    I_now = LOG.images{idx};
    out = LOG.states{idx};

    figure('Color','w','Name',sprintf('Closed-loop rollout step %d', idx));

    subplot(2,2,1);
    imshow(I_target, []);
    title(sprintf('Target | %s', LOG.target_label), 'Interpreter', 'none');

    subplot(2,2,2);
    imshow(I_now, []);
    title(sprintf('Achieved at step %d | err = %.3f', idx, row.img_err));

    subplot(2,2,3);
    hold on; grid on; axis equal;
    view(35,25);
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
    title('Reduced scaffold geometry');
    for d = 1:numel(out.disk_rings)
        ring = out.disk_rings{d};
        plot3(ring(1,:), ring(2,:), ring(3,:), 'LineWidth', 1.0);
    end
    plot3(out.disk_pos(:,1), out.disk_pos(:,2), out.disk_pos(:,3), 'k.-', 'LineWidth', 2, 'MarkerSize', 18);
    plot3(out.disk_pos(1,1), out.disk_pos(1,2), out.disk_pos(1,3), 'go', 'MarkerSize', 10, 'LineWidth', 2);
    plot3(out.disk_pos(end,1), out.disk_pos(end,2), out.disk_pos(end,3), 'ro', 'MarkerSize', 10, 'LineWidth', 2);

    subplot(2,2,4);
    hold on; grid on;
    plot(LOG.table.step, LOG.table.img_err, 'LineWidth', 2);
    plot(idx, row.img_err, 'ro', 'MarkerSize', 8, 'LineWidth', 2);
    xlabel('Step'); ylabel('Mean absolute image error');
    title('Closed-loop error history');
end
