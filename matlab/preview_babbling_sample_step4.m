function preview_babbling_sample_step4(DATA, idx)
%PREVIEW_BABBLING_SAMPLE_STEP4
% Preview one timeline sample and one pair sample from Step 4.
%
% Usage:
%   load('step4_babbling_dataset/babbling_dataset.mat','DATA');
%   preview_babbling_sample_step4(DATA, 10)

    if nargin < 2
        idx = 10;
    end

    nT = height(DATA.timeline_table);
    if idx < 1 || idx > nT
        error('idx must be between 1 and %d', nT);
    end

    row = DATA.timeline_table(idx,:);
    I = DATA.images{idx};
    out = DATA.shapes{idx};

    figure('Color','w','Name',sprintf('Babbling frame %d', idx));

    subplot(1,2,1);
    imshow(I, []);
    title(sprintf('Frame %d | t = %.2f s', row.frame_id, row.time_sec));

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

    q = [row.q1 row.q2 row.q3 row.q4 row.q5 row.q6];
    txt = sprintf('q = [%.1f %.1f %.1f %.1f %.1f %.1f] N', q);
    text(out.disk_pos(end,1), out.disk_pos(end,2), out.disk_pos(end,3), txt, ...
        'VerticalAlignment','bottom');

    % Pair preview if possible
    if idx < height(DATA.pairs_table)
        rowp = DATA.pairs_table(idx,:);
        Ii = DATA.pair_images_current{idx};
        Ij = DATA.pair_images_next{idx};

        figure('Color','w','Name',sprintf('Babbling pair %d', idx));
        subplot(1,2,1);
        imshow(Ii, []);
        title(sprintf('I_i | frame %d', rowp.frame_i));

        subplot(1,2,2);
        imshow(Ij, []);
        title(sprintf('I_{i+1} | frame %d', rowp.frame_ip1));
    end
end