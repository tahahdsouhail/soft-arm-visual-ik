function preview_visual_ik_pair_step5(TRAIN, idx)
%PREVIEW_VISUAL_IK_PAIR_STEP5
% Preview one paper-style 3-channel training sample.
%
% Usage:
%   load('step5_visual_ik_pairs/visual_ik_pairs.mat','TRAIN');
%   preview_visual_ik_pair_step5(TRAIN, 10)

    if nargin < 2
        idx = 10;
    end

    n = size(TRAIN.X, 4);
    if idx < 1 || idx > n
        error('idx must be between 1 and %d', n);
    end

    Xi = TRAIN.X_uint8(:,:,:,idx);
    row = TRAIN.table(idx,:);
    y = TRAIN.Y(idx,:);

    figure('Color','w','Name',sprintf('Visual IK pair %d', idx));

    subplot(2,2,1);
    imshow(Xi(:,:,1), []);
    title('Channel 1: target next image I_{i+1}');

    subplot(2,2,2);
    imshow(Xi(:,:,2), []);
    title('Channel 2: actuator image I_{q_i}');

    subplot(2,2,3);
    imshow(Xi(:,:,3), []);
    title('Channel 3: current image I_i');

    subplot(2,2,4);
    axis off;
    text(0.05, 0.85, sprintf('pair id   : %d', row.pair_id), 'FontSize', 11);
    text(0.05, 0.72, sprintf('frame i   : %d', row.frame_i), 'FontSize', 11);
    text(0.05, 0.59, sprintf('frame i+1 : %d', row.frame_ip1), 'FontSize', 11);
    text(0.05, 0.46, sprintf('q_i       : [%.1f %.1f %.1f %.1f %.1f %.1f] N', ...
        row.q1_i, row.q2_i, row.q3_i, row.q4_i, row.q5_i, row.q6_i), 'FontSize', 11);
    text(0.05, 0.30, sprintf('target Y=q_{i+1}: [%.1f %.1f %.1f %.1f %.1f %.1f] N', y(1), y(2), y(3), y(4), y(5), y(6)), 'FontSize', 11);
    title('Metadata / regression target');
end
