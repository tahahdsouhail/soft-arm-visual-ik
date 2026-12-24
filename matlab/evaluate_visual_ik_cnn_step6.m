function evaluate_visual_ik_cnn_step6(varargin)
%EVALUATE_VISUAL_IK_CNN_STEP6
% Visual inspection of the trained CNN on a few train/test samples.
%
% Usage:
%   evaluate_visual_ik_cnn_step6();
%   evaluate_visual_ik_cnn_step6('sample_idx', 1, 'use_test_set', true)

    p = inputParser;
    addParameter(p, 'pairs_file', fullfile('step5_visual_ik_pairs', 'visual_ik_pairs.mat'));
    addParameter(p, 'net_file', fullfile('step6_visual_ik_net', 'visual_ik_net_step6.mat'));
    addParameter(p, 'sample_idx', 1);
    addParameter(p, 'use_test_set', true);
    parse(p, varargin{:});
    R = p.Results;

    S1 = load(R.pairs_file, 'TRAIN');
    TRAIN = S1.TRAIN;

    S2 = load(R.net_file, 'RESULT');
    RESULT = S2.RESULT;
    net = RESULT.net;

    if R.use_test_set
        idx_pool = TRAIN.test_idx(:);
        pool_name = 'test';
    else
        idx_pool = TRAIN.train_idx(:);
        pool_name = 'train';
    end

    if isempty(idx_pool)
        error('Selected index pool is empty.');
    end

    local_idx = max(1, min(R.sample_idx, numel(idx_pool)));
    idx = idx_pool(local_idx);

    X = single(TRAIN.X(:,:,:,idx));
    if max(X(:)) <= 1.5
        Xnet = 255 * X;
    else
        Xnet = X;
    end

    y_true = TRAIN.Y(idx,:);
    y_pred = predict(net, Xnet);

    I_target  = uint8(255 * mat2gray(X(:,:,1)));
    I_act     = uint8(255 * mat2gray(X(:,:,2)));
    I_current = uint8(255 * mat2gray(X(:,:,3)));

    figure('Color','w','Name',sprintf('Visual IK sample %d (%s)', idx, pool_name));
    subplot(2,2,1); imshow(I_target, []);  title('Channel 1: target I_{i+1}');
    subplot(2,2,2); imshow(I_act, []);     title('Channel 2: actuator image I_{q_i}');
    subplot(2,2,3); imshow(I_current, []); title('Channel 3: current I_i');
    subplot(2,2,4);
    axis off;
    text(0.0, 0.90, sprintf('set: %s', pool_name), 'FontSize', 11);
    text(0.0, 0.75, sprintf('global idx: %d', idx), 'FontSize', 11);
    text(0.0, 0.57, sprintf('q_{i+1} true = [%6.2f %6.2f %6.2f %6.2f %6.2f %6.2f]', y_true), 'FontName', 'Courier');
    text(0.0, 0.39, sprintf('q_{i+1} pred = [%6.2f %6.2f %6.2f %6.2f %6.2f %6.2f]', y_pred), 'FontName', 'Courier');
    text(0.0, 0.21, sprintf('L2 error = %.4f', norm(y_pred - y_true)), 'FontSize', 11);
end
