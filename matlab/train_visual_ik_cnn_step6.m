function RESULT = train_visual_ik_cnn_step6(varargin)
%TRAIN_VISUAL_IK_CNN_STEP6
% Train the first CNN regressor for the visual IK mapping.
%
% Usage:
%   RESULT = train_visual_ik_cnn_step6();
%
% Quick smoke test:
%   RESULT = train_visual_ik_cnn_step6('max_epochs', 50, 'mini_batch_size', 16);
%
% Paper-like training:
%   RESULT = train_visual_ik_cnn_step6('max_epochs', 1500, 'initial_learn_rate', 0.005);

    p = inputParser;
    addParameter(p, 'pairs_file', fullfile('step5_visual_ik_pairs', 'visual_ik_pairs.mat'));
    addParameter(p, 'out_dir', 'step6_visual_ik_net');
    addParameter(p, 'max_epochs', 150);
    addParameter(p, 'mini_batch_size', 32);
    addParameter(p, 'initial_learn_rate', 0.005);
    addParameter(p, 'learn_drop_factor', 0.99);
    addParameter(p, 'learn_drop_period', 100);
    addParameter(p, 'validation_frequency', 10);
    addParameter(p, 'seed', 1);
    parse(p, varargin{:});
    R = p.Results;

    rng(R.seed);

    if ~exist(R.out_dir, 'dir')
        mkdir(R.out_dir);
    end

    S = load(R.pairs_file, 'TRAIN');
    TRAIN = S.TRAIN;

    X = single(TRAIN.X);
    if max(X(:)) <= 1.5
        % Keep a paper-consistent "no normalization" regime in raw image scale.
        X = 255 * X;
    end
    Y = single(TRAIN.Y);

    train_idx = TRAIN.train_idx(:)';
    test_idx  = TRAIN.test_idx(:)';

    XTrain = X(:,:,:,train_idx);
    YTrain = Y(train_idx,:);
    XTest  = X(:,:,:,test_idx);
    YTest  = Y(test_idx,:);

    inputSize = size(XTrain,1:3);

    layers = [
        imageInputLayer(inputSize, 'Normalization', 'none', 'Name', 'input')

        convolution2dLayer(3, 16, 'Padding', 'same', 'Name', 'conv1')
        reluLayer('Name', 'relu1')
        maxPooling2dLayer(2, 'Stride', 2, 'Name', 'pool1')

        convolution2dLayer(3, 32, 'Padding', 'same', 'Name', 'conv2')
        reluLayer('Name', 'relu2')
        maxPooling2dLayer(2, 'Stride', 2, 'Name', 'pool2')

        convolution2dLayer(3, 64, 'Padding', 'same', 'Name', 'conv3')
        reluLayer('Name', 'relu3')
        maxPooling2dLayer(2, 'Stride', 2, 'Name', 'pool3')

        convolution2dLayer(3, 128, 'Padding', 'same', 'Name', 'conv4')
        reluLayer('Name', 'relu4')

        convolution2dLayer(3, 128, 'Padding', 'same', 'Name', 'conv5')
        reluLayer('Name', 'relu5')
        globalAveragePooling2dLayer('Name', 'gap')

        fullyConnectedLayer(64, 'Name', 'fc1')
        reluLayer('Name', 'relu_fc1')
        fullyConnectedLayer(6, 'Name', 'fc_out')
        regressionLayer('Name', 'regressionoutput')
    ];

    opts = trainingOptions('adam', ...
        'InitialLearnRate', R.initial_learn_rate, ...
        'LearnRateSchedule', 'piecewise', ...
        'LearnRateDropFactor', R.learn_drop_factor, ...
        'LearnRateDropPeriod', R.learn_drop_period, ...
        'MaxEpochs', R.max_epochs, ...
        'MiniBatchSize', R.mini_batch_size, ...
        'Shuffle', 'every-epoch', ...
        'Verbose', true, ...
        'Plots', 'training-progress', ...
        'ValidationData', {XTest, YTest}, ...
        'ValidationFrequency', R.validation_frequency, ...
        'ExecutionEnvironment', 'auto');

    net = trainNetwork(XTrain, YTrain, layers, opts);

    YHatTrain = predict(net, XTrain);
    YHatTest  = predict(net, XTest);

    metrics.train_rmse_all = sqrt(mean((YHatTrain - YTrain).^2, 'all'));
    metrics.test_rmse_all  = sqrt(mean((YHatTest  - YTest ).^2, 'all'));
    metrics.train_rmse_per_channel = sqrt(mean((YHatTrain - YTrain).^2, 1));
    metrics.test_rmse_per_channel  = sqrt(mean((YHatTest  - YTest ).^2, 1));

    RESULT.net = net;
    RESULT.layers = layers;
    RESULT.options = R;
    RESULT.metrics = metrics;
    RESULT.train_idx = train_idx;
    RESULT.test_idx = test_idx;

    save(fullfile(R.out_dir, 'visual_ik_net_step6.mat'), 'RESULT', '-v7.3');

    T = table((1:6)', metrics.train_rmse_per_channel(:), metrics.test_rmse_per_channel(:), ...
        'VariableNames', {'channel','train_rmse','test_rmse'});
    writetable(T, fullfile(R.out_dir, 'rmse_per_channel.csv'));

    fprintf('\n=== STEP 6 CNN TRAINING COMPLETE ===\n');
    fprintf('Pairs file        : %s\n', R.pairs_file);
    fprintf('Epochs            : %d\n', R.max_epochs);
    fprintf('Mini-batch        : %d\n', R.mini_batch_size);
    fprintf('Train RMSE (all)  : %.6f\n', metrics.train_rmse_all);
    fprintf('Test RMSE  (all)  : %.6f\n', metrics.test_rmse_all);
    fprintf('Output MAT        : %s\n', fullfile(R.out_dir, 'visual_ik_net_step6.mat'));
    fprintf('====================================\n\n');
end
