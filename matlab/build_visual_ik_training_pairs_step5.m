function TRAIN = build_visual_ik_training_pairs_step5(varargin)
%BUILD_VISUAL_IK_TRAINING_PAIRS_STEP5
% Build paper-style visual IK training tensors from the Step-4 babbling dataset.
%
% Input channel order (paper-style):
%   channel 1 = desired next image I_{i+1}
%   channel 2 = actuator image I_{q_i}
%   channel 3 = current image I_i
%
% Label:
%   Y(k,:) = q_{i+1}
%
% Usage:
%   TRAIN = build_visual_ik_training_pairs_step5();
%
% Outputs saved in:
%   step5_visual_ik_pairs/
%       visual_ik_pairs.mat
%       visual_ik_pairs_table.csv

    p = inputParser;
    addParameter(p, 'data_file', fullfile('step4_babbling_dataset','babbling_dataset.mat'));
    addParameter(p, 'out_dir', 'step5_visual_ik_pairs');
    addParameter(p, 'img_size', 128);
    addParameter(p, 'split_seed', 1);
    addParameter(p, 'train_fraction', 0.10); % paper text says 10% train / 90% test
    parse(p, varargin{:});
    R = p.Results;

    if ~exist(R.data_file, 'file')
        error('Could not find %s', R.data_file);
    end

    S = load(R.data_file, 'DATA');
    DATA = S.DATA;

    if isfield(DATA, 'params')
        P = DATA.params;
    elseif exist('robot_params.mat', 'file')
        tmp = load('robot_params.mat', 'P');
        P = tmp.P;
    else
        P = build_params_static_shape_control();
        save('robot_params.mat', 'P');
    end

    if ~exist(R.out_dir, 'dir'), mkdir(R.out_dir); end

    nPairs = height(DATA.pairs_table);
    H = R.img_size;
    W = R.img_size;

    % Preallocate tensors
    X_uint8 = zeros(H, W, 3, nPairs, 'uint8');
    X = zeros(H, W, 3, nPairs, 'single');
    Y = zeros(nPairs, P.num_channels, 'single');

    meta = cell(nPairs, 1);

    for k = 1:nPairs
        row = DATA.pairs_table(k,:);

        I_i   = DATA.pair_images_current{k};
        I_ip1 = DATA.pair_images_next{k};

        q_i = [row.q1_i; row.q2_i; row.q3_i; row.q4_i; row.q5_i; row.q6_i];
        q_ip1 = [row.q1_ip1; row.q2_ip1; row.q3_ip1; row.q4_ip1; row.q5_ip1; row.q6_ip1];

        Iq_i = encode_actuator_image_step5(q_i, P, 'img_size', R.img_size, 'as_uint8', true);

        Xi = cat(3, uint8(I_ip1), uint8(Iq_i), uint8(I_i));

        X_uint8(:,:,:,k) = Xi;
        X(:,:,:,k) = single(Xi);
        Y(k,:) = single(q_ip1(:)).';

        meta{k,1} = { ...
            k, ...
            row.frame_i, row.frame_ip1, ...
            row.time_i, row.time_ip1, ...
            row.img_i{1}, row.img_ip1{1}, ...
            q_i(1), q_i(2), q_i(3), q_i(4), q_i(5), q_i(6), ...
            q_ip1(1), q_ip1(2), q_ip1(3), q_ip1(4), q_ip1(5), q_ip1(6)};
    end

    meta = vertcat(meta{:});
    T = cell2table(meta, 'VariableNames', { ...
        'pair_id','frame_i','frame_ip1','time_i','time_ip1','img_i','img_ip1', ...
        'q1_i','q2_i','q3_i','q4_i','q5_i','q6_i', ...
        'q1_ip1','q2_ip1','q3_ip1','q4_ip1','q5_ip1','q6_ip1'});

    % Paper-style unusual split: 10% train / 90% test
    rng(R.split_seed);
    idx = randperm(nPairs);
    nTrain = max(1, round(R.train_fraction * nPairs));
    train_idx = idx(1:nTrain);
    test_idx  = idx(nTrain+1:end);

    TRAIN.X_uint8 = X_uint8;
    TRAIN.X = X;
    TRAIN.Y = Y;
    TRAIN.table = T;
    TRAIN.train_idx = train_idx(:);
    TRAIN.test_idx = test_idx(:);
    TRAIN.params = P;
    TRAIN.settings = R;
    TRAIN.source_data_file = R.data_file;

    save(fullfile(R.out_dir, 'visual_ik_pairs.mat'), 'TRAIN', '-v7.3');
    writetable(T, fullfile(R.out_dir, 'visual_ik_pairs_table.csv'));

    fprintf('\n=== STEP 5 VISUAL IK TRAINING PAIRS COMPLETE ===\n');
    fprintf('Source babbling file : %s\n', R.data_file);
    fprintf('Pairs encoded        : %d\n', nPairs);
    fprintf('Tensor size X        : [%d %d %d %d]\n', size(X,1), size(X,2), size(X,3), size(X,4));
    fprintf('Target size Y        : [%d %d]\n', size(Y,1), size(Y,2));
    fprintf('Train / test         : %d / %d\n', numel(train_idx), numel(test_idx));
    fprintf('Output folder        : %s\n', R.out_dir);
    fprintf('MAT file             : %s\n', fullfile(R.out_dir, 'visual_ik_pairs.mat'));
    fprintf('=================================================\n\n');
end
