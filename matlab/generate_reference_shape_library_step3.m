function DB = generate_reference_shape_library_step3(varargin)
%GENERATE_REFERENCE_SHAPE_LIBRARY_STEP3
% Build a small reference shape library from the reduced scaffold.
%
% This is NOT the final 12,000 s babbling dataset from the paper.
% It is a controlled bridge step that:
%   1) sweeps the 6 channels with structured inputs,
%   2) generates reference shapes/images,
%   3) saves everything in one folder for inspection.
%
% Usage:
%   DB = generate_reference_shape_library_step3();
%   DB = generate_reference_shape_library_step3('levels', [0 30 60 90 120 150]);
%
% Output folder structure (created if needed):
%   step3_reference_library/
%       images/
%       reference_shape_library.mat
%       reference_shape_table.csv

    p = inputParser;
    addParameter(p, 'levels', [0 30 60 90 120 150]);
    addParameter(p, 'img_size', 128);
    addParameter(p, 'out_dir', 'step3_reference_library');
    parse(p, varargin{:});
    R = p.Results;

    if exist('robot_params.mat', 'file')
        S = load('robot_params.mat', 'P');
        P = S.P;
    else
        P = build_params_static_shape_control();
        save('robot_params.mat', 'P');
    end

    if ~exist(R.out_dir, 'dir'), mkdir(R.out_dir); end
    img_dir = fullfile(R.out_dir, 'images');
    if ~exist(img_dir, 'dir'), mkdir(img_dir); end

    levels = R.levels(:).';
    records = {};
    images = {};
    shapes = {};

    sample_id = 0;

    % ------------------------------------------------------------
    % Family A: single-channel sweeps (one of six channels active)
    % ------------------------------------------------------------
    for ch = 1:P.num_channels
        for a = levels
            q = zeros(P.num_channels,1);
            q(ch) = a;
            sample_id = sample_id + 1;
            [records, images, shapes] = add_sample(sample_id, sprintf('single_ch%d', ch), q, P, R, img_dir, records, images, shapes);
        end
    end

    % ------------------------------------------------------------------
    % Family B: section triplets [a 0 0], [0 a 0], [0 0 a], [a a a]
    % mirrored across the two sections.
    % ------------------------------------------------------------------
    base_patterns = {
        [1 0 0], 'basis100';
        [0 1 0], 'basis010';
        [0 0 1], 'basis001';
        [1 1 1], 'uniform111'};

    for pidx = 1:size(base_patterns,1)
        pat = base_patterns{pidx,1};
        pname = base_patterns{pidx,2};
        for a = levels
            s1 = a * pat(:);
            s2 = zeros(3,1);
            q = [s1; s2];
            sample_id = sample_id + 1;
            [records, images, shapes] = add_sample(sample_id, sprintf('sec1_%s', pname), q, P, R, img_dir, records, images, shapes);

            q = [zeros(3,1); s1];
            sample_id = sample_id + 1;
            [records, images, shapes] = add_sample(sample_id, sprintf('sec2_%s', pname), q, P, R, img_dir, records, images, shapes);
        end
    end

    % ------------------------------------------------------------------
    % Family C: coordinated two-section patterns to produce S-like shapes
    % ------------------------------------------------------------------
    paired_patterns = {
        [1 0 0  0 1 0], 'paired_14';
        [1 0 0  0 0 1], 'paired_15';
        [0 1 0  1 0 0], 'paired_24';
        [0 1 0  0 0 1], 'paired_26';
        [0 0 1  1 0 0], 'paired_34';
        [0 0 1  0 1 0], 'paired_35';
        [1 1 1  1 1 1], 'uniform_both'};

    for pidx = 1:size(paired_patterns,1)
        pat = paired_patterns{pidx,1}(:);
        pname = paired_patterns{pidx,2};
        for a = levels
            q = a * pat;
            sample_id = sample_id + 1;
            [records, images, shapes] = add_sample(sample_id, pname, q, P, R, img_dir, records, images, shapes);
        end
    end

    % ------------------------------------------------------------------
    % Family D: a small random structured bank for diversity
    % ------------------------------------------------------------------
    rng(1);
    nRand = 60;
    for k = 1:nRand
        q = zeros(P.num_channels,1);
        active = randperm(P.num_channels, randi([2 4]));
        q(active) = levels(randi(numel(levels), [numel(active), 1]));
        sample_id = sample_id + 1;
        [records, images, shapes] = add_sample(sample_id, 'random_structured', q, P, R, img_dir, records, images, shapes);
    end

    % Pack output.
    T = cell2table(records, 'VariableNames', ...
        {'id','family','q1','q2','q3','q4','q5','q6','tip_x','tip_y','tip_z','img_file'});

    DB.table = T;
    DB.images = images;
    DB.shapes = shapes;
    DB.params = P;
    DB.out_dir = R.out_dir;

    save(fullfile(R.out_dir, 'reference_shape_library.mat'), 'DB', '-v7.3');
    writetable(T, fullfile(R.out_dir, 'reference_shape_table.csv'));

    fprintf('\n=== STEP 3 REFERENCE SHAPE LIBRARY COMPLETE ===\n');
    fprintf('Samples saved : %d\n', height(T));
    fprintf('Folder        : %s\n', R.out_dir);
    fprintf('Images folder : %s\n', img_dir);
    fprintf('MAT file      : %s\n', fullfile(R.out_dir, 'reference_shape_library.mat'));
    fprintf('CSV table     : %s\n', fullfile(R.out_dir, 'reference_shape_table.csv'));
    fprintf('===============================================\n\n');
end

function [records, images, shapes] = add_sample(sample_id, family, q, P, R, img_dir, records, images, shapes)
    out = arm_static_forward_step2_tuned(q, P);
    I = render_shape_binary_image_step3(out, P, 'img_size', R.img_size);

    img_name = sprintf('shape_%04d_%s.png', sample_id, family);
    img_path = fullfile(img_dir, img_name);
    imwrite(I, img_path);

    tip = out.disk_pos(end,:);
    records(end+1,:) = {sample_id, family, q(1), q(2), q(3), q(4), q(5), q(6), tip(1), tip(2), tip(3), img_name}; %#ok<AGROW>
    images{end+1,1} = I; %#ok<AGROW>
    shapes{end+1,1} = out; %#ok<AGROW>
end
