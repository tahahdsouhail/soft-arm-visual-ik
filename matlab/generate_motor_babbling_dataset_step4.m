function DATA = generate_motor_babbling_dataset_step4(varargin)
%GENERATE_MOTOR_BABBLING_DATASET_STEP4
% Build a first motor-babbling dataset from the reduced scaffold.
%
% This is the bridge toward the paper-style dataset:
%   - piecewise force targets
%   - smooth transitions every segment
%   - sampled images
%   - saved consecutive pairs
%
% Usage:
%   DATA = generate_motor_babbling_dataset_step4();
%
% Faster test:
%   DATA = generate_motor_babbling_dataset_step4('duration_sec',300);
%
% Paper-like long run:
%   DATA = generate_motor_babbling_dataset_step4('duration_sec',12000,'sample_rate_hz',1);
%
% Output folder:
%   step4_babbling_dataset/
%       frames/
%       babbling_dataset.mat
%       babbling_pairs_table.csv
%       babbling_timeline_table.csv

    p = inputParser;
    addParameter(p, 'duration_sec', 600);          % quick default; paper-like later: 12000
    addParameter(p, 'sample_rate_hz', 1);          % paper-like
    addParameter(p, 'segment_sec', 5);             % paper-like
    addParameter(p, 'img_size', 128);              % paper-like
    addParameter(p, 'out_dir', 'step4_babbling_dataset');
    addParameter(p, 'seed', 1);
    addParameter(p, 'delta_force_max', 45);        % practical reduced-model choice
    parse(p, varargin{:});
    R = p.Results;

    if exist('robot_params.mat', 'file')
        S = load('robot_params.mat', 'P');
        P = S.P;
    else
        P = build_params_static_shape_control();
        save('robot_params.mat', 'P');
    end

    rng(R.seed);

    if ~exist(R.out_dir, 'dir'), mkdir(R.out_dir); end
    frame_dir = fullfile(R.out_dir, 'frames');
    if ~exist(frame_dir, 'dir'), mkdir(frame_dir); end

    dt = 1 / R.sample_rate_hz;
    t_vec = 0:dt:R.duration_sec;
    nT = numel(t_vec);

    % Sigmoid parameters matching the reconstruction used earlier
    sig.a = 1;
    sig.t50 = 2;
    sig.tr = 1;

    q_min = P.actuation.q_min_N;
    q_max = P.actuation.q_max_N;

    % Segment schedule
    seg_edges = 0:R.segment_sec:R.duration_sec;
    if seg_edges(end) < R.duration_sec
        seg_edges(end+1) = R.duration_sec;
    end
    nSeg = numel(seg_edges) - 1;

    % Preallocate timeline storage
    timeline = cell(nT, 1);
    images = cell(nT, 1);
    shapes = cell(nT, 1);

    % Initial actuator state
    q_start = zeros(P.num_channels, 1);
    q_goal  = q_start;
    q_prev_goal = q_goal;

    seg_idx = 1;
    seg_t0 = seg_edges(seg_idx);
    seg_t1 = seg_edges(seg_idx+1);

    frame_id = 0;

    for k = 1:nT
        t = t_vec(k);

        % Advance segment if needed
        while seg_idx < nSeg && t >= seg_edges(seg_idx+1)
            seg_idx = seg_idx + 1;
            seg_t0 = seg_edges(seg_idx);
            seg_t1 = seg_edges(seg_idx+1);
            q_prev_goal = q_goal;
            q_goal = propose_next_goal(q_prev_goal, q_min, q_max, R.delta_force_max);
        end

        tau = t - seg_t0;

        % Smooth transition within each segment
        alpha = smoothstep_sigmoid_step4(tau, sig.a, sig.t50, sig.tr);

        % For times after the main rise, keep target nearly settled
        alpha = min(max(alpha, 0), 1);

        q_now = q_prev_goal + alpha * (q_goal - q_prev_goal);
        q_now = min(max(q_now, q_min), q_max);

        % Evaluate reduced scaffold
        out = arm_static_forward_step2_tuned(q_now, P);

        % Render binary image
        I = render_shape_binary_image_step3(out, P, 'img_size', R.img_size);

        % Save image to disk
        frame_id = frame_id + 1;
        img_name = sprintf('frame_%05d.png', frame_id);
        imwrite(I, fullfile(frame_dir, img_name));

        tip = out.disk_pos(end,:);

        timeline{k,1} = { ...
            frame_id, ...
            t, ...
            seg_idx, ...
            q_now(1), q_now(2), q_now(3), q_now(4), q_now(5), q_now(6), ...
            q_goal(1), q_goal(2), q_goal(3), q_goal(4), q_goal(5), q_goal(6), ...
            tip(1), tip(2), tip(3), ...
            img_name};

        images{k,1} = I;
        shapes{k,1} = out;
    end

    timeline = vertcat(timeline{:});
    T_timeline = cell2table(timeline, 'VariableNames', { ...
        'frame_id','time_sec','segment_id', ...
        'q1','q2','q3','q4','q5','q6', ...
        'goal_q1','goal_q2','goal_q3','goal_q4','goal_q5','goal_q6', ...
        'tip_x','tip_y','tip_z','img_file'});

    % Build consecutive training-style pairs:
    %   current image I_i
    %   current q_i
    %   next image I_{i+1}
    %   next q_{i+1}
    pairs = cell(nT-1, 1);
    pair_images_current = cell(nT-1, 1);
    pair_images_next = cell(nT-1, 1);
    pair_shapes_current = cell(nT-1, 1);
    pair_shapes_next = cell(nT-1, 1);

    for k = 1:nT-1
        row_i = T_timeline(k,:);
        row_j = T_timeline(k+1,:);

        pairs{k,1} = { ...
            k, ...
            row_i.frame_id, row_j.frame_id, ...
            row_i.time_sec, row_j.time_sec, ...
            row_i.q1, row_i.q2, row_i.q3, row_i.q4, row_i.q5, row_i.q6, ...
            row_j.q1, row_j.q2, row_j.q3, row_j.q4, row_j.q5, row_j.q6, ...
            row_i.img_file{1}, row_j.img_file{1}};

        pair_images_current{k,1} = images{k};
        pair_images_next{k,1} = images{k+1};
        pair_shapes_current{k,1} = shapes{k};
        pair_shapes_next{k,1} = shapes{k+1};
    end

    pairs = vertcat(pairs{:});
    T_pairs = cell2table(pairs, 'VariableNames', { ...
        'pair_id', ...
        'frame_i','frame_ip1', ...
        'time_i','time_ip1', ...
        'q1_i','q2_i','q3_i','q4_i','q5_i','q6_i', ...
        'q1_ip1','q2_ip1','q3_ip1','q4_ip1','q5_ip1','q6_ip1', ...
        'img_i','img_ip1'});

    DATA.timeline_table = T_timeline;
    DATA.pairs_table = T_pairs;
    DATA.images = images;
    DATA.shapes = shapes;
    DATA.pair_images_current = pair_images_current;
    DATA.pair_images_next = pair_images_next;
    DATA.pair_shapes_current = pair_shapes_current;
    DATA.pair_shapes_next = pair_shapes_next;
    DATA.params = P;
    DATA.settings = R;
    DATA.out_dir = R.out_dir;

    save(fullfile(R.out_dir, 'babbling_dataset.mat'), 'DATA', '-v7.3');
    writetable(T_timeline, fullfile(R.out_dir, 'babbling_timeline_table.csv'));
    writetable(T_pairs, fullfile(R.out_dir, 'babbling_pairs_table.csv'));

    fprintf('\n=== STEP 4 MOTOR BABBLING DATASET COMPLETE ===\n');
    fprintf('Duration [s]      : %.1f\n', R.duration_sec);
    fprintf('Sample rate [Hz]  : %.3f\n', R.sample_rate_hz);
    fprintf('Frames saved      : %d\n', height(T_timeline));
    fprintf('Pairs saved       : %d\n', height(T_pairs));
    fprintf('Segment length [s]: %.1f\n', R.segment_sec);
    fprintf('Output folder     : %s\n', R.out_dir);
    fprintf('Frames folder     : %s\n', frame_dir);
    fprintf('MAT file          : %s\n', fullfile(R.out_dir, 'babbling_dataset.mat'));
    fprintf('==============================================\n\n');
end

function q_goal = propose_next_goal(q_prev, q_min, q_max, delta_force_max)
% Propose next piecewise-constant force goal with bounded increments.

    n = numel(q_prev);
    dq = -delta_force_max + 2*delta_force_max*rand(n,1);

    % Random sparsity: not every channel changes strongly each segment
    mask = rand(n,1) > 0.25;
    dq = dq .* mask;

    q_goal = q_prev + dq;
    q_goal = min(max(q_goal, q_min), q_max);
end