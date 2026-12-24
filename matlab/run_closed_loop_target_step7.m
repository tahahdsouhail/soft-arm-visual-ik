function LOG = run_closed_loop_target_step7(varargin)
%RUN_CLOSED_LOOP_TARGET_STEP7
% Closed-loop target-shape control using the trained visual IK CNN.
%
% Main modes:
%   LOG = run_closed_loop_target_step7();
%   LOG = run_closed_loop_target_step7('target_source','reference','target_idx',25);
%   LOG = run_closed_loop_target_step7('target_source','babbling','target_idx',100);
%
% The controller uses the paper-style input ordering:
%   channel 1 = target image I_target
%   channel 2 = current actuator image I_q
%   channel 3 = current image I_current
%
% and predicts the next actuator vector q_next.

    p = inputParser;
    addParameter(p, 'net_file', fullfile('step6_visual_ik_net','visual_ik_net_step6.mat'));
    addParameter(p, 'reference_file', fullfile('step3_reference_library','reference_shape_library.mat'));
    addParameter(p, 'babbling_file', fullfile('step4_babbling_dataset','babbling_dataset.mat'));
    addParameter(p, 'target_source', 'reference'); % 'reference' or 'babbling'
    addParameter(p, 'target_idx', 25);
    addParameter(p, 'n_steps', 30);
    addParameter(p, 'alpha', 0.60);         % low-pass blending on q prediction
    addParameter(p, 'q0', []);              % default zeros(6,1)
    addParameter(p, 'show_plot', true);
    parse(p, varargin{:});
    R = p.Results;

    if exist('robot_params.mat','file')
        S = load('robot_params.mat','P');
        P = S.P;
    else
        P = build_params_static_shape_control();
        save('robot_params.mat','P');
    end

    Snet = load(R.net_file, 'RESULT');
    RESULT = Snet.RESULT;
    net = RESULT.net;

    % Get target image
    switch lower(R.target_source)
        case 'reference'
            Sref = load(R.reference_file, 'DB');
            DB = Sref.DB;
            idx = max(1, min(R.target_idx, height(DB.table)));
            I_target = uint8(DB.images{idx});
            target_label = sprintf('reference #%d (%s)', idx, string(DB.table.family(idx)));
        case 'babbling'
            Sdata = load(R.babbling_file, 'DATA');
            DATA = Sdata.DATA;
            idx = max(1, min(R.target_idx, height(DATA.timeline_table)));
            I_target = uint8(DATA.images{idx});
            target_label = sprintf('babbling #%d', idx);
        otherwise
            error('Unknown target_source. Use ''reference'' or ''babbling''.');
    end

    if isempty(R.q0)
        q = zeros(P.num_channels,1);
    else
        q = R.q0(:);
    end
    q = min(max(q, P.actuation.q_min_N), P.actuation.q_max_N);

    nSteps = R.n_steps;
    logs = cell(nSteps,1);
    images = cell(nSteps,1);
    states = cell(nSteps,1);

    % Initial current state
    out = arm_static_forward_step2_tuned(q, P);
    I_current = render_shape_binary_image_step3(out, P, 'img_size', size(I_target,1));

    for k = 1:nSteps
        Iq = encode_actuator_image_step5(q, P, 'img_size', size(I_target,1), 'as_uint8', true);
        X = single(cat(3, uint8(I_target), uint8(Iq), uint8(I_current)));

        q_pred = predict(net, X);
        q_pred = q_pred(:);
        q_pred = min(max(q_pred, P.actuation.q_min_N), P.actuation.q_max_N);

        % Low-pass blend for stability
        q_next = (1 - R.alpha) * q + R.alpha * q_pred;
        q_next = min(max(q_next, P.actuation.q_min_N), P.actuation.q_max_N);

        out_next = arm_static_forward_step2_tuned(q_next, P);
        I_next = render_shape_binary_image_step3(out_next, P, 'img_size', size(I_target,1));

        err = mean(abs(single(I_next(:)) - single(I_target(:))));

        logs{k,1} = {k, q(1), q(2), q(3), q(4), q(5), q(6), ...
                        q_pred(1), q_pred(2), q_pred(3), q_pred(4), q_pred(5), q_pred(6), ...
                        q_next(1), q_next(2), q_next(3), q_next(4), q_next(5), q_next(6), ...
                        out_next.disk_pos(end,1), out_next.disk_pos(end,2), out_next.disk_pos(end,3), ...
                        err};

        images{k,1} = I_next;
        states{k,1} = out_next;

        q = q_next;
        I_current = I_next;
    end

    T = cell2table(vertcat(logs{:}), 'VariableNames', { ...
        'step', ...
        'q1','q2','q3','q4','q5','q6', ...
        'q1_pred','q2_pred','q3_pred','q4_pred','q5_pred','q6_pred', ...
        'q1_next','q2_next','q3_next','q4_next','q5_next','q6_next', ...
        'tip_x','tip_y','tip_z','img_err'});

    LOG.target_label = target_label;
    LOG.target_image = I_target;
    LOG.table = T;
    LOG.images = images;
    LOG.states = states;
    LOG.settings = R;
    LOG.params = P;

    [bestErr, bestIdx] = min(T.img_err);
    LOG.best_step = bestIdx;
    LOG.best_err = bestErr;

    fprintf('\n=== STEP 7 CLOSED-LOOP CONTROL COMPLETE ===\n');
    fprintf('Target            : %s\n', target_label);
    fprintf('Steps             : %d\n', nSteps);
    fprintf('Best step         : %d\n', bestIdx);
    fprintf('Best image error  : %.6f\n', bestErr);
    fprintf('Final image error : %.6f\n', T.img_err(end));
    fprintf('Final q_next      : [%s]\n', num2str(table2array(T(end,14:19)), '%.2f '));
    fprintf('===========================================\n\n');

    if R.show_plot
        preview_closed_loop_target_step7(LOG, bestIdx);
    end
end
