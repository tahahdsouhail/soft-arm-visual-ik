function LOG = run_closed_loop_experiment_step8(varargin)
%RUN_CLOSED_LOOP_EXPERIMENT_STEP8
% Generic Step 8 experiment runner built on the current Step 7 pipeline.
%
% This supports:
%   - plain convergence tests
%   - translation / rotation perturbations on feedback image
%   - occlusion perturbations on feedback image
%   - reduced stiffness as a creep proxy
%
% Example:
%   LOG = run_closed_loop_experiment_step8('target_source','reference','target_idx',25, ...
%           'n_steps',30,'alpha',0.6,'shift_xy',[6 0]);

    p = inputParser;
    addParameter(p, 'net_file', fullfile('step6_visual_ik_net','visual_ik_net_step6.mat'));
    addParameter(p, 'reference_file', fullfile('step3_reference_library','reference_shape_library.mat'));
    addParameter(p, 'babbling_file', fullfile('step4_babbling_dataset','babbling_dataset.mat'));
    addParameter(p, 'target_source', 'reference');
    addParameter(p, 'target_idx', 25);
    addParameter(p, 'n_steps', 30);
    addParameter(p, 'alpha', 0.60);
    addParameter(p, 'q0', []);
    addParameter(p, 'show_plot', false);
    addParameter(p, 'save_log', false);
    addParameter(p, 'save_dir', fullfile('step8_experiments','single_runs'));
    addParameter(p, 'run_name', 'step8_run');

    % Perturbations on the FEEDBACK image only
    addParameter(p, 'shift_xy', [0 0]);
    addParameter(p, 'rotation_deg', 0);
    addParameter(p, 'occlusion_rect', []);

    % Mechanical perturbation
    addParameter(p, 'stiffness_scale', 1.0);
    parse(p, varargin{:});
    R = p.Results;

    if exist('robot_params.mat','file')
        S = load('robot_params.mat','P');
        P = S.P;
    else
        P = build_params_static_shape_control();
        save('robot_params.mat','P');
    end

    % Apply stiffness scaling locally for this experiment only.
    Pexp = P;
    Pexp.spring.k_N_per_m = P.spring.k_N_per_m * R.stiffness_scale;

    Snet = load(R.net_file, 'RESULT');
    RESULT = Snet.RESULT;
    net = RESULT.net;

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
            error('Unknown target_source.');
    end

    if isempty(R.q0)
        q = zeros(P.num_channels,1);
    else
        q = R.q0(:);
    end
    q = min(max(q, P.actuation.q_min_N), P.actuation.q_max_N);

    nSteps = R.n_steps;
    logs = cell(nSteps,1);
    images_clean = cell(nSteps,1);
    images_feedback = cell(nSteps,1);
    states = cell(nSteps,1);

    out = arm_static_forward_step2_tuned(q, Pexp);
    I_clean = render_shape_binary_image_step3(out, Pexp, 'img_size', size(I_target,1));
    I_feedback = apply_image_perturbation_step8(I_clean, ...
        'shift_xy', R.shift_xy, ...
        'rotation_deg', R.rotation_deg, ...
        'occlusion_rect', R.occlusion_rect);

    for k = 1:nSteps
        Iq = encode_actuator_image_step5(q, Pexp, 'img_size', size(I_target,1), 'as_uint8', true);
        X = single(cat(3, uint8(I_target), uint8(Iq), uint8(I_feedback)));

        q_pred = predict(net, X);
        q_pred = q_pred(:);
        q_pred = min(max(q_pred, Pexp.actuation.q_min_N), Pexp.actuation.q_max_N);

        q_next = (1 - R.alpha) * q + R.alpha * q_pred;
        q_next = min(max(q_next, Pexp.actuation.q_min_N), Pexp.actuation.q_max_N);

        out_next = arm_static_forward_step2_tuned(q_next, Pexp);
        I_next_clean = render_shape_binary_image_step3(out_next, Pexp, 'img_size', size(I_target,1));
        I_next_feedback = apply_image_perturbation_step8(I_next_clean, ...
            'shift_xy', R.shift_xy, ...
            'rotation_deg', R.rotation_deg, ...
            'occlusion_rect', R.occlusion_rect);

        % Paper-style logic: perturb feedback image, but evaluate achieved state against target.
        err = mean(abs(single(I_next_clean(:)) - single(I_target(:))));

        logs{k,1} = {k, ...
            q(1), q(2), q(3), q(4), q(5), q(6), ...
            q_pred(1), q_pred(2), q_pred(3), q_pred(4), q_pred(5), q_pred(6), ...
            q_next(1), q_next(2), q_next(3), q_next(4), q_next(5), q_next(6), ...
            out_next.disk_pos(end,1), out_next.disk_pos(end,2), out_next.disk_pos(end,3), ...
            err};

        images_clean{k,1} = I_next_clean;
        images_feedback{k,1} = I_next_feedback;
        states{k,1} = out_next;

        q = q_next;
        I_clean = I_next_clean;
        I_feedback = I_next_feedback;
    end

    T = cell2table(vertcat(logs{:}), 'VariableNames', { ...
        'step', ...
        'q1','q2','q3','q4','q5','q6', ...
        'q1_pred','q2_pred','q3_pred','q4_pred','q5_pred','q6_pred', ...
        'q1_next','q2_next','q3_next','q4_next','q5_next','q6_next', ...
        'tip_x','tip_y','tip_z','img_err'});

    [bestErr, bestIdx] = min(T.img_err);

    LOG.target_label = target_label;
    LOG.target_image = I_target;
    LOG.table = T;
    LOG.images_clean = images_clean;
    LOG.images_feedback = images_feedback;
    LOG.states = states;
    LOG.best_step = bestIdx;
    LOG.best_err = bestErr;
    LOG.settings = R;
    LOG.params = Pexp;

    fprintf('\n=== STEP 8 CLOSED-LOOP EXPERIMENT COMPLETE ===\n');
    fprintf('Target            : %s\n', target_label);
    fprintf('Steps             : %d\n', nSteps);
    fprintf('Best step         : %d\n', bestIdx);
    fprintf('Best image error  : %.6f\n', bestErr);
    fprintf('Final image error : %.6f\n', T.img_err(end));
    fprintf('Stiffness scale   : %.3f\n', R.stiffness_scale);
    fprintf('Shift / rot       : [%d %d] px / %.2f deg\n', R.shift_xy(1), R.shift_xy(2), R.rotation_deg);
    fprintf('Final q_next      : [%s]\n', num2str(table2array(T(end,14:19)), '%.2f '));
    fprintf('==============================================\n\n');

    if R.save_log
        if ~exist(R.save_dir, 'dir'), mkdir(R.save_dir); end
        save(fullfile(R.save_dir, [R.run_name '.mat']), 'LOG', '-v7.3');
        writetable(T, fullfile(R.save_dir, [R.run_name '.csv']));
    end

    if R.show_plot
        preview_closed_loop_target_step7(struct( ...
            'target_label', LOG.target_label, ...
            'target_image', LOG.target_image, ...
            'table', LOG.table, ...
            'images', {LOG.images_clean}, ...
            'states', {LOG.states}, ...
            'best_step', LOG.best_step));
    end
end
