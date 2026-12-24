function SUMMARY = exp8a_target_convergence_step8(varargin)
%EXP8A_TARGET_CONVERGENCE_STEP8
% Run plain convergence experiments for a set of targets.

    p = inputParser;
    addParameter(p, 'target_source', 'reference');
    addParameter(p, 'target_indices', [1 25 50 80]);
    addParameter(p, 'n_steps', 30);
    addParameter(p, 'alpha', 0.60);
    addParameter(p, 'save_dir', fullfile('step8_experiments','exp8a_convergence'));
    parse(p, varargin{:});
    R = p.Results;

    if ~exist(R.save_dir, 'dir'), mkdir(R.save_dir); end

    rows = cell(numel(R.target_indices),1);
    logs = cell(numel(R.target_indices),1);

    for i = 1:numel(R.target_indices)
        idx = R.target_indices(i);
        run_name = sprintf('conv_target_%03d', idx);
        LOG = run_closed_loop_experiment_step8( ...
            'target_source', R.target_source, ...
            'target_idx', idx, ...
            'n_steps', R.n_steps, ...
            'alpha', R.alpha, ...
            'save_log', true, ...
            'save_dir', R.save_dir, ...
            'run_name', run_name, ...
            'show_plot', false);
        logs{i} = LOG;
        rows{i} = {idx, LOG.target_label, LOG.best_step, LOG.best_err, LOG.table.img_err(end), ...
            LOG.table.q1_next(end), LOG.table.q2_next(end), LOG.table.q3_next(end), ...
            LOG.table.q4_next(end), LOG.table.q5_next(end), LOG.table.q6_next(end)};
    end

    T = cell2table(vertcat(rows{:}), 'VariableNames', ...
        {'target_idx','target_label','best_step','best_img_err','final_img_err', ...
         'q1_final','q2_final','q3_final','q4_final','q5_final','q6_final'});

    SUMMARY.logs = logs;
    SUMMARY.table = T;
    SUMMARY.settings = R;
    save(fullfile(R.save_dir, 'exp8a_convergence_summary.mat'), 'SUMMARY', '-v7.3');
    writetable(T, fullfile(R.save_dir, 'exp8a_convergence_summary.csv'));

    fprintf('\n=== STEP 8A CONVERGENCE SUMMARY COMPLETE ===\n');
    fprintf('Targets tested : %d\n', height(T));
    fprintf('Output folder  : %s\n', R.save_dir);
    fprintf('============================================\n\n');
end
