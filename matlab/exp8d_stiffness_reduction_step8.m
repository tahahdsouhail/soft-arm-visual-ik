function SUMMARY = exp8d_stiffness_reduction_step8(varargin)
%EXP8D_STIFFNESS_REDUCTION_STEP8
% Run stiffness-reduction experiments as a creep/stress-relaxation proxy.

    p = inputParser;
    addParameter(p, 'target_source', 'reference');
    addParameter(p, 'target_idx', 25);
    addParameter(p, 'stiffness_scales', [1.00 0.95 0.90 0.85 0.80]);
    addParameter(p, 'n_steps', 30);
    addParameter(p, 'alpha', 0.60);
    addParameter(p, 'save_dir', fullfile('step8_experiments','exp8d_stiffness_reduction'));
    parse(p, varargin{:});
    R = p.Results;

    if ~exist(R.save_dir, 'dir'), mkdir(R.save_dir); end

    rows = cell(numel(R.stiffness_scales),1);
    logs = cell(numel(R.stiffness_scales),1);

    for i = 1:numel(R.stiffness_scales)
        sc = R.stiffness_scales(i);
        run_name = sprintf('stiff_target_%03d_scale_%0.2f', R.target_idx, sc);
        LOG = run_closed_loop_experiment_step8( ...
            'target_source', R.target_source, 'target_idx', R.target_idx, ...
            'n_steps', R.n_steps, 'alpha', R.alpha, ...
            'stiffness_scale', sc, ...
            'save_log', true, 'save_dir', R.save_dir, 'run_name', run_name, 'show_plot', false);
        rows{i} = {R.target_idx, sc, 100*(1-sc), LOG.best_err, LOG.table.img_err(end), ...
            LOG.table.q1_next(end), LOG.table.q2_next(end), LOG.table.q3_next(end), ...
            LOG.table.q4_next(end), LOG.table.q5_next(end), LOG.table.q6_next(end)};
        logs{i} = LOG;
    end

    T = cell2table(vertcat(rows{:}), 'VariableNames', ...
        {'target_idx','stiffness_scale','stiffness_reduction_pct','best_img_err','final_img_err', ...
         'q1_final','q2_final','q3_final','q4_final','q5_final','q6_final'});

    SUMMARY.logs = logs;
    SUMMARY.table = T;
    SUMMARY.settings = R;
    save(fullfile(R.save_dir, 'exp8d_stiffness_reduction_summary.mat'), 'SUMMARY', '-v7.3');
    writetable(T, fullfile(R.save_dir, 'exp8d_stiffness_reduction_summary.csv'));

    fprintf('\n=== STEP 8D STIFFNESS REDUCTION SUMMARY COMPLETE ===\n');
    fprintf('Scales tested : %d\n', height(T));
    fprintf('Output folder : %s\n', R.save_dir);
    fprintf('====================================================\n\n');
end
