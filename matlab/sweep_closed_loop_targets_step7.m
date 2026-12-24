function SUMMARY = sweep_closed_loop_targets_step7(varargin)
%SWEEP_CLOSED_LOOP_TARGETS_STEP7
% Run multiple closed-loop targets and summarize performance.
%
% Example:
%   SUMMARY = sweep_closed_loop_targets_step7('target_indices', [1 25 50 80]);

    p = inputParser;
    addParameter(p, 'target_source', 'reference');
    addParameter(p, 'target_indices', [1 25 50 80]);
    addParameter(p, 'n_steps', 30);
    addParameter(p, 'alpha', 0.60);
    parse(p, varargin{:});
    R = p.Results;

    n = numel(R.target_indices);
    rows = cell(n,1);
    logs = cell(n,1);

    for i = 1:n
        idx = R.target_indices(i);
        LOG = run_closed_loop_target_step7('target_source', R.target_source, ...
            'target_idx', idx, 'n_steps', R.n_steps, 'alpha', R.alpha, 'show_plot', false);
        rows{i,1} = {idx, LOG.best_step, LOG.best_err, LOG.table.img_err(end)};
        logs{i,1} = LOG;
    end

    T = cell2table(vertcat(rows{:}), 'VariableNames', ...
        {'target_idx','best_step','best_err','final_err'});

    SUMMARY.table = T;
    SUMMARY.logs = logs;

    figure('Color','w','Name','Closed-loop sweep summary');
    bar([T.best_err T.final_err]);
    xlabel('Target case'); ylabel('Image error');
    legend({'best error','final error'}, 'Location', 'best');
    title(sprintf('Closed-loop sweep (%s targets)', R.target_source));
    xticklabels(string(T.target_idx));
end
