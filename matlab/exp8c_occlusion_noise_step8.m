function SUMMARY = exp8c_occlusion_noise_step8(varargin)
%EXP8C_OCCLUSION_NOISE_STEP8
% Run partial occlusion experiments on the feedback image.

    p = inputParser;
    addParameter(p, 'target_source', 'reference');
    addParameter(p, 'target_indices', [1 25 50 80]);
    addParameter(p, 'occlusion_rects', [46 46 20 20; 36 36 32 32; 20 50 40 18]);
    addParameter(p, 'n_steps', 30);
    addParameter(p, 'alpha', 0.60);
    addParameter(p, 'save_dir', fullfile('step8_experiments','exp8c_occlusion'));
    parse(p, varargin{:});
    R = p.Results;

    if ~exist(R.save_dir, 'dir'), mkdir(R.save_dir); end

    rows = {};
    logs = {};
    row_id = 0;

    % Baseline no occlusion
    for i = 1:numel(R.target_indices)
        idx = R.target_indices(i);
        run_name = sprintf('occ_target_%03d_baseline', idx);
        LOG = run_closed_loop_experiment_step8( ...
            'target_source', R.target_source, 'target_idx', idx, ...
            'n_steps', R.n_steps, 'alpha', R.alpha, ...
            'occlusion_rect', [], ...
            'save_log', true, 'save_dir', R.save_dir, 'run_name', run_name, 'show_plot', false);
        row_id = row_id + 1;
        rows(row_id,:) = {idx, 'baseline', '', LOG.best_err, LOG.table.img_err(end)}; %#ok<AGROW>
        logs{row_id,1} = LOG; %#ok<AGROW>
    end

    for i = 1:numel(R.target_indices)
        idx = R.target_indices(i);
        for j = 1:size(R.occlusion_rects,1)
            rect = R.occlusion_rects(j,:);
            rect_str = sprintf('[%d %d %d %d]', rect(1), rect(2), rect(3), rect(4));
            run_name = sprintf('occ_target_%03d_rect_%02d', idx, j);
            LOG = run_closed_loop_experiment_step8( ...
                'target_source', R.target_source, 'target_idx', idx, ...
                'n_steps', R.n_steps, 'alpha', R.alpha, ...
                'occlusion_rect', rect, ...
                'save_log', true, 'save_dir', R.save_dir, 'run_name', run_name, 'show_plot', false);
            row_id = row_id + 1;
            rows(row_id,:) = {idx, 'occluded', rect_str, LOG.best_err, LOG.table.img_err(end)}; %#ok<AGROW>
            logs{row_id,1} = LOG; %#ok<AGROW>
        end
    end

    T = cell2table(rows, 'VariableNames', {'target_idx','mode','occlusion_rect','best_img_err','final_img_err'});
    SUMMARY.logs = logs;
    SUMMARY.table = T;
    SUMMARY.settings = R;
    save(fullfile(R.save_dir, 'exp8c_occlusion_summary.mat'), 'SUMMARY', '-v7.3');
    writetable(T, fullfile(R.save_dir, 'exp8c_occlusion_summary.csv'));

    fprintf('\n=== STEP 8C OCCLUSION SUMMARY COMPLETE ===\n');
    fprintf('Runs completed : %d\n', height(T));
    fprintf('Output folder  : %s\n', R.save_dir);
    fprintf('==========================================\n\n');
end
