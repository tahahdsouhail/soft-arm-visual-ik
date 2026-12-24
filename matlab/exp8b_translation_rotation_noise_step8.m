function SUMMARY = exp8b_translation_rotation_noise_step8(varargin)
%EXP8B_TRANSLATION_ROTATION_NOISE_STEP8
% Run translation and rotation feedback-noise experiments.

    p = inputParser;
    addParameter(p, 'target_source', 'reference');
    addParameter(p, 'target_indices', [1 25 50 80]);
    addParameter(p, 'shift_list', [0 0; 6 0; -6 0; 0 6; 0 -6]);
    addParameter(p, 'rotation_list_deg', [0 10 -10 20 -20]);
    addParameter(p, 'n_steps', 30);
    addParameter(p, 'alpha', 0.60);
    addParameter(p, 'save_dir', fullfile('step8_experiments','exp8b_translation_rotation'));
    parse(p, varargin{:});
    R = p.Results;

    if ~exist(R.save_dir, 'dir'), mkdir(R.save_dir); end

    rows = {};
    logs = {};
    row_id = 0;

    % Translation sweeps
    for i = 1:numel(R.target_indices)
        idx = R.target_indices(i);
        for s = 1:size(R.shift_list,1)
            shift_xy = R.shift_list(s,:);
            run_name = sprintf('trans_target_%03d_dx_%d_dy_%d', idx, shift_xy(1), shift_xy(2));
            LOG = run_closed_loop_experiment_step8( ...
                'target_source', R.target_source, 'target_idx', idx, ...
                'n_steps', R.n_steps, 'alpha', R.alpha, ...
                'shift_xy', shift_xy, 'rotation_deg', 0, ...
                'save_log', true, 'save_dir', R.save_dir, 'run_name', run_name, 'show_plot', false);
            row_id = row_id + 1;
            rows(row_id,:) = {idx, 'translation', shift_xy(1), shift_xy(2), 0, LOG.best_err, LOG.table.img_err(end)}; %#ok<AGROW>
            logs{row_id,1} = LOG; %#ok<AGROW>
        end
    end

    % Rotation sweeps
    for i = 1:numel(R.target_indices)
        idx = R.target_indices(i);
        for r = 1:numel(R.rotation_list_deg)
            rot = R.rotation_list_deg(r);
            run_name = sprintf('rot_target_%03d_rot_%+d', idx, round(rot));
            LOG = run_closed_loop_experiment_step8( ...
                'target_source', R.target_source, 'target_idx', idx, ...
                'n_steps', R.n_steps, 'alpha', R.alpha, ...
                'shift_xy', [0 0], 'rotation_deg', rot, ...
                'save_log', true, 'save_dir', R.save_dir, 'run_name', run_name, 'show_plot', false);
            row_id = row_id + 1;
            rows(row_id,:) = {idx, 'rotation', 0, 0, rot, LOG.best_err, LOG.table.img_err(end)}; %#ok<AGROW>
            logs{row_id,1} = LOG; %#ok<AGROW>
        end
    end

    T = cell2table(rows, 'VariableNames', {'target_idx','mode','dx_px','dy_px','rotation_deg','best_img_err','final_img_err'});
    SUMMARY.logs = logs;
    SUMMARY.table = T;
    SUMMARY.settings = R;
    save(fullfile(R.save_dir, 'exp8b_translation_rotation_summary.mat'), 'SUMMARY', '-v7.3');
    writetable(T, fullfile(R.save_dir, 'exp8b_translation_rotation_summary.csv'));

    fprintf('\n=== STEP 8B TRANSLATION/ROTATION SUMMARY COMPLETE ===\n');
    fprintf('Runs completed : %d\n', height(T));
    fprintf('Output folder  : %s\n', R.save_dir);
    fprintf('=====================================================\n\n');
end
