function preview_step8_summary_tables(summary_file)
%PREVIEW_STEP8_SUMMARY_TABLES
% Quick helper to inspect a saved Step 8 summary MAT file.

    S = load(summary_file);
    fn = fieldnames(S);
    SUMMARY = S.(fn{1});
    disp(SUMMARY.table);
end
