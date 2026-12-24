function debug_target_sensitivity_step7(target_indices)
%DEBUG_TARGET_SENSITIVITY_STEP7
% Check whether the trained net changes q_pred when the target image changes.

    if nargin < 1 || isempty(target_indices)
        target_indices = [1 25 50 80];
    end

    Snet = load(fullfile('step6_visual_ik_net','visual_ik_net_step6.mat'), 'RESULT');
    RESULT = Snet.RESULT;
    net = RESULT.net;

    Sref = load(fullfile('step3_reference_library','reference_shape_library.mat'), 'DB');
    DB = Sref.DB;

    if exist('robot_params.mat','file')
        S = load('robot_params.mat','P');
        P = S.P;
    else
        P = build_params_static_shape_control();
    end

    q = zeros(P.num_channels,1);
    out = arm_static_forward_step2_tuned(q, P);
    I_current = render_shape_binary_image_step3_fixed(out, P, 'img_size', 128);
    Iq = encode_actuator_image_step5(q, P, 'img_size', 128, 'as_uint8', true);

    fprintf('\n=== TARGET SENSITIVITY DEBUG ===\n');
    for k = 1:numel(target_indices)
        idx = target_indices(k);
        I_target = uint8(DB.images{idx});
        X = single(cat(3, I_target, Iq, I_current));
        q_pred = predict(net, X);
        q_pred = q_pred(:);
        fprintf('target %3d | q_pred = [%7.2f %7.2f %7.2f %7.2f %7.2f %7.2f]\n', ...
            idx, q_pred(1), q_pred(2), q_pred(3), q_pred(4), q_pred(5), q_pred(6));
    end
    fprintf('===============================\n\n');
end