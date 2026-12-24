function Iout = apply_image_perturbation_step8(Iin, varargin)
%APPLY_IMAGE_PERTURBATION_STEP8
% Apply simple image-space perturbations for Step 8 experiments.
%
% Usage:
%   Iout = apply_image_perturbation_step8(Iin, 'shift_xy',[5 -3], 'rotation_deg',10, ...
%          'occlusion_rect',[40 50 20 30]);

    p = inputParser;
    addParameter(p, 'shift_xy', [0 0]);          % [dx dy] in pixels
    addParameter(p, 'rotation_deg', 0);          % rotation in degrees
    addParameter(p, 'occlusion_rect', []);       % [x y w h], 1-based pixel coords
    parse(p, varargin{:});
    R = p.Results;

    I = uint8(Iin);

    % Translation
    dx = R.shift_xy(1);
    dy = R.shift_xy(2);
    if dx ~= 0 || dy ~= 0
        try
            I = imtranslate(I, [dx dy], 'FillValues', 0, 'OutputView', 'same');
        catch
            % Fallback if older MATLAB syntax differs
            I = local_imtranslate_fallback(I, dx, dy);
        end
    end

    % Rotation
    if abs(R.rotation_deg) > 0
        I = imrotate(I, R.rotation_deg, 'nearest', 'crop');
    end

    % Occlusion
    if ~isempty(R.occlusion_rect)
        rect = round(R.occlusion_rect(:).');
        x = rect(1); y = rect(2); w = rect(3); h = rect(4);
        [H, W] = size(I);
        x1 = max(1, min(W, x));
        y1 = max(1, min(H, y));
        x2 = max(1, min(W, x + w - 1));
        y2 = max(1, min(H, y + h - 1));
        if x2 >= x1 && y2 >= y1
            I(y1:y2, x1:x2) = 0;
        end
    end

    Iout = I;
end

function J = local_imtranslate_fallback(I, dx, dy)
    [H, W] = size(I);
    J = zeros(H, W, 'like', I);
    sx1 = max(1, 1 - dx);
    sx2 = min(W, W - dx);
    sy1 = max(1, 1 - dy);
    sy2 = min(H, H - dy);
    dx1 = max(1, 1 + dx);
    dx2 = min(W, W + dx);
    dy1 = max(1, 1 + dy);
    dy2 = min(H, H + dy);
    if sx2 >= sx1 && sy2 >= sy1 && dx2 >= dx1 && dy2 >= dy1
        J(dy1:dy2, dx1:dx2) = I(sy1:sy2, sx1:sx2);
    end
end
