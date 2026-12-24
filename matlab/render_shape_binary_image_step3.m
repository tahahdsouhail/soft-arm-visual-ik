function I = render_shape_binary_image_step3(out, P, varargin)
%RENDER_SHAPE_BINARY_IMAGE_STEP3
% Render the reduced scaffold as a binary 128x128-like image.
%
% Usage:
%   I = render_shape_binary_image_step3(out, P)
%   I = render_shape_binary_image_step3(out, P, 'img_size', 128)

    p = inputParser;
    addParameter(p, 'img_size', 128);
    addParameter(p, 'line_width', 3);
    parse(p, varargin{:});
    R = p.Results;

    pts = out.disk_pos;   % [num_disks x 3]
    XY = pts(:,1:2);

    % Center and normalize to image canvas
    minXY = min(XY, [], 1);
    maxXY = max(XY, [], 1);
    ctr   = 0.5*(minXY + maxXY);
    span  = max(maxXY - minXY);

    if span < 1e-9
        span = 1;
    end

    % Add margin
    margin = 0.15 * span;
    span2 = span + 2*margin;

    % Shift and scale to pixel coordinates
    XYn = (XY - ctr) / span2;       % roughly within [-0.5, 0.5]
    XYp = (XYn + 0.5) * (R.img_size - 1) + 1;

    % Flip y so image coordinates look natural
    XYp(:,2) = R.img_size - XYp(:,2) + 1;

    % Draw centerline into binary image
    I = false(R.img_size, R.img_size);

    for k = 1:size(XYp,1)-1
        p1 = XYp(k,:);
        p2 = XYp(k+1,:);
        I = draw_thick_line(I, p1, p2, R.line_width);
    end

    % Draw disks as small filled circles
    for k = 1:size(XYp,1)
        I = draw_disk(I, XYp(k,:), max(2, round(0.015 * R.img_size)));
    end

    I = uint8(I) * 255;
end

function I = draw_thick_line(I, p1, p2, w)
    n = max(2, ceil(norm(p2 - p1)) * 2);
    xs = linspace(p1(1), p2(1), n);
    ys = linspace(p1(2), p2(2), n);

    for i = 1:n
        I = draw_disk(I, [xs(i), ys(i)], w);
    end
end

function I = draw_disk(I, c, r)
    [H, W] = size(I);
    x0 = c(1);
    y0 = c(2);

    xmin = max(1, floor(x0 - r));
    xmax = min(W, ceil(x0 + r));
    ymin = max(1, floor(y0 - r));
    ymax = min(H, ceil(y0 + r));

    [X, Y] = meshgrid(xmin:xmax, ymin:ymax);
    mask = (X - x0).^2 + (Y - y0).^2 <= r^2;

    patch = I(ymin:ymax, xmin:xmax);
    patch(mask) = true;
    I(ymin:ymax, xmin:xmax) = patch;
end