function I = render_shape_binary_image_step3_fixed(out, P, varargin)
%RENDER_SHAPE_BINARY_IMAGE_STEP3_FIXED
% Render the reduced robot scaffold with FIXED camera/world bounds.
%
% This fixes the main problem of per-image auto-rescaling.

    p = inputParser;
    addParameter(p, 'img_size', 128);
    addParameter(p, 'yaw_deg', 20);
    addParameter(p, 'pitch_deg', 10);
    addParameter(p, 'line_width', 3);

    % Fixed world window in projected coordinates
    addParameter(p, 'u_min', -0.18);
    addParameter(p, 'u_max',  0.18);
    addParameter(p, 'v_min', -0.02);
    addParameter(p, 'v_max',  0.28);

    addParameter(p, 'disk_stride', 1);
    parse(p, varargin{:});
    S = p.Results;

    n = S.img_size;
    yaw = deg2rad(S.yaw_deg);
    pitch = deg2rad(S.pitch_deg);

    pts = [];
    for d = 1:S.disk_stride:P.num_disks
        ring = out.disk_rings{d};
        pts = [pts, ring]; %#ok<AGROW>
    end
    pts = [pts, out.disk_pos.'];

    % Camera rotation
    Rz = [cos(yaw) -sin(yaw) 0;
          sin(yaw)  cos(yaw) 0;
          0         0        1];

    Rx = [1 0 0;
          0 cos(pitch) -sin(pitch);
          0 sin(pitch)  cos(pitch)];

    Rc = Rx * Rz;

    I = zeros(n, n, 'uint8');

    % Draw centerline
    proj_center = Rc * out.disk_pos.';
    uc = proj_center(1,:);
    vc = proj_center(3,:);
    for k = 1:(size(out.disk_pos,1)-1)
        I = draw_segment(I, uc(k), vc(k), uc(k+1), vc(k+1), ...
            S.u_min, S.u_max, S.v_min, S.v_max, S.line_width + 1);
    end

    % Draw rings
    for d = 1:S.disk_stride:P.num_disks
        ring = out.disk_rings{d};
        pr = Rc * ring;
        ur = pr(1,:);
        vr = pr(3,:);
        for k = 1:(size(ring,2)-1)
            I = draw_segment(I, ur(k), vr(k), ur(k+1), vr(k+1), ...
                S.u_min, S.u_max, S.v_min, S.v_max, S.line_width);
        end
        I = draw_segment(I, ur(end), vr(end), ur(1), vr(1), ...
            S.u_min, S.u_max, S.v_min, S.v_max, S.line_width);
    end

    % Tip marker
    tip = Rc * out.disk_pos(end,:).';
    [rr, cc] = world_to_px(tip(1), tip(3), S.u_min, S.u_max, S.v_min, S.v_max, n);
    I = stamp_disk(I, rr, cc, 3, 255);

    I(I > 0) = 255;
end

function I = draw_segment(I, x1, y1, x2, y2, xmin, xmax, ymin, ymax, rad)
    n = size(I,1);
    steps = max(8, ceil(1.5*n*hypot((x2-x1)/(xmax-xmin), (y2-y1)/(ymax-ymin))));
    xs = linspace(x1, x2, steps);
    ys = linspace(y1, y2, steps);
    for i = 1:steps
        [r, c] = world_to_px(xs(i), ys(i), xmin, xmax, ymin, ymax, n);
        I = stamp_disk(I, r, c, rad, 255);
    end
end

function [r, c] = world_to_px(x, y, xmin, xmax, ymin, ymax, n)
    c = 1 + round((n-1) * (x - xmin) / max(xmax - xmin, 1e-12));
    r = 1 + round((n-1) * (1 - (y - ymin) / max(ymax - ymin, 1e-12)));
    c = min(max(c, 1), n);
    r = min(max(r, 1), n);
end

function I = stamp_disk(I, r0, c0, rad, value)
    n = size(I,1);
    rr1 = max(1, r0-rad); rr2 = min(n, r0+rad);
    cc1 = max(1, c0-rad); cc2 = min(n, c0+rad);
    [CC, RR] = meshgrid(cc1:cc2, rr1:rr2);
    mask = (RR-r0).^2 + (CC-c0).^2 <= rad^2;
    blk = I(rr1:rr2, cc1:cc2);
    blk(mask) = max(blk(mask), value);
    I(rr1:rr2, cc1:cc2) = blk;
end