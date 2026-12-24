function Iq = encode_actuator_image_step5(q, P, varargin)
%ENCODE_ACTUATOR_IMAGE_STEP5
% Encode the 6x1 actuator vector as a 2-D image.
%
% Paper-consistent idea:
%   - take q_i
%   - repeat it into a 2-D image array
%   - use it as the middle channel between target/current images
%
% Usage:
%   Iq = encode_actuator_image_step5(q, P)
%   Iq = encode_actuator_image_step5(q, P, 'img_size', 128)
%
% Reconstruction choice here:
%   The 6 values are mapped to 6 vertical bands across the image width,
%   then repeated over all rows.

    p = inputParser;
    addParameter(p, 'img_size', 128);
    addParameter(p, 'as_uint8', true);
    parse(p, varargin{:});
    R = p.Results;

    q = q(:);
    if numel(q) ~= P.num_channels
        error('q must be %d-by-1.', P.num_channels);
    end

    q = min(max(q, P.actuation.q_min_N), P.actuation.q_max_N);

    % Map actuator range [q_min, q_max] to grayscale [0, 255]
    q01 = (q - P.actuation.q_min_N) / max(P.actuation.q_max_N - P.actuation.q_min_N, eps);
    q255 = uint8(round(255 * q01));

    W = R.img_size;
    H = R.img_size;
    edges = round(linspace(1, W+1, P.num_channels+1));

    Iq = zeros(H, W, 'uint8');
    for ch = 1:P.num_channels
        c1 = edges(ch);
        c2 = edges(ch+1)-1;
        Iq(:, c1:c2) = q255(ch);
    end

    if ~R.as_uint8
        Iq = single(Iq);
    end
end
