function ref = reference_trajectory(t, path_id, p)
%REFERENCE_TRAJECTORY Smooth planar references for numerical experiments.
if nargin < 2 || isempty(path_id), path_id = "figure8"; end
if nargin < 3 || isempty(p), p = struct(); end
if ~isfield(p, 'path_speed'), p.path_speed = 0.45; end
if ~isfield(p, 'path_radius'), p.path_radius = 1.0; end
v0 = p.path_speed;
r = p.path_radius;
switch lower(string(path_id))
    case "circle"
        X = r * sin(v0 * t / r);
        Y = r * (1.0 - cos(v0 * t / r));
        psi = v0 * t / r;
        v = v0;
        yaw_rate = v0 / r;
    case "s"
        X = v0 * t;
        Y = 0.55 * sin(0.55 * v0 * t);
        dY = 0.55 * 0.55 * v0 * cos(0.55 * v0 * t);
        ddY = -0.55 * 0.55^2 * v0^2 * sin(0.55 * v0 * t);
        v = sqrt(v0^2 + dY^2);
        psi = atan2(dY, v0);
        yaw_rate = (v0 * ddY) / max(v0^2 + dY^2, 1e-9);
    otherwise
        X = v0 * t;
        Y = 0.65 * sin(0.55 * v0 * t);
        dY = 0.65 * 0.55 * v0 * cos(0.55 * v0 * t);
        ddY = -0.65 * 0.55^2 * v0^2 * sin(0.55 * v0 * t);
        v = sqrt(v0^2 + dY^2);
        psi = atan2(dY, v0);
        yaw_rate = (v0 * ddY) / max(v0^2 + dY^2, 1e-9);
end
ref.X = X;
ref.Y = Y;
ref.psi = atan2(sin(psi), cos(psi));
ref.v = v;
ref.yaw_rate = yaw_rate;
ref.evidence_label = "SIMULATED";
end
