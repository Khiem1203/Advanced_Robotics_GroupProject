function [q, info] = IK_gofa(T_d, q0, opts)
%IK_GOFA  Numeric inverse kinematics for the GoFa (damped least-squares /
%         Levenberg-Marquardt), using FK_gofa + Jacobian_gofa from
%         Checkpoints 1-2.
%
%   q = IK_GOFA(T_d)            solve from a default seed (all zeros)
%   q = IK_GOFA(T_d, q0)        solve starting from seed q0 (1x6, rad)
%   q = IK_GOFA(T_d, q0, opts)  opts.maxIter   (default 200)
%                               opts.tolPos    (default 1e-6 m)
%                               opts.tolRot    (default 1e-6 rad)
%                               opts.lambda0   (default 1e-3)  damping
%                               opts.limits    (6x2, [lo hi] rad; clamps each step)
%                               opts.freeAxis  (3x1 unit vector, world frame; if
%                                 given, rotation ABOUT this axis is left free
%                                 (not constrained) -- use this for a pen/tool
%                                 whose spin about its own tip axis doesn't
%                                 matter, only its pointing direction does.
%                                 This turns the 6-DOF pose task into a 5-DOF
%                                 task and lets the extra DOF be used (for
%                                 free, via the minimum-norm solution) to stay
%                                 away from joint limits/singularities.)
%
%   [q, info] = IK_GOFA(...) also returns:
%       info.iters    number of iterations used
%       info.posErr   final position error (m)
%       info.rotErr   final orientation error (rad, angle of R_d*R'*R_cur)
%       info.success  true if both tolerances met
%
%   Update law (damped least squares):
%       e = [p_d - p_cur ; rotvec(R_d * R_cur')]        (6x1 twist error)
%       dq = (J'J + lambda^2 I)^-1 J' e
%       q  = clamp(q + dq, limits)

if nargin < 2 || isempty(q0), q0 = zeros(1,6); end
if nargin < 3, opts = struct(); end
maxIter = getOpt(opts, 'maxIter', 200);
tolPos  = getOpt(opts, 'tolPos', 1e-6);
tolRot  = getOpt(opts, 'tolRot', 1e-6);
lambda0 = getOpt(opts, 'lambda0', 1e-3);
limits  = getOpt(opts, 'limits', []);
freeAxis = getOpt(opts, 'freeAxis', []);

q = q0(:)';
p_d = T_d(1:3,4);
R_d = T_d(1:3,1:3);

% Build the orientation selection matrix S (2x3 if freeAxis given, else 3x3).
if ~isempty(freeAxis)
    k = freeAxis(:) / norm(freeAxis(:));
    tmp = [1;0;0]; if abs(dot(tmp,k)) > 0.9, tmp = [0;1;0]; end
    u = cross(k, tmp); u = u/norm(u);
    v = cross(k, u);
    S = [u'; v'];
else
    S = eye(3);
end

lambda = lambda0;
for it = 1:maxIter
    T = FK_gofa(q);
    p = T(1:3,4);
    R = T(1:3,1:3);

    ePos = p_d - p;
    eRot = rotvec(R_d * R');
    eRotR = S*eRot;
    e = [ePos; eRotR];
    errNorm = norm(e);

    if norm(ePos) < tolPos && norm(eRotR) < tolRot
        break;
    end

    J = Jacobian_gofa(q);
    Jr = [J(1:3,:); S*J(4:6,:)];
    dq = (Jr'*Jr + lambda^2*eye(6)) \ (Jr'*e);
    qNew = q + dq';

    if ~isempty(limits)
        qNew = min(max(qNew, limits(:,1)'), limits(:,2)');
    end

    % simple adaptive damping: accept if error improves, else increase damping
    TNew = FK_gofa(qNew);
    eNewNorm = norm([p_d - TNew(1:3,4); S*rotvec(R_d*TNew(1:3,1:3)')]);
    if eNewNorm < errNorm
        q = qNew;
        lambda = max(lambda*0.7, 1e-6);
    else
        lambda = lambda*2;
    end
end

T = FK_gofa(q);
info.iters = it;
info.posErr = norm(p_d - T(1:3,4));
fullRotErr = rotvec(R_d * T(1:3,1:3)');
info.rotErr = norm(S*fullRotErr);          % constrained-axes orientation error (what IK actually tracks)
info.rotErrFull = norm(fullRotErr);        % full 3-axis error, incl. free spin if freeAxis was used
info.success = (info.posErr < tolPos) && (info.rotErr < tolRot);
end

function v = getOpt(opts, name, default)
if isfield(opts, name), v = opts.(name); else, v = default; end
end

function w = rotvec(R)
%ROTVEC  Axis-angle (rotation vector) for small-angle use in the error term.
theta = acos(min(1, max(-1, (trace(R)-1)/2)));
if theta < 1e-9
    w = 0.5*[R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];
else
    axis_ = (1/(2*sin(theta))) * [R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];
    w = axis_ * theta;
end
end
