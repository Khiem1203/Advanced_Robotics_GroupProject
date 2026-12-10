function [J, debug] = Jacobian_gofa(q, dh)
%JACOBIAN_GOFA  Geometric (space-frame) Jacobian of the GoFa, base_link -> end_effector.
%   J = JACOBIAN_GOFA(q)      uses the derived DH table in gofa_dh_params.mat
%   J = JACOBIAN_GOFA(q, dh)  uses a supplied dh struct (fields a,alpha,d,theta_off)
%
%   q is a 1x6 (or 6x1) vector of joint angles in RADIANS.
%   J is 6x6: rows 1-3 = linear velocity Jacobian (Jv), rows 4-6 = angular
%   velocity Jacobian (Jw), both expressed in the base frame.
%
%   For modified (Craig) DH, T_{i-1,i} = Rx(alpha_{i-1})*Tx(a_{i-1})*Rz(theta_i)*Tz(d_i).
%   Joint i's rotation axis is the z-axis of the frame obtained after applying
%   only Rx(alpha_{i-1})*Tx(a_{i-1}) to frame i-1 (i.e. before the Rz(theta_i)
%   twist). That gives, for a revolute joint i:
%       Jv_i = z_i_world  x  (o_ee - o_i_world)
%       Jw_i = z_i_world

if nargin < 2
    persistent dh_cached
    if isempty(dh_cached)
        s = load(fullfile(fileparts(mfilename('fullpath')), 'gofa_dh_params.mat'));
        dh_cached = s;
    end
    dh = dh_cached;
end

q = q(:)';

T0 = eye(4);
z_world = zeros(3,6);
o_world = zeros(3,6);

for i = 1:6
    Tmid = T0 * Rx(dh.alpha(i)) * Tx(dh.a(i));   % frame right before the Rz(theta_i) twist
    z_world(:,i) = Tmid(1:3,1:3) * [0;0;1];
    o_world(:,i) = Tmid(1:3,4);

    T0 = Tmid * Rz(dh.theta_off(i) + q(i)) * Tz(dh.d(i));
end
T_ee = T0 * dh.T6_tool;
o_ee = T_ee(1:3,4);

Jv = zeros(3,6);
Jw = zeros(3,6);
for i = 1:6
    Jv(:,i) = cross(z_world(:,i), o_ee - o_world(:,i));
    Jw(:,i) = z_world(:,i);
end
J = [Jv; Jw];

if nargout > 1
    debug.z_world = z_world;
    debug.o_world = o_world;
    debug.o_ee = o_ee;
end
end

% ---- small homogeneous-transform helpers (radians) ----
function T = Rx(a)
T = [1 0 0 0; 0 cos(a) -sin(a) 0; 0 sin(a) cos(a) 0; 0 0 0 1];
end
function T = Rz(a)
T = [cos(a) -sin(a) 0 0; sin(a) cos(a) 0 0; 0 0 1 0; 0 0 0 1];
end
function T = Tx(a)
T = eye(4); T(1,4) = a;
end
function T = Tz(d)
T = eye(4); T(3,4) = d;
end
