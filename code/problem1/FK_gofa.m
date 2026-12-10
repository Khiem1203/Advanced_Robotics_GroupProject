function T = FK_gofa(q, dh)
%FK_GOFA  Forward kinematics of the GoFa, base_link -> end_effector.
%   T = FK_GOFA(q)      uses the derived DH table in gofa_dh_params.mat
%   T = FK_GOFA(q, dh)  uses a supplied dh struct (fields a,alpha,d,theta_off,T6_tool)
%
%   q is a 1x6 (or 6x1) vector of joint angles in RADIANS.

if nargin < 2
    persistent dh_cached
    if isempty(dh_cached)
        s = load(fullfile(fileparts(mfilename('fullpath')), 'gofa_dh_params.mat'));
        dh_cached = s;
    end
    dh = dh_cached;
end

q = q(:)';
T = eye(4);
for i = 1:6
    T = T * DH_transform_num(dh.a(i), dh.alpha(i), dh.d(i), dh.theta_off(i) + q(i));
end
T = T * dh.T6_tool;
end
