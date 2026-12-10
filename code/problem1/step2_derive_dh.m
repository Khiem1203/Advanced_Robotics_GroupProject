% Step 2 - Automatically derive Modified (Craig) DH parameters for GoFa
% directly from its URDF joint geometry, using the standard common-normal
% construction between consecutive joint axes. This uses the SAME
% convention (and matrix form) as DH_transform.m from the Mirobot example.
%
% Joint axis i (i=1..6) is a line in 3D space: point P(:,i+1) + direction
% Z(:,i+1), both expressed in the base frame. The relation between the
% geometry of axis i-1 and axis i (i.e. a_{i-1}, alpha_{i-1}) only depends
% on the FIXED mechanical structure between link i-1 and link i, so it is
% valid to read these axes at any single reference configuration; q = 0
% is used here.

urdf_path = fullfile(fileparts(mfilename('fullpath')), ...
    '..', '..', 'extracted', 'gofa_urdf', 'gofa', 'gofa.urdf');
urdf_path = char(java.io.File(urdf_path).getCanonicalPath());
robot = importrobot(urdf_path);
robot.DataFormat = 'row';
q0 = zeros(1,6);

bodyNames = {'link1','link2','link3','link4','link5','link6'};

% P(:,1)/Z(:,1) = "axis 0" = base frame z-axis through the origin.
% P(:,k+1)/Z(:,k+1) = axis of joint k (k = 1..6), in base frame, at q=0.
P = zeros(3,7); Z = zeros(3,7);
P(:,1) = [0;0;0]; Z(:,1) = [0;0;1];
for k = 1:6
    T = getTransform(robot, q0, bodyNames{k}, 'base_link');
    P(:,k+1) = T(1:3,4);
    Z(:,k+1) = T(1:3,3);
end
T_ef_base0 = getTransform(robot, q0, 'end_effector', 'base_link');

% --- common normal between every consecutive pair (axis k-1, axis k) ---
a      = zeros(1,6);
alpha  = zeros(1,6);
Fprev  = zeros(3,6);   % foot of the common normal ON axis (k-1)
Gcur   = zeros(3,6);   % foot of the common normal ON axis k
nvec   = zeros(3,6);   % common normal unit direction  (= x_{k-1})
for k = 1:6
    p1 = P(:,k);   u1 = Z(:,k);
    p2 = P(:,k+1); u2 = Z(:,k+1);
    w = cross(u1,u2); nrm = norm(w);
    if nrm < 1e-9
        % Parallel (here: coincident) axes -> alpha = 0, a = perpendicular
        % distance between the lines. The common-normal direction is then
        % free to choose; pick any unit vector perpendicular to u1.
        alpha(k) = 0;
        v = p2 - p1;
        v_perp = v - dot(v,u1)*u1;
        a(k) = norm(v_perp);
        if a(k) > 1e-9
            xhat = v_perp / a(k);
        else
            ref = [1;0;0];
            if abs(dot(ref,u1)) > 0.9, ref = [0;1;0]; end
            xhat = ref - dot(ref,u1)*u1;
            xhat = xhat / norm(xhat);
        end
        Fprev(:,k) = p1;
        Gcur(:,k)  = p2 + dot(p1-p2,u2)*u2;   % projection of p1 onto axis k
        nvec(:,k)  = xhat;
        continue
    end
    xhat = w / nrm;
    alpha(k) = atan2(nrm, dot(u1,u2));
    a(k)     = dot(xhat, p2 - p1);
    c = dot(u1,u2);
    A = dot(p2-p1, u1);
    B = dot(p2-p1, u2);
    sol = [1 -c; c -1] \ [A; B];
    t1 = sol(1); t2 = sol(2);
    Fprev(:,k) = p1 + t1*u1;
    Gcur(:,k)  = p2 + t2*u2;
    nvec(:,k)  = xhat;
end
% a(k), alpha(k) above are exactly a_{k-1}, alpha_{k-1} in DH notation.

% --- d_i, theta_offset_i, frame origin O_i, for joint i = 1..6 ---
d         = zeros(1,6);
theta_off = zeros(1,6);
Origin    = zeros(3,6);
for i = 1:5
    zi = Z(:,i+1);
    Gi = Gcur(:,i);       % where x_{i-1} (=n_i) meets axis i
    Fi = Fprev(:,i+1);    % where x_i     (=n_{i+1}) meets axis i
    d(i) = dot(Fi - Gi, zi);
    ni   = nvec(:,i);
    nip1 = nvec(:,i+1);
    theta_off(i) = atan2(dot(cross(ni,nip1), zi), dot(ni,nip1));
    Origin(:,i)  = Fi;
end
% Joint 6: no physical joint 7, so x_6 is a free choice. We reuse x_5's
% direction (already guaranteed perpendicular to axis 6) -> d_6 = 0,
% theta offset_6 = 0 by construction. The tool transform below absorbs
% any remaining fixed offset to the true end-effector frame.
d(6) = 0; theta_off(6) = 0; Origin(:,6) = Gcur(:,6);

% --- build the 6 DH frames (for the tool-transform calc / sanity plot) ---
Tf = cell(1,6);
for i = 1:6
    zi = Z(:,i+1);
    if i < 6
        xi = nvec(:,i+1);
    else
        xi = nvec(:,6);
    end
    xi = xi - dot(xi,zi)*zi; xi = xi / norm(xi);
    yi = cross(zi, xi);
    Tf{i} = [xi, yi, zi, Origin(:,i); 0 0 0 1];
end
T6_tool = Tf{6} \ T_ef_base0;   % fixed offset from DH frame 6 to the real end-effector

fprintf('--- Derived Modified (Craig) DH parameters ---\n');
fprintf('%3s %10s %12s %10s %12s\n','i','a_{i-1}[m]','alpha_{i-1}[deg]','d_i[m]','theta_off_i[deg]');
for i = 1:6
    fprintf('%3d %10.5f %12.4f %10.5f %12.4f\n', ...
        i, a(i), rad2deg(alpha(i)), d(i), rad2deg(theta_off(i)));
end
fprintf('\nTool transform T(frame6 -> end_effector):\n');
disp(T6_tool)

save(fullfile(fileparts(mfilename('fullpath')), 'gofa_dh_params.mat'), ...
    'a','alpha','d','theta_off','T6_tool');
