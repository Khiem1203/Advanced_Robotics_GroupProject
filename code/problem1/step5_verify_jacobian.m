%% step5_verify_jacobian.m
% Checkpoint 2: verify Jacobian_gofa against (a) finite-difference FK and
% (b) MATLAB's geometricJacobian on the imported rigidBodyTree, then scan
% for singular configurations.

here = fileparts(mfilename('fullpath'));
addpath(here);
urdf_path = fullfile(here, '..', '..', 'extracted', 'gofa_urdf', 'gofa', 'gofa.urdf');
robot = importrobot(urdf_path);
robot.DataFormat = 'row';
eeName = 'end_effector';

jointNames = {'joint1','joint2','joint3','joint4','joint5','joint6'};

rng(1);
testConfigs = [ zeros(1,6)
                [10 -20 30 15 -45 60]*pi/180
                [-90 45 -60 90 30 -120]*pi/180
                (rand(10,6)*2-1)*pi ];

fprintf('cfg   max|J_analytic - J_finitediff|   max|J_analytic - J_matlab|\n');
maxErrFD = 0; maxErrMatlab = 0;
for c = 1:size(testConfigs,1)
    q = testConfigs(c,:);

    % --- analytic ---
    J = Jacobian_gofa(q);

    % --- finite-difference Jacobian (position via central difference,
    %     angular velocity recovered from dR*R' ~ skew(omega)) ---
    h = 1e-6;
    T0 = FK_gofa(q);
    Jfd = zeros(6,6);
    for i = 1:6
        dq = zeros(1,6); dq(i) = h;
        Tp = FK_gofa(q+dq);
        Tm = FK_gofa(q-dq);
        Jfd(1:3,i) = (Tp(1:3,4) - Tm(1:3,4)) / (2*h);
        dR = (Tp(1:3,1:3) - Tm(1:3,1:3)) / (2*h) * T0(1:3,1:3)';
        Jfd(4:6,i) = [dR(3,2); dR(1,3); dR(2,1)];
    end
    errFD = max(abs(J(:) - Jfd(:)));

    % --- MATLAB geometricJacobian on rigidBodyTree (base frame) ---
    Jm = geometricJacobian(robot, q, eeName); % rows: [wx;wy;wz;vx;vy;vz]
    Jm = [Jm(4:6,:); Jm(1:3,:)];                   % reorder to [v;w] like ours
    errMatlab = max(abs(J(:) - Jm(:)));

    fprintf('%3d        %.3e                      %.3e\n', c, errFD, errMatlab);
    maxErrFD = max(maxErrFD, errFD);
    maxErrMatlab = max(maxErrMatlab, errMatlab);
end
fprintf('\nMax error vs finite-difference : %.3e\n', maxErrFD);
fprintf('Max error vs MATLAB geometricJacobian : %.3e\n', maxErrMatlab);

%% Singularity scan
fprintf('\n--- Singularity scan (random sampling, joint limits) ---\n');
lims = [ -3.14159 3.14159
         -2.79253 2.79253
         -1.48353 4.71239
         -3.14159 3.14159
         -2.09440 2.09440
         -3.14159 3.14159 ]; % from gofa.urdf joint limits (rad)

N = 200000;
rng(2);
Q = lims(:,1)' + rand(N,6).*(lims(:,2)-lims(:,1))';
detJ = zeros(N,1);
for k = 1:N
    J = Jacobian_gofa(Q(k,:));
    detJ(k) = det(J);
end
[~, idxMin] = min(abs(detJ));
fprintf('Smallest |det(J)| found: %.3e at q = [%s] deg\n', abs(detJ(idxMin)), ...
    num2str(Q(idxMin,:)*180/pi, '%.2f '));

% Known analytic singularities for a 6R arm with spherical wrist:
% 1) Wrist singularity: axis4 and axis6 become collinear -> occurs when
%    joint5 = 0 (since d5=alpha5=0 offsets make axes 4 & 6 parallel there).
q_wrist = [20 -30 40 15 0 -25]*pi/180;
fprintf('\nWrist singularity test (q5=0 deg): det(J) = %.3e\n', det(Jacobian_gofa(q_wrist)));

% 2) Elbow singularity: arm fully stretched (q3 such that link3-link4 chain
%    is straight) -> try q3 = 0 with the a3/a4 offsets aligned.
q_elbow = [0 0 0 0 20 0]*pi/180;
fprintf('Elbow/straight-arm test (q2=q3=0 deg): det(J) = %.3e\n', det(Jacobian_gofa(q_elbow)));

% 3) Shoulder singularity: wrist center lies on joint-1 axis (z0) -> happens
%    when the projection of the wrist center onto the base XY plane is 0.
%    Scan q2,q3 holding q1=q4=q5=q6=0 and report where wrist-center XY norm -> 0.
best = inf; bestq23 = [0 0];
for a2 = linspace(lims(2,1), lims(2,2), 200)
    for a3 = linspace(lims(3,1), lims(3,2), 200)
        [~, dbg] = Jacobian_gofa([0 a2 a3 0 0 0]);
        % wrist center ~ origin of frame 5 (before joints 5,6 contribute translation)
        wc = dbg.o_world(:,5);
        r = norm(wc(1:2));
        if r < best
            best = r; bestq23 = [a2 a3];
        end
    end
end
fprintf('Shoulder singularity test: min horizontal wrist-center offset = %.4f m at q2=%.2f, q3=%.2f deg\n', ...
    best, bestq23(1)*180/pi, bestq23(2)*180/pi);
