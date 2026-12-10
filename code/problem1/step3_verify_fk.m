% Step 3 - Verify FK_gofa (our DH-derived FK) against the independent
% reference built directly from gofa.urdf via importrobot (step 1).

urdf_path = fullfile(fileparts(mfilename('fullpath')), ...
    '..', '..', 'extracted', 'gofa_urdf', 'gofa', 'gofa.urdf');
urdf_path = char(java.io.File(urdf_path).getCanonicalPath());
robot = importrobot(urdf_path);
robot.DataFormat = 'row';

rng(42);
test_configs = [ ...
    0      0      0      0      0      0;
    0     -pi/2   0      0      pi/2   0;
    0     -pi/3   pi/4   0      pi/12  0;
    pi/6   pi/6  -pi/4   pi/3  -pi/6   pi/4;
    -0.8    0.4    1.1   -0.6    0.9   -1.3];
test_configs = [test_configs; (rand(10,6)-0.5)*2*pi*0.6]; % more random configs

fprintf('%4s %12s %12s\n','cfg','pos err[mm]','rot err[deg]');
max_pos_err = 0; max_rot_err = 0;
for i = 1:size(test_configs,1)
    q = test_configs(i,:);
    T_ref = getTransform(robot, q, 'end_effector', 'base_link');
    T_my  = FK_gofa(q);

    pos_err = norm(T_ref(1:3,4) - T_my(1:3,4)) * 1000; % mm
    R_err = T_ref(1:3,1:3)' * T_my(1:3,1:3);
    ang_err = rad2deg(acos(max(min((trace(R_err)-1)/2,1),-1)));

    fprintf('%4d %12.4f %12.4f\n', i, pos_err, ang_err);
    max_pos_err = max(max_pos_err, pos_err);
    max_rot_err = max(max_rot_err, ang_err);
end
fprintf('\nMax position error: %.6f mm\n', max_pos_err);
fprintf('Max orientation error: %.6f deg\n', max_rot_err);
