% Step 1 - Independent FK reference, built directly from gofa.urdf
% This does NOT use our own DH derivation - it uses MATLAB's own URDF
% parser (importrobot) as the "independent reference" the assignment
% requires for verifying our hand-derived FK later.

urdf_path = fullfile(fileparts(mfilename('fullpath')), ...
    '..', '..', 'extracted', 'gofa_urdf', 'gofa', 'gofa.urdf');
urdf_path = char(java.io.File(urdf_path).getCanonicalPath());

robot = importrobot(urdf_path);
robot.DataFormat = 'row';
showdetails(robot)

test_configs = [ ...
    0      0      0      0      0      0;
    0     -pi/2   0      0      pi/2   0;
    0     -pi/3   pi/4   0      pi/12  0;
    pi/6   pi/6  -pi/4   pi/3  -pi/6   pi/4];

fprintf('\n=== FK reference (base_link -> end_effector) ===\n');
for i = 1:size(test_configs,1)
    q = test_configs(i,:);
    T = getTransform(robot, q, 'end_effector', 'base_link');
    fprintf('\n-- Config %d: q = [%s] rad --\n', i, num2str(q, '%.4f '));
    disp(T)
end
