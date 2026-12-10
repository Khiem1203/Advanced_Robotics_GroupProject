% Step 4 - Visualize the GoFa (from URDF + STL meshes) at a few configurations,
% and overlay the end-effector frame computed by our own FK_gofa, as a
% sanity-check picture (not just numbers).

urdf_path = fullfile(fileparts(mfilename('fullpath')), ...
    '..', '..', 'extracted', 'gofa_urdf', 'gofa', 'gofa.urdf');
urdf_path = char(java.io.File(urdf_path).getCanonicalPath());
robot = importrobot(urdf_path);
robot.DataFormat = 'row';

out_dir = fileparts(mfilename('fullpath'));

configs = {
    [0 0 0 0 0 0],              'config_zero.png';
    [0 -pi/3 pi/4 0 pi/12 0],   'config_2.png';
    [pi/6 pi/6 -pi/4 pi/3 -pi/6 pi/4], 'config_3.png'
};

for i = 1:size(configs,1)
    q = configs{i,1};
    f = figure('Visible','off','Position',[100 100 800 700]);
    show(robot, q, 'Frames','off', 'PreservePlot', false);
    hold on
    axis equal
    view(135,20)
    title(sprintf('GoFa - q = [%s] rad', num2str(q,'%.2f ')));

    % overlay end-effector frame from our own FK_gofa
    T = FK_gofa(q);
    o = T(1:3,4);
    L = 0.08;
    colors = {'r','g','b'};
    for ax = 1:3
        v = T(1:3,ax);
        quiver3(o(1),o(2),o(3), v(1)*L,v(2)*L,v(3)*L, 'Color',colors{ax}, 'LineWidth',2, 'MaxHeadSize',0.5);
    end
    plot3(o(1),o(2),o(3),'ko','MarkerFaceColor','k','MarkerSize',5);

    exportgraphics(f, fullfile(out_dir, configs{i,2}), 'Resolution', 150);
    close(f);
    fprintf('Saved %s\n', configs{i,2});
end
