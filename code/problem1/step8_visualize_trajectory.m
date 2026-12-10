%% step8_visualize_trajectory.m
% Checkpoint 4: visual verification (plot) + video of the simulated robot
% drawing the lemniscate on the (estimated) writing surface.

here = fileparts(mfilename('fullpath'));
addpath(here);
r = load(fullfile(here, '..', '..', 'data', 'trajectory.mat'));

%% --- tracking-error plot: commanded path vs. reconstructed pen-tip path ---
Npath = numel(r.t_path);
penPos = zeros(Npath, 3);
for k = 1:Npath
    T = FK_gofa(r.Q_path(k,:));
    penPos(k,:) = T(1:3,4)';
end
% project pen-tip position back into the surface's local (x,y)
surf = r.surf;
rel = penPos - surf.origin';
x_rec = rel * surf.xdir;
y_rec = rel * surf.ydir;

figPath = figure('Visible','off');
subplot(1,2,1);
plot(x_rec, y_rec, 'b-', 'LineWidth', 1.2); axis equal; grid on;
xlabel('x_{surface} (m)'); ylabel('y_{surface} (m)');
title('Pen-tip path reconstructed from FK(q(t))');
subplot(1,2,2);
plot(r.t_path, r.posErr*1000, 'r-'); grid on;
xlabel('t (s)'); ylabel('pen-tip position error (mm)');
title(sprintf('Tracking error (max %.3f mm)', max(r.posErr)*1000));
exportgraphics(figPath, fullfile(here, 'trajectory_tracking.png'), 'Resolution', 150);
fprintf('Saved trajectory_tracking.png\n');

%% --- 3D robot animation video ---
urdf_path = fullfile(here, '..', '..', 'extracted', 'gofa_urdf', 'gofa', 'gofa.urdf');
robot = importrobot(urdf_path);
robot.DataFormat = 'row';

figAnim = figure('Visible','off', 'Position', [100 100 900 700]);
ax = show(robot, r.Q(1,:), 'Frames','off', 'PreservePlot', false);
hold(ax, 'on');
view(ax, 135, 25);
camlight(ax);
axis(ax, 'equal');
xlim(ax, [-0.6 0.9]); ylim(ax, [-0.6 0.6]); zlim(ax, [-0.3 1.0]);
plot3(ax, penPos(:,1), penPos(:,2), penPos(:,3), 'b-', 'LineWidth', 1.5);
trailLine = plot3(ax, nan, nan, nan, 'r-', 'LineWidth', 2.5);

vw = VideoWriter(fullfile(here, 'gofa_lemniscate.mp4'), 'MPEG-4');
vw.FrameRate = 30;
open(vw);

step = max(1, round(size(r.Q,1) / (20*vw.FrameRate))); % cap video to ~20s real-time
drawnum = 0;
for k = 1:step:size(r.Q,1)
    show(robot, r.Q(k,:), 'Parent', ax, 'Frames','off', 'PreservePlot', false);
    % trailing pen mark only during the drawing phase (indices offset by leadN)
    leadN = numel(r.t) - Npath - (numel(r.t) - Npath - numel(find(r.t<r.t_path(1))));
    idxInPath = find(r.t_path <= r.t(k), 1, 'last');
    if ~isempty(idxInPath) && r.t(k) >= r.t_path(1) && r.t(k) <= r.t_path(end)
        set(trailLine, 'XData', penPos(1:idxInPath,1), 'YData', penPos(1:idxInPath,2), 'ZData', penPos(1:idxInPath,3));
    end
    title(ax, sprintf('t = %.2f s', r.t(k)));
    drawnow;
    writeVideo(vw, getframe(figAnim));
    drawnum = drawnum + 1;
end
close(vw);
fprintf('Saved gofa_lemniscate.mp4 (%d frames)\n', drawnum);
