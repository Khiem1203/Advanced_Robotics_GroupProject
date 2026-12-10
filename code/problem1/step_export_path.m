%% step_export_path.m
% Export the supplied lemniscate (trajectory_data.mat) to data/path.csv in
% the exact format the assignment specifies: columns t, x, y (s, m), in
% the 2D frame of the writing surface. This is Problem 1d.2 ("Path file").

here = fileparts(mfilename('fullpath'));
s = load(fullfile(here, '..', '..', 'extracted', '01_PA_supporting_docs', ...
    'PA_supporting_docs', 'problem1', 'trajectory_data.mat'));
L = s.lem_trajectory;  % [t x y z], z is always 0 (planar path in local frame)

outDir = fullfile(here, '..', '..', 'data');
if ~exist(outDir, 'dir'), mkdir(outDir); end
outFile = fullfile(outDir, 'path.csv');

T = table(L(:,1), L(:,2), L(:,3), 'VariableNames', {'t','x','y'});
writetable(T, outFile);
fprintf('Wrote %d points to %s\n', size(L,1), outFile);
fprintf('t range: [%.3f, %.3f] s, x range: [%.4f, %.4f] m, y range: [%.4f, %.4f] m\n', ...
    min(L(:,1)), max(L(:,1)), min(L(:,2)), max(L(:,2)), min(L(:,3)), max(L(:,3)));
