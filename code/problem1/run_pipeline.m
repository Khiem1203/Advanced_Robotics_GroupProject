function result = run_pipeline(csvFile, outDir, opts)
%RUN_PIPELINE  Checkpoint 4: path file -> joint trajectory pipeline.
%   result = RUN_PIPELINE(csvFile, outDir) reads a path file with columns
%   t, x, y (seconds, metres, in the local 2D frame of the writing
%   surface -- see writing_surface.m), and computes the joint trajectory
%   q(t) that keeps the pen tip on that path with the pen normal to the
%   surface, resolving the pen-tip tracking error via IK warm-started from
%   the previous sample (so the only "slack" left is numeric IK tolerance,
%   reported below).
%
%   This function makes NO assumption about the path other than the
%   column format, so it runs unchanged on any new path file of the same
%   format (Problem 2b / Checkpoint 10).
%
%   Outputs (written into outDir):
%     trajectory.csv  -- columns t,q1..q6 (rad)
%     trajectory.mat  -- t, Q (Nx6), posErr, rotErr, surf
%   result is a struct mirroring trajectory.mat's fields plus timing info.

if nargin < 2 || isempty(outDir)
    outDir = fullfile(fileparts(mfilename('fullpath')), '..', '..', 'data');
end
if nargin < 3, opts = struct(); end
leadTime = getOpt(opts, 'leadTime', 2.0);   % s, smooth move from home to path start
leadN    = getOpt(opts, 'leadN', 100);      % samples for the lead-in/out moves
q_home   = getOpt(opts, 'q_home', zeros(1,6));

if ~exist(outDir, 'dir'), mkdir(outDir); end

here = fileparts(mfilename('fullpath'));
addpath(here);

lims = [ -3.14159 3.14159
         -2.79253 2.79253
         -1.48353 4.71239
         -3.14159 3.14159
         -2.09440 2.09440
         -3.14159 3.14159 ];
ikOpts.limits = lims; ikOpts.maxIter = 300; ikOpts.tolPos = 1e-6; ikOpts.tolRot = 1e-6;

Tbl = readtable(csvFile);
t_path = Tbl.t;
x_path = Tbl.x;
y_path = Tbl.y;
Npath = numel(t_path);

surf = writing_surface();

% A pen's spin about its own tip axis is irrelevant -- only its pointing
% direction matters. Leaving that axis free turns the 6-DOF pose task into
% a 5-DOF task, using the robot's redundant DOF (via the IK's minimum-norm
% step) to stay away from joint limits/singularities along the path instead
% of fighting a fully-constrained orientation that may be unreachable.
ikOpts.freeAxis = -surf.normal;

%% --- lead-in: smooth jtraj from q_home to the IK solution of the path's
%     first point (pen approach, computed from scratch with a zero seed
%     since there is no "previous" point yet) ---
T_start = surface_point_to_pose(surf, x_path(1), y_path(1));
[q_start, infoStart] = IK_gofa(T_start, q_home, ikOpts);
if ~infoStart.success
    warning('Lead-in IK did not fully converge (posErr=%.3e m). Using best effort.', infoStart.posErr);
end
tLead = linspace(0, leadTime, leadN)';
Qlead = jtraj(q_home, q_start, tLead);
tLead_abs = tLead - leadTime;   % negative time, ends at t=0 (path start)

%% --- main drawing phase: per-sample IK, warm-started from the previous
%     joint solution. Because the path is densely sampled (the supplied
%     lemniscate: dt = 0.01 s) and IK is warm-started, this directly gives
%     a smooth joint trajectory -- no separate jtraj/mstraj blending is
%     needed inside the drawing phase itself. ---
Q = zeros(Npath, 6);
posErr = zeros(Npath, 1);
rotErr = zeros(Npath, 1);
q_prev = q_start;
for k = 1:Npath
    Td = surface_point_to_pose(surf, x_path(k), y_path(k));
    [q_sol, info] = IK_gofa(Td, q_prev, ikOpts);
    Q(k,:) = q_sol;
    posErr(k) = info.posErr;
    rotErr(k) = info.rotErr;
    q_prev = q_sol;
end

%% --- lead-out: smooth jtraj back to q_home ---
tTrail = linspace(0, leadTime, leadN)';
Qtrail = jtraj(Q(end,:), q_home, tTrail);
tTrail_abs = t_path(end) + tTrail;

%% --- assemble full trajectory timeline ---
t_full = [tLead_abs; t_path; tTrail_abs(2:end)];
Q_full = [Qlead; Q; Qtrail(2:end,:)];

%% --- save outputs ---
trajTbl = table(t_full, Q_full(:,1), Q_full(:,2), Q_full(:,3), Q_full(:,4), Q_full(:,5), Q_full(:,6), ...
    'VariableNames', {'t','q1','q2','q3','q4','q5','q6'});
writetable(trajTbl, fullfile(outDir, 'trajectory.csv'));

result.t = t_full;
result.Q = Q_full;
result.t_path = t_path;
result.Q_path = Q;
result.posErr = posErr;
result.rotErr = rotErr;
result.surf = surf;
save(fullfile(outDir, 'trajectory.mat'), '-struct', 'result');

fprintf('Pipeline done: %d lead-in + %d path + %d lead-out samples -> %s\n', ...
    leadN, Npath, leadN-1, fullfile(outDir, 'trajectory.csv'));
fprintf('Drawing-phase pen-tip tracking error: max pos = %.3e m, max rot = %.3e rad\n', ...
    max(posErr), max(rotErr));
end

function v = getOpt(opts, name, default)
if isfield(opts, name), v = opts.(name); else, v = default; end
end
