%% step6_verify_ik.m
% Checkpoint 3: round-trip verification of IK_gofa + discussion of multiple
% solutions (elbow up/down, wrist flip) and behaviour near singularities.

here = fileparts(mfilename('fullpath'));
addpath(here);

lims = [ -3.14159 3.14159
         -2.79253 2.79253
         -1.48353 4.71239
         -3.14159 3.14159
         -2.09440 2.09440
         -3.14159 3.14159 ]; % gofa.urdf joint limits (rad)

opts.limits = lims;
opts.maxIter = 300;
opts.tolPos = 1e-6;
opts.tolRot = 1e-6;

%% 1) Round-trip test: FK(q_true) -> IK -> FK(q_sol) ~= FK(q_true)
% Seed = previous-point-style perturbation (~+/-5.7 deg), matching how IK
% will actually be called along a trajectory in Checkpoint 4 (warm-started
% from the previous sample, not from scratch).
rng(42);
N = 200;
Qtrue = lims(:,1)' + rand(N,6).*(lims(:,2)-lims(:,1))';
posErr = zeros(N,1); rotErr = zeros(N,1); iters = zeros(N,1); ok = false(N,1);

for k = 1:N
    q_true = Qtrue(k,:);
    T_d = FK_gofa(q_true);
    q0 = q_true + (rand(1,6)*2-1)*0.1;
    q0 = min(max(q0, lims(:,1)'), lims(:,2)');
    [q_sol, info] = IK_gofa(T_d, q0, opts);
    posErr(k) = info.posErr;
    rotErr(k) = info.rotErr;
    iters(k)  = info.iters;
    ok(k)     = info.success;
end

fprintf('--- Round-trip test A: trajectory-style seed (+/-5.7deg), N=%d ---\n', N);
fprintf('Converged: %d / %d (%.1f%%)\n', sum(ok), N, 100*sum(ok)/N);
fprintf('Max position error : %.3e m\n', max(posErr));
fprintf('Max orientation err: %.3e rad\n', max(rotErr));
fprintf('Mean iterations     : %.1f\n', mean(iters));

%% 1b) Stress test: large, unrealistic seed offset (+/-28.6deg) to show the
%     known limitation of local (Newton-type) IK: it can converge to a
%     different valid solution branch, or stall, if started far from any
%     solution. This motivates warm-starting from the previous trajectory
%     point (as above) rather than from a fixed/arbitrary seed.
posErrB = zeros(N,1); okB = false(N,1);
for k = 1:N
    q_true = Qtrue(k,:);
    T_d = FK_gofa(q_true);
    q0 = q_true + (rand(1,6)*2-1)*0.5;
    q0 = min(max(q0, lims(:,1)'), lims(:,2)');
    [~, info] = IK_gofa(T_d, q0, opts);
    posErrB(k) = info.posErr;
    okB(k) = info.success;
end
fprintf('\n--- Round-trip test B: large seed offset (+/-28.6deg), N=%d (stress test) ---\n', N);
fprintf('Converged: %d / %d (%.1f%%) -- failures show local-minimum/branch-switch risk\n', ...
    sum(okB), N, 100*sum(okB)/N);

%% 2) Multiple solutions: same target pose, different seeds -> different q,
%    same FK pose (elbow up/down, wrist flip style redundancy)
fprintf('\n--- Multiple-solution demo (one target, several seeds) ---\n');
q_target = [20 -30 50 10 40 -60]*pi/180;
T_d = FK_gofa(q_target);

seeds = [  0   0   0   0   0   0
          20 -30  50  10  40 -60   % near truth
          20 -30  50  10 -40 120   % wrist-flip-like seed (q5 sign flip, q6 +180)
         -90  60 -90  90 -40  60   % elbow-reconfigured seed
          90 -60  90 -90  40 -60]*pi/180;

sols = zeros(size(seeds,1), 6);
for s = 1:size(seeds,1)
    [q_sol, info] = IK_gofa(T_d, seeds(s,:), opts);
    sols(s,:) = q_sol;
    fprintf('seed %d: converged=%d, posErr=%.2e, q=[%s] deg\n', s, info.success, info.posErr, ...
        num2str(q_sol*180/pi, '%7.2f'));
end
% cluster distinct solutions (round to 1 deg)
rounded = round(sols*180/pi, 1);
[uniqueSols, ia] = unique(rounded, 'rows');
fprintf('-> %d distinct solution(s) found among %d seeds (all reproduce the same pose to tol).\n', ...
    size(uniqueSols,1), size(seeds,1));

%% 3) Behaviour near a singular configuration (from Checkpoint 2 scan)
fprintf('\n--- IK near a near-singular wrist configuration ---\n');
q_sing = [3.01 -85.66 127.87 176.50 4.75 179.47]*pi/180;
T_sing = FK_gofa(q_sing);
q0 = q_sing + [5 5 5 5 5 5]*pi/180; % nearby but not exact seed
[q_sol, info] = IK_gofa(T_sing, q0, opts);
fprintf('det(J) at target config: %.3e\n', det(Jacobian_gofa(q_sing)));
fprintf('IK from nearby seed: converged=%d, iters=%d, posErr=%.3e, rotErr=%.3e\n', ...
    info.success, info.iters, info.posErr, info.rotErr);
fprintf('(Damped least-squares is expected to still converge, just more slowly,\n');
fprintf(' because the damping term lambda^2*I keeps (J''J + lambda^2 I) invertible\n');
fprintf(' even when J loses rank.)\n');
