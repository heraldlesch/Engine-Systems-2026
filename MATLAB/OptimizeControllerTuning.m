function tuning = OptimizeControllerTuning(tuning, lin, nom, params, options, tEnd, optSet)
% Controller tuning optimization wrt competition cost J
%   Phase 1 (optional, optSet.globalSearch = true):
%            global search within bounds, in log space: surrogateopt if the
%            Global Optimization Toolbox is installed, else Latin hypercube sweep
%   Phase 2: local refinement with fminsearch, starting from the best point
%            of phase 1, or directly from the tuning given in Main
%
% Only the parameters in optSet.names are optimized (e.g. {'KI','r1','r2','q'});
% all others (e.g. Ts) stay as given in tuning.
%
% optSet fields: globalSearch, names, lb, ub, maxEvalsGlobal, maxIterLocal


fprintf('\n============== TUNING OPTIMIZATION ==============\n');

names = optSet.names;

% Bounds and starting point in log space (parameters stay positive,
% factors of 10 up or down are treated equally)
lb = log(optSet.lb);
ub = log(optSet.ub);
z0 = log(cellfun(@(nm) tuning.(nm), names));
z0 = min(max(z0, lb), ub);                     % clip start into bounds

costFun = @(z) Costfunction_Controller(z, names, tuning, lin, nom, params, options, tEnd);

% Suppress Simulink warnings (e.g. stalls) during the search,
% restored automatically when the function ends (also on error / Ctrl+C)
warnState = warning('off', 'all');
cleanup = onCleanup(@() warning(warnState)); %#ok<NASGU>

%% Phase 1: global search (optional)
% Uses surrogateopt if the Global Optimization Toolbox is installed,
% otherwise a Latin hypercube sweep (no toolbox needed)
if optSet.globalSearch
    rng(0);                                    % reproducible search
    evalLog('reset');
    hasGADS = ~isempty(ver('globaloptim')) && license('test', 'GADS_Toolbox');

    if hasGADS
        fprintf('\n--- Phase 1: global search (surrogateopt, %d evaluations) ---\n', optSet.maxEvalsGlobal);
        optsGlobal = optimoptions('surrogateopt', ...
            'MaxFunctionEvaluations', optSet.maxEvalsGlobal, ...
            'InitialPoints', z0, ...
            'Display', 'off', ...
            'PlotFcn', []);
        [zStart, Jglobal] = surrogateopt(costFun, lb, ub, optsGlobal);

    else
        fprintf('\n--- Phase 1: global search (Latin hypercube sweep, %d evaluations) ---\n', optSet.maxEvalsGlobal);
        N = optSet.maxEvalsGlobal;
        d = numel(names);

        % Latin hypercube in [0,1]^d: each parameter gets N distinct levels
        U = zeros(N, d);
        for j = 1:d
            U(:, j) = (randperm(N)' - rand(N, 1)) / N;
        end
        Z = lb + U .* (ub - lb);               % map into log-space bounds
        Z(1, :) = z0;                          % always test the tuning from Main

        Jsweep = zeros(N, 1);
        for k = 1:N
            Jsweep(k) = costFun(Z(k, :));
        end
        [Jglobal, iBest] = min(Jsweep);
        zStart = Z(iBest, :);
    end
else
    fprintf('\n--- Global search skipped: starting from tuning in Main ---\n');
    zStart = log(cellfun(@(nm) tuning.(nm), names));   % unclipped start values
end

%% Phase 2: local refinement
fprintf('\n--- Phase 2: local refinement (fminsearch, max %d iterations) ---\n', optSet.maxIterLocal);
evalLog('reset');
optsLocal = optimset('Display', 'off', 'MaxIter', optSet.maxIterLocal);
[zLocal, Jlocal] = fminsearch(costFun, zStart, optsLocal);

%% Assign optimal tuning parameters
optpar = exp(zLocal);
for k = 1:numel(names)
    tuning.(names{k}) = optpar(k);
end

if optSet.globalSearch
    fprintf('\nJ after global search: %.2f  ->  after refinement: %.2f\n', Jglobal, Jlocal);
else
    fprintf('\nJ after refinement: %.2f\n', Jlocal);
end
fprintf('Optimal tuning: KI = %.4g, r1 = %.4g, r2 = %.4g, q = %.4g\n', ...
        tuning.KI, tuning.r1, tuning.r2, tuning.q);
end


function J = Costfunction_Controller(z, names, tuning, lin, nom, params, options, tEnd) %#ok<INUSD> params used by Simulink model
% Cost of one parameter set z (log space). Specs are enforced via penalties:
%   unstable / synthesis or sim failed  -> 1e4
%   mu < 0.5 or wc > 4 rad/s            -> 1e3 + violation (no simulation needed)
%   sim stopped early (Stop Simulation) -> 2e3 ... 5e3, the later the stall, the smaller
%   speed dips below 50 rad/s           -> J + 500 + depth of the dip

% Assign new tuning values
par = exp(z);
for k = 1:numel(names)
    tuning.(names{k}) = par(k);
end
parStr = strjoin(cellfun(@(nm, v) sprintf('%s=%.3g', nm, v), names, num2cell(par), ...
                 'UniformOutput', false), ', ');

% Build controller (silent)
try
    ctrl = ControllerSynthesis(lin, tuning, false);
catch
    ctrl = struct('stable', false);   % synthesis failed (e.g. lqr at extreme weights)
end

if ~ctrl.stable
    J = 1e4;
    status = 'unstable';

elseif ctrl.mu < 0.5 || ctrl.wc > 4
    J = 1e3 + 1e3 * max(0, 0.5 - ctrl.mu) + 1e2 * max(0, ctrl.wc - 4);
    status = sprintf('spec violated (mu=%.2f, wc=%.2f)', ctrl.mu, ctrl.wc);

else
    % Controller + normalization (read by ControllerTestModel)
    ISCS_Ad = ctrl.Ad;  ISCS_Bd = ctrl.Bd;  ISCS_Cd = ctrl.Cd;  ISCS_Dd = ctrl.Dd;
    Ad = ISCS_Ad;  Bd = ISCS_Bd;  Cd = ISCS_Cd;  Dd = ISCS_Dd;   %#ok<NASGU> both names, in case a block uses Ad..Dd
    ISCS_Tu = diag([nom.u_alpha, nom.du_ign]);                    %#ok<NASGU>
    ISCS_Ty = nom.omega_e;                                        %#ok<NASGU>

    try
        out = sim('ControllerTestModel', tEnd, options.sim_options);
        tStop = out.omega_e.Time(end);

        if tStop < tEnd - 1e-6
            % stopped early by Stop Simulation block (omega_e < 45) -> stalled
            J = 2e3 + 3e3 * (1 - tStop / tEnd);
            status = sprintf('stall at t = %.1f s', tStop);
        else
            J = AnalyzeNonlinearController(out, nom, tuning, false);
            omega_min = min(out.omega_e.Data);
            if omega_min < 50
                J = J + 500 + 20 * (50 - omega_min);   % stall penalty, grows with depth
                status = sprintf('stall (min omega=%.0f)', omega_min);
            else
                status = 'ok';
            end
        end
    catch
        J = 1e4;
        status = 'sim failed';
    end
end

[n, Jbest] = evalLog('add', J);
fprintf('  Eval %3d: J = %9.2f | best = %9.2f | %-30s (%s)\n', n, J, Jbest, status, parStr);
end


function [n, Jbest] = evalLog(cmd, J)
% Persistent evaluation counter and best J so far
%   evalLog('reset')   -> count = 0, best = Inf
%   evalLog('add', J)  -> count + 1, best = min(best, J)
persistent count best
if isempty(count) || strcmp(cmd, 'reset')
    count = 0;
    best  = inf;
end
if strcmp(cmd, 'add')
    count = count + 1;
    best  = min(best, J);
end
n = count;
Jbest = best;
end
