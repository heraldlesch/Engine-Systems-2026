function [op, nom, lin, ctrl, Jopt] = ...
    OptimizeOperatingPoint(tuning, params, options, tEnd, optSetOP)

fprintf('Anzahl Eingabeargumente: %d\n', nargin);

if nargin < 5
    error('OptimizeOperatingPoint wurde ohne optSetOP aufgerufen!');
end

disp(optSetOP);

fprintf('\n========== OPERATING POINT OPTIMIZATION ==========\n');

%% Bounds and initial point

lb = log(optSetOP.lb(:))';
ub = log(optSetOP.ub(:))';
z0 = log(optSetOP.x0(:))';
z0 = min(max(z0, lb), ub);

costFun = @(z) Costfunction_OP( ...
    z, tuning, params, options, tEnd);

warnState = warning('off', 'all');
cleanupWarning = onCleanup(@() warning(warnState)); %#ok<NASGU>

%% Phase 1: Global search

if optSetOP.globalSearch

    rng(0);
    evalLog_OP('reset');

    hasGADS = ~isempty(ver('globaloptim')) && ...
              license('test', 'GADS_Toolbox');

    if hasGADS

        fprintf('\n--- Global search: surrogateopt ---\n');

        optsGlobal = optimoptions('surrogateopt', ...
            'MaxFunctionEvaluations', optSetOP.maxEvalsGlobal, ...
            'InitialPoints', z0', ...
            'Display', 'off', ...
            'PlotFcn', []);

        [zStart, Jglobal] = surrogateopt( ...
            costFun, lb, ub, optsGlobal);

    else

        fprintf('\n--- Global search: Latin hypercube ---\n');

        N = optSetOP.maxEvalsGlobal;
        d = numel(z0);

        U = zeros(N,d);

        for j = 1:d
            U(:,j) = (randperm(N)' - rand(N,1)) / N;
        end

        Z = lb + U .* (ub-lb);
        Z(1,:) = z0';

        Jsweep = zeros(N,1);

        for k = 1:N
            Jsweep(k) = costFun(Z(k,:)');
        end

        [Jglobal, iBest] = min(Jsweep);
        zStart = Z(iBest,:)';

    end

else

    fprintf('\n--- Global search skipped ---\n');
    zStart = z0;

end

%% Phase 2: Local refinement

fprintf('\n--- Local refinement: fminsearch ---\n');

evalLog_OP('reset');

optsLocal = optimset( ...
    'Display', 'off', ...
    'MaxIter', optSetOP.maxIterLocal);

[zLocal, Jlocal] = fminsearch( ...
    costFun, zStart, optsLocal);

% Ensure final result is inside bounds
zLocal = min(max(zLocal(:), lb(:)), ub(:));

% Recalculate cost at the bounded final point
Jlocal = costFun(zLocal);

%% Final operating point

xOpt = exp(zLocal);

op.u_alpha = xOpt(1);
op.du_ign = -xOpt(2);

fprintf('\n========== OPTIMAL OPERATING POINT ==========\n');
fprintf('u_alpha = %.4f %%\n', op.u_alpha);
fprintf('du_ign  = %.4f deg CA\n', op.du_ign);
fprintf('J       = %.4f\n', Jlocal);

%% Recalculate final linearization and controller

[Jopt, nom, lin, ctrl] = Evaluate_OP( ...
    zLocal, tuning, params, options, tEnd);

lin.nom = nom;

end


%% ============================================================
function J = Costfunction_OP(z, tuning, params, options, tEnd)

% Penalty for leaving optimization bounds
% Bounds are enforced by the outer optimization function.

persistent lb ub

if isempty(lb)
    % Bounds are set in the main function through the cost wrapper below.
end

[J, ~, ~, ~, ~] = Evaluate_OP( ...
    z, tuning, params, options, tEnd);

end


%% ============================================================
function [J, nom, lin, ctrl, op] = Evaluate_OP( ...
    z, tuning, params, options, tEnd)

% Convert optimization variables into physical operating point

x = exp(z(:));

op.u_alpha = x(1);
op.du_ign = -x(2);

try

    %% Linearization

    [nom, lin] = Linearization_OP( ...
        params, options, op.u_alpha, op.du_ign);

    lin.nom = nom;

    %% Controller synthesis

    ctrl = ControllerSynthesis(lin, tuning, false);

    if ~ctrl.stable

        J = 1e4;
        status = 'unstable';

    elseif ctrl.mu < 0.5 || ctrl.wc > 4

        J = 1e3 ...
            + 1e3 * max(0, 0.5-ctrl.mu) ...
            + 1e2 * max(0, ctrl.wc-4);

        status = sprintf('spec violation (mu=%.2f, wc=%.2f)', ...
                         ctrl.mu, ctrl.wc);

    else

        %% Controller matrices for nonlinear simulation

        ISCS_Ad = ctrl.Ad;
        ISCS_Bd = ctrl.Bd;
        ISCS_Cd = ctrl.Cd;
        ISCS_Dd = ctrl.Dd;

        Ad = ISCS_Ad;
        Bd = ISCS_Bd;
        Cd = ISCS_Cd;
        Dd = ISCS_Dd;

        ISCS_Tu = diag([nom.u_alpha, nom.du_ign]);
        ISCS_Ty = nom.omega_e;

        % Explicitly provide variables to Simulink
        assignin('base', 'ISCS_Ad', ISCS_Ad);
        assignin('base', 'ISCS_Bd', ISCS_Bd);
        assignin('base', 'ISCS_Cd', ISCS_Cd);
        assignin('base', 'ISCS_Dd', ISCS_Dd);

        assignin('base', 'Ad', Ad);
        assignin('base', 'Bd', Bd);
        assignin('base', 'Cd', Cd);
        assignin('base', 'Dd', Dd);

        assignin('base', 'ISCS_Tu', ISCS_Tu);
        assignin('base', 'ISCS_Ty', ISCS_Ty);

        %% Nonlinear controller simulation

        out = sim('ControllerTestModel', tEnd, options.sim_options);

        tStop = out.omega_e.Time(end);

        if tStop < tEnd - 1e-6

            J = 2e3 + 3e3 * (1-tStop/tEnd);
            status = sprintf('stall at t = %.1f s', tStop);

        else

            J = AnalyzeNonlinearController(out, nom, tuning, false);

            omega_min = min(out.omega_e.Data);

            if omega_min < 50
                J = J + 500 + 20*(50-omega_min);
                status = sprintf('stall (min omega=%.0f)', omega_min);
            else
                status = 'ok';
            end

        end

    end

catch

    J = 1e4;
    status = 'linearization/synthesis/simulation failed';

end

%% Evaluation logging

[n, Jbest] = evalLog_OP('add', J);

fprintf([' Eval %3d: J = %9.2f | best = %9.2f | ' ...
         'u_alpha = %.3f | du_ign = %.3f | %s\n'], ...
         n, J, Jbest, op.u_alpha, op.du_ign, status);

end


%% ============================================================
function [n, Jbest] = evalLog_OP(cmd, J)

persistent count best

if isempty(count) || strcmp(cmd, 'reset')
    count = 0;
    best = inf;
end

if strcmp(cmd, 'add')
    count = count + 1;
    best = min(best, J);
end

n = count;
Jbest = best;

end