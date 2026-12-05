function [op, tuning, nom, lin, ctrl, Jopt] = ...
    OptimizeJoint(tuning, params, options, tEnd, optSetJoint)
% Joint optimization of:
%   u_alpha, abs(du_ign), KI, r1, r2, q
%
% The objective is the original nonlinear competition cost.
% Ts remains fixed.
%
% optSetJoint fields:
%   x0, lb, ub, globalSearch, maxEvalsGlobal, maxIterLocal
%
% All optimization variables are represented in log space.

fprintf('\n========== JOINT OPTIMIZATION ==========\n');

%% Check input

requiredFields = {'x0','lb','ub','globalSearch', ...
                  'maxEvalsGlobal','maxIterLocal'};

for k = 1:numel(requiredFields)
    if ~isfield(optSetJoint, requiredFields{k})
        error('optSetJoint.%s is missing.', requiredFields{k});
    end
end

% Parameter order:
% [u_alpha, abs(du_ign), KI, r1, r2, q]

lbPhysical = optSetJoint.lb(:);
ubPhysical = optSetJoint.ub(:);
x0Physical = optSetJoint.x0(:);

if numel(lbPhysical) ~= 6 || numel(ubPhysical) ~= 6 || numel(x0Physical) ~= 6
    error('x0, lb and ub must each contain exactly six values.');
end

if any(lbPhysical <= 0) || any(ubPhysical <= lbPhysical)
    error('All lower bounds must be positive and smaller than upper bounds.');
end

if any(x0Physical <= 0)
    error('All initial values must be positive. Use abs(du_ign) for the second value.');
end

%% Logarithmic optimization variables

lb = log(lbPhysical)';
ub = log(ubPhysical)';
z0 = log(x0Physical)';

% Clip initial point into bounds
z0 = min(max(z0, lb), ub);

fprintf('\nOptimization variables:\n');
fprintf('  u_alpha       : %.4f ... %.4f\n', lbPhysical(1), ubPhysical(1));
fprintf('  abs(du_ign)   : %.4f ... %.4f\n', lbPhysical(2), ubPhysical(2));
fprintf('  KI            : %.4f ... %.4f\n', lbPhysical(3), ubPhysical(3));
fprintf('  r1            : %.4f ... %.4f\n', lbPhysical(4), ubPhysical(4));
fprintf('  r2            : %.4f ... %.4f\n', lbPhysical(5), ubPhysical(5));
fprintf('  q             : %.4f ... %.4f\n', lbPhysical(6), ubPhysical(6));

%% Cost function

costFun = @(z) Costfunction_Joint( ...
    z, tuning, params, options, tEnd, lb, ub);

warnState = warning('off','all');
cleanupWarning = onCleanup(@() warning(warnState)); %#ok<NASGU>

%% Phase 1: Global search

if optSetJoint.globalSearch

    fprintf('\n--- Phase 1: Global search ---\n');

    rng(0);
    evalLog_Joint('reset');

    hasGADS = ~isempty(ver('globaloptim')) && ...
              license('test','GADS_Toolbox');

    if hasGADS

        fprintf('Using surrogateopt (%d evaluations)\n', ...
            optSetJoint.maxEvalsGlobal);

        optsGlobal = optimoptions('surrogateopt', ...
            'MaxFunctionEvaluations', optSetJoint.maxEvalsGlobal, ...
            'InitialPoints', z0, ...
            'Display', 'off', ...
            'PlotFcn', []);

        [zStart, Jglobal] = surrogateopt( ...
            costFun, lb, ub, optsGlobal);

    else

        fprintf('Using Latin hypercube (%d evaluations)\n', ...
            optSetJoint.maxEvalsGlobal);

        N = optSetJoint.maxEvalsGlobal;
        d = 6;

        U = zeros(N,d);

        for j = 1:d
            U(:,j) = (randperm(N)' - rand(N,1))/N;
        end

        Z = lb + U.*(ub-lb);
        Z(1,:) = z0;

        Jsweep = zeros(N,1);

        for k = 1:N
            Jsweep(k) = costFun(Z(k,:)');
        end

        [Jglobal,iBest] = min(Jsweep);
        zStart = Z(iBest,:)';

    end

else

    fprintf('\n--- Global search skipped ---\n');
    zStart = z0;

    Jglobal = NaN;

end

%% Phase 2: Local refinement

fprintf('\n--- Phase 2: Local refinement ---\n');

% Bestes Ergebnis aus der Global Search sichern
zGlobalBest = zStart(:);
JGlobalBest = costFun(zGlobalBest);

evalLog_Joint('reset');

optsLocal = optimset( ...
    'Display','off', ...
    'MaxIter',optSetJoint.maxIterLocal);

% Lokale Optimierung starten
[zLocal,Jlocal] = fminsearch(costFun,zGlobalBest,optsLocal);

% Grenzen einhalten
zLocal = min(max(zLocal(:),lb(:)),ub(:));

% Lokales Ergebnis erneut bewerten
Jlocal = costFun(zLocal);

% Besseres Ergebnis auswählen
if Jlocal < JGlobalBest

    zBest = zLocal;
    Jbest = Jlocal;

    fprintf('Local refinement improved the result.\n');

else

    zBest = zGlobalBest;
    Jbest = JGlobalBest;

    fprintf('Global search result retained.\n');

end

fprintf('Best cost after optimization: %.8f\n',Jbest);

%% Convert optimal variables into physical parameters

xOpt = exp(zBest);

op.u_alpha = xOpt(1);
op.du_ign = -xOpt(2);

tuning.KI = xOpt(3);
tuning.r1 = xOpt(4);
tuning.r2 = xOpt(5);
tuning.q  = xOpt(6);

% Ts is deliberately not optimized.

%% Final evaluation
% Recalculate the final controller and linearization at the optimal point.
% This also leaves the corresponding variables in the base workspace.

[Jopt,nom,lin,ctrl] = EvaluateJoint( ...
    zBest,tuning,params,options,tEnd);

if isempty(nom) || isempty(lin) || ~isfield(ctrl,'Ad')
    error(['Final joint candidate could not be evaluated. ', ...
           'Check the Simulink model and controller synthesis.']);
end

lin.nom = nom;

% Explicitly commit the optimal operating point to the base workspace.
assignin('base','u_alpha',op.u_alpha);
assignin('base','du_ign_nom',op.du_ign);
assignin('base','nom',nom);

%% Results

fprintf('\n========== JOINT OPTIMIZATION RESULTS ==========\n');

fprintf('Operating point:\n');
fprintf('  u_alpha = %.6f\n',op.u_alpha);
fprintf('  du_ign  = %.6f deg CA\n',op.du_ign);

fprintf('\nLQGI parameters:\n');
fprintf('  KI = %.6g\n',tuning.KI);
fprintf('  r1 = %.6g\n',tuning.r1);
fprintf('  r2 = %.6g\n',tuning.r2);
fprintf('  q  = %.6g\n',tuning.q);
fprintf('  Ts = %.6g (fixed)\n',tuning.Ts);

fprintf('\nCost function:\n');
fprintf('  J = %.8f\n',Jopt);

if optSetJoint.globalSearch
    fprintf('\nJ after global search: %.8f\n',Jglobal);
end

fprintf('J after local refinement: %.8f\n',Jlocal);

end


%% ============================================================
function J = Costfunction_Joint(z,tuning,params,options,tEnd,lb,ub)

z = z(:);
lb = lb(:);
ub = ub(:);

% Bound penalty: do not evaluate invalid candidates
% Reject invalid optimization candidates
if any(~isfinite(z))
    J = 1e8;
    evalLog_Joint('add',J);
    return;
end

% Enforce optimization bounds before simulation
z = min(max(z,lb),ub);

[J,~,~,~] = EvaluateJoint( ...
    z,tuning,params,options,tEnd);

end


%% ============================================================
function [J,nom,lin,ctrl] = EvaluateJoint( ...
    z,tuning,params,options,tEnd)

% Initialize outputs in case evaluation fails
J = 1e4;
nom = [];
lin = [];
ctrl = struct('stable',false);
status = 'evaluation failed';

% Convert candidate to physical values
x = exp(z(:));

op.u_alpha = x(1);
op.du_ign = -x(2);

candidateTuning = tuning;
candidateTuning.KI = x(3);
candidateTuning.r1 = x(4);
candidateTuning.r2 = x(5);
candidateTuning.q  = x(6);

try

    %% 1. Linearize at candidate operating point

    [nom,lin] = Linearization_OP( ...
        params,options,op.u_alpha,op.du_ign);

    lin.nom = nom;

    %% 2. Synthesize LQGI controller with candidate parameters

    ctrl = ControllerSynthesis(lin,candidateTuning,false);

    if ~isfield(ctrl,'stable') || ~ctrl.stable

        J = 1e4;
        status = 'unstable';

    elseif ctrl.mu < 0.5 || ctrl.wc > 4

        J = 1e3 ...
            + 1e3*max(0,0.5-ctrl.mu) ...
            + 1e2*max(0,ctrl.wc-4);

        status = sprintf('spec violation (mu=%.3f, wc=%.3f)', ...
            ctrl.mu,ctrl.wc);

    else

        %% 3. Provide controller matrices to Simulink

        ISCS_Ad = ctrl.Ad;
        ISCS_Bd = ctrl.Bd;
        ISCS_Cd = ctrl.Cd;
        ISCS_Dd = ctrl.Dd;

        Ad = ISCS_Ad;
        Bd = ISCS_Bd;
        Cd = ISCS_Cd;
        Dd = ISCS_Dd;

        ISCS_Tu = diag([nom.u_alpha,nom.du_ign]);
        ISCS_Ty = nom.omega_e;

        assignin('base','ISCS_Ad',ISCS_Ad);
        assignin('base','ISCS_Bd',ISCS_Bd);
        assignin('base','ISCS_Cd',ISCS_Cd);
        assignin('base','ISCS_Dd',ISCS_Dd);

        assignin('base','Ad',Ad);
        assignin('base','Bd',Bd);
        assignin('base','Cd',Cd);
        assignin('base','Dd',Dd);

        assignin('base','ISCS_Tu',ISCS_Tu);
        assignin('base','ISCS_Ty',ISCS_Ty);

        assignin('base','u_alpha',op.u_alpha);
        assignin('base','du_ign_nom',op.du_ign);
        assignin('base','nom',nom);

        %% 4. Nonlinear closed-loop simulation

        % Nichtlineare Simulation
        out = sim('ControllerTestModel',tEnd,options.sim_options);
        tStop = out.omega_e.Time(end);

        if tStop < tEnd-1e-6

            J = 2e3 + 3e3*(1-tStop/tEnd);
            status = sprintf('simulation stopped at %.2f s',tStop);

        else

            %% 5. Original competition cost function

            J = AnalyzeNonlinearController( ...
                out,nom,candidateTuning,false,[],options);

            omega_min = min(out.omega_e.Data);

            if omega_min < 50
                J = J + 500 + 20*(50-omega_min);
                status = sprintf('speed dip (min %.2f)',omega_min);
            else
                status = 'ok';
            end

        end

    end

catch ME

    % Ungültige Parameterkombination: hohe Strafkosten
    J = 1e8;

    % Prüfen, ob der Fehler durch eine ungültige sqrt-Berechnung entsteht
    if contains(ME.message, 'Domain error')

        status = 'INVALID: sqrt domain error / pressure ratio';

        fprintf(2, '\n========================================\n');
        fprintf(2, 'UNGÜLTIGER BETRIEBSPUNKT!\n');
        fprintf(2, 'Ursache: Ungueltiges Argument unter sqrt.\n');
        fprintf(2, 'Vermutlich p_m/p_a > 1 im Else-Zweig.\n');
        fprintf(2, 'Strafkosten J = %.1e\n', J);
        fprintf(2, '========================================\n');

    else

        status = ['ERROR: ' ME.message];

        fprintf(2, '\nFehler bei der Auswertung:\n%s\n', ME.message);

    end

    % Fehlerhafte Ergebnisse nicht als gültig zurückgeben
    nom = [];
    lin = [];
    ctrl = struct('stable', false);

end

%% Log evaluation

[n,Jbest] = evalLog_Joint('add',J);

fprintf(['Eval %3d | J = %10.4f | best = %10.4f | ' ...
    'u_alpha = %.3f | du_ign = %.3f | KI = %.4g | ' ...
    'r1 = %.4g | r2 = %.4g | q = %.4g | %s\n'], ...
    n,J,Jbest,op.u_alpha,op.du_ign, ...
    candidateTuning.KI,candidateTuning.r1, ...
    candidateTuning.r2,candidateTuning.q,status);

end


%% ============================================================
function [n,Jbest] = evalLog_Joint(cmd,J)

persistent count best

if isempty(count) || strcmp(cmd,'reset')
    count = 0;
    best = inf;
end

if strcmp(cmd,'add')
    count = count+1;
    best = min(best,J);
end

n = count;
Jbest = best;

end