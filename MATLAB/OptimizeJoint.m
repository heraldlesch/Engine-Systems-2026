function [op, tuning, nom, lin, ctrl, Jopt] = ...
    OptimizeJoint(tuning, params, options, tEnd, optSetJoint)
% Joint optimization of:
%   u_alpha, abs(du_ign), KI, r1, r2, q
%
% The objective is the nonlinear competition cost plus spec penalties.
% Ts remains fixed.
%
% optSetJoint fields:
%   x0, lb, ub, globalSearch, maxEvalsGlobal, maxIterLocal
%
% options.spec fields (set in Main, see sepLevel):
%   basic checks (always active):
%     mu_min, wc_max, PM_min, wc_ign_max, omega_nom_range
%   separation of scales (strength set by sepLevel):
%     wc_th_max, wc_ign_min   -> hard limits (1e3 penalty, no simulation)
%     ratio_soft, w_sep       -> soft term added to the simulated cost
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

requiredSpec = {'mu_min','wc_max','PM_min','wc_ign_max','omega_nom_range', ...
                'wc_th_max','wc_ign_min','ratio_soft','w_sep'};

if ~isfield(options, 'spec')
    error('options.spec is missing (define it in the Main input section).');
end
for k = 1:numel(requiredSpec)
    if ~isfield(options.spec, requiredSpec{k})
        error('options.spec.%s is missing.', requiredSpec{k});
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
if any(z0 < lb) || any(z0 > ub)
    warning('Initial point lies outside the bounds and is clipped.');
end
z0 = min(max(z0, lb), ub);

s = options.spec;
fprintf('\nOptimization variables:\n');
fprintf('  u_alpha       : %.4f ... %.4f\n', lbPhysical(1), ubPhysical(1));
fprintf('  abs(du_ign)   : %.4f ... %.4f\n', lbPhysical(2), ubPhysical(2));
fprintf('  KI            : %.4g ... %.4g\n', lbPhysical(3), ubPhysical(3));
fprintf('  r1            : %.4g ... %.4g\n', lbPhysical(4), ubPhysical(4));
fprintf('  r2            : %.4g ... %.4g\n', lbPhysical(5), ubPhysical(5));
fprintf('  q             : %.4g ... %.4g\n', lbPhysical(6), ubPhysical(6));
fprintf('\nSpecs:\n');
fprintf('  basic     : mu >= %.2f, wc <= %.1f rad/s, PM >= %.0f deg, wc_ign <= %.0f rad/s, omega_nom in [%.0f, %.0f] rad/s\n', ...
        s.mu_min, s.wc_max, s.PM_min, s.wc_ign_max, s.omega_nom_range(1), s.omega_nom_range(2));
fprintf('  separation: wc_th <= %g rad/s, wc_ign >= %g rad/s, soft ratio %g (w_sep = %g)\n', ...
        s.wc_th_max, s.wc_ign_min, s.ratio_soft, s.w_sep);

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

% Keep best result of the global search
zGlobalBest = zStart(:);
JGlobalBest = costFun(zGlobalBest);

evalLog_Joint('reset');

% MaxIter is only an upper limit; fminsearch stops earlier once
% J changes by < TolFun and the parameters (log space) by < TolX
optsLocal = optimset( ...
    'Display','off', ...
    'MaxIter',optSetJoint.maxIterLocal, ...
    'TolFun', 0.1, ...
    'TolX',   0.01);

% Start local optimization
zLocal = zGlobalBest;
for rep = 1:optSetJoint.nRestarts            % e.g. 3
    [zLocal,~] = fminsearch(costFun, zLocal, optsLocal);
    zLocal = min(max(zLocal(:),lb(:)),ub(:));
end

% Respect bounds
zLocal = min(max(zLocal(:),lb(:)),ub(:));

% Re-evaluate local result (clipped)
Jlocal = costFun(zLocal);

% Keep the better result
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

[Jopt,nom,lin,ctrl,JoptRaw] = EvaluateJoint( ...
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
fprintf('  u_alpha   = %.6f\n',op.u_alpha);
fprintf('  du_ign    = %.6f deg CA\n',op.du_ign);
fprintf('  omega_nom = %.4f rad/s\n',nom.omega_e);

fprintf('\nLQGI parameters:\n');
fprintf('  KI = %.6g\n',tuning.KI);
fprintf('  r1 = %.6g\n',tuning.r1);
fprintf('  r2 = %.6g\n',tuning.r2);
fprintf('  q  = %.6g\n',tuning.q);
fprintf('  Ts = %.6g (fixed)\n',tuning.Ts);

fprintf('\nFrequency domain:\n');
fprintf('  throttle channel wc_th  = %.2f rad/s\n', ctrl.wc_th);
fprintf('  ignition channel wc_ign = %.1f rad/s\n', ctrl.wc_ign);
fprintf('  ratio wc_ign / wc_th    = %.1f\n', ctrl.wc_ign / ctrl.wc_th);
fprintf('  total loop: wc = %.3f rad/s, PM = %.1f deg, mu = %.3f\n', ctrl.wc, ctrl.Pm, ctrl.mu);

fprintf('\nCost function (incl. soft separation term):\n');
fprintf('  J = %.8f\n',Jopt);
fprintf('  J_raw (competition cost only) = %.8f\n',JoptRaw);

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

% Reject invalid optimization candidates
if any(~isfinite(z))
    J = 1e4;
    evalLog_Joint('add',J);
    return;
end

% Enforce optimization bounds before simulation
z = min(max(z,lb),ub);

[J,~,~,~] = EvaluateJoint( ...
    z,tuning,params,options,tEnd);

end


%% ============================================================
function [J,nom,lin,ctrl,Jraw] = EvaluateJoint( ...
    z,tuning,params,options,tEnd)
% Cost of one candidate (log space). Specs are enforced via penalties:
%   unstable / synthesis, linearization or sim failed          -> 1e4
%   sim stopped early (Stop Simulation)                         -> 2e3 ... 5e3, the later the stall, the smaller
%   spec violated (basic checks or hard separation limits)      -> 1e3*(1+violation) (no simulation needed)
%   speed dips below 50 rad/s                                   -> J + 500 + depth of the dip
%   soft separation term (if wc_ign/wc_th < ratio_soft)         -> J + w_sep*log10(ratio_soft / (wc_ign/wc_th))

% Initialize outputs in case evaluation fails
J = 1e4;
Jraw = NaN;          % pure competition cost (only defined if the simulation ran through)
nom = [];
lin = [];
ctrl = struct('stable',false);
status = 'evaluation failed';

s = options.spec;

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

    else

        %% 3. Spec check (cheap, before simulation)

        viol = specViolation(ctrl, nom, s);

        if viol > 0

            J = 1e3 * (1 + viol);
            status = sprintf('spec violated (wc_th=%.1f, wc_ign=%.0f, wc=%.2f, mu=%.2f, w_nom=%.0f)', ...
                ctrl.wc_th, ctrl.wc_ign, ctrl.wc, ctrl.mu, nom.omega_e);

        else

            %% 4. Provide controller matrices to Simulink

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

            %% 5. Nonlinear closed-loop simulation

            out = sim('ControllerTestModel',tEnd,options.sim_options);
            tStop = out.omega_e.Time(end);

            if tStop < tEnd-1e-6

                J = 2e3 + 3e3*(1-tStop/tEnd);
                status = sprintf('simulation stopped at %.2f s',tStop);

            else

                %% 6. Competition cost + soft separation term

                J = AnalyzeNonlinearController( ...
                    out,nom,candidateTuning,false,options.ref,options);

                Jraw = J;                                  % unpenalized competition cost

                J = J + separationPenalty(ctrl, s);

                omega_min = min(out.omega_e.Data);

                if omega_min < 50
                    J = J + 500 + 20*(50-omega_min);
                    status = sprintf('speed dip (min %.2f)',omega_min);
                else
                    status = sprintf('ok (wc_th=%.1f, wc_ign=%.0f, w_nom=%.0f)', ...
                        ctrl.wc_th, ctrl.wc_ign, nom.omega_e);
                end

            end

        end

    end

catch ME

    % Invalid parameter combination: high penalty
    J = 1e4;

    % Check whether the error comes from an invalid sqrt argument
    if contains(ME.message, 'Domain error')

        status = 'INVALID: sqrt domain error / pressure ratio';

        fprintf(2, '\n========================================\n');
        fprintf(2, 'INVALID OPERATING POINT!\n');
        fprintf(2, 'Cause: invalid argument under sqrt.\n');
        fprintf(2, 'Probably p_m/p_a > 1 in the else branch.\n');
        fprintf(2, 'Penalty J = %.1e\n', J);
        fprintf(2, '========================================\n');

    else

        status = ['ERROR: ' ME.message];

        fprintf(2, '\nError during evaluation:\n%s\n', ME.message);

    end

    % Do not return invalid results as valid
    nom = [];
    lin = [];
    ctrl = struct('stable', false);

end

%% Log evaluation

[n,Jbest,JrawBest] = evalLog_Joint('add',J,Jraw);

fprintf(['Eval %3d | J = %10.4f (raw %8.3f) | best = %10.4f (raw %8.3f) | ' ...
    'u_alpha = %.3f | du_ign = %.3f | KI = %.4g | ' ...
    'r1 = %.4g | r2 = %.4g | q = %.4g | %s\n'], ...
    n,J,Jraw,Jbest,JrawBest,op.u_alpha,op.du_ign, ...
    candidateTuning.KI,candidateTuning.r1, ...
    candidateTuning.r2,candidateTuning.q,status);

end


%% ============================================================
function viol = specViolation(ctrl, nom, s)
% Sum of relative spec violations (0 = all specs met).
% Crossovers are compared in log10 (factors), margins relative to their limit.

viol = 0;

th_ok  = isfinite(ctrl.wc_th)  && ctrl.wc_th  > 0;
ign_ok = isfinite(ctrl.wc_ign) && ctrl.wc_ign > 0;

% --- separation of scales (hard limits, inactive with Inf / 0) ---
if th_ok
    viol = viol + max(0, log10(ctrl.wc_th / s.wc_th_max));      % throttle channel too fast
elseif isfinite(s.wc_th_max)
    viol = viol + 1;                                             % no throttle crossover but limit active
end

if ign_ok
    viol = viol + max(0, log10(s.wc_ign_min / ctrl.wc_ign)) ... % ignition channel too slow
                + max(0, log10(ctrl.wc_ign / s.wc_ign_max));    % ignition channel too fast (Ts = 1 ms)
elseif s.wc_ign_min > 0
    viol = viol + 1;                                             % no ignition crossover but limit active
end

% --- basic checks (always active) ---
if isfinite(ctrl.wc) && ctrl.wc > 0
    viol = viol + max(0, log10(ctrl.wc / s.wc_max));             % total loop crossover too high
end
viol = viol + max(0, (s.PM_min - ctrl.Pm) / s.PM_min) ...        % total loop phase margin too small
            + max(0, (s.mu_min - ctrl.mu) / s.mu_min);           % return difference too small

% --- operating point ---
w_lo = s.omega_nom_range(1);
w_hi = s.omega_nom_range(2);
viol = viol + max(0, (w_lo - nom.omega_e) / w_lo) ...            % nominal speed too low
            + max(0, (nom.omega_e - w_hi) / w_hi);               % nominal speed too high

% safety: never return Inf/NaN to the optimizer
if ~isfinite(viol)
    viol = 5;
end

end


%% ============================================================
function P = separationPenalty(ctrl, s)
% Soft separation term: 0 if wc_ign/wc_th >= ratio_soft,
% otherwise w_sep per factor 10 below ratio_soft.

if s.w_sep == 0
    P = 0;
    return;
end

if isfinite(ctrl.wc_th) && isfinite(ctrl.wc_ign) && ctrl.wc_th > 0 && ctrl.wc_ign > 0
    ratio = ctrl.wc_ign / ctrl.wc_th;
    P = s.w_sep * max(0, log10(s.ratio_soft / ratio));
else
    P = s.w_sep * log10(s.ratio_soft);   % separation not measurable -> maximum soft penalty
end

end


%% ============================================================
function [n,Jbest,JrawBest] = evalLog_Joint(cmd,J,Jraw)

persistent count best rawBest

if isempty(count) || strcmp(cmd,'reset')
    count = 0;
    best = inf;
    rawBest = NaN;
end

if strcmp(cmd,'add')
    if nargin < 3, Jraw = NaN; end
    count = count+1;
    if J < best
        best = J;
        rawBest = Jraw;     % raw cost of the best (penalized) candidate
    end
end

n = count;
Jbest = best;
JrawBest = rawBest;

end