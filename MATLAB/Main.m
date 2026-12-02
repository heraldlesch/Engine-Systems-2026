clear; clc; close all;

%% USER INPUT SECTION

% param identification and validation
runIdentification = false; % false -> loads already identified parameters | true -> identifies params again and overwrites old param matfile (takes a while ~15min(?))
valIdentification = false;
disp_params = false;

% linearization validation
valLinearization = false;

% CONTROLLER TUNING
% (start values for the optimization, or controller 3 of the variants if runOptimization = false)
controllername = 'controller3.mat';
tuning.KI = 1.684;
tuning.r1 = 0.04478;
tuning.r2 = 0.001794;
tuning.q  = 0.03573;    % q -> 0: fast observer, trust measurement; q -> inf: slow observer, trust model
tuning.Ts = 0.001;  % (NOT a tuning parameter, but must also be passed) sampling rate - MUST be 0.001


% TUNING OPTIMIZATION (searches the parameters in optSet.names minimizing J)
runOptimization = false;


% uncomment to use the last optimized tuning instead of the values above
% load('controller1_opt.mat', 'tuning');


% % sim time (also used in subsequent sims in optimization)
% tEnd = 60;
% 
% % --- MEDIUM obstacle course (used for optimization) ---
% % full reference range, load only switched at speeds >= 110 rad/s
% % reference speed [s, rad/s]
% ref.omega = [ 0.00*tEnd   130];    % back to nominal
% 
% % load on/off [s, 0/1]
% ref.load  = [  0.50*tEnd   1];


% sim time (also used in subsequent sims in optimization)
tEnd = 100;

% --- MEDIUM obstacle course (used for optimization) ---
% full reference range, load only switched at speeds >= 110 rad/s
% reference speed [s, rad/s]
ref.omega = [ 0.00*tEnd   130;     % start at nominal
              0.15*tEnd   200;     % big step up (max speed)
              0.30*tEnd   160;     % step down WITH load on
              0.45*tEnd   110;     % step down
              0.60*tEnd    80;     % low speed, NO load
              0.75*tEnd   120;     % step up, load comes on during transient
              0.88*tEnd   130];    % back to nominal

% load on/off [s, 0/1]
ref.load  = [ 0.00*tEnd   0;
              0.06*tEnd   1;       % load on  @ 130
              0.11*tEnd   0;       % load off @ 130
              0.22*tEnd   1;       % load on  @ 200
              0.34*tEnd   0;       % load off @ 160 (after step down under load)
              0.50*tEnd   1;       % load on  @ 110 (lowest load speed)
              0.56*tEnd   0;       % load off @ 110
              0.78*tEnd   1;       % load on during step transient to 120
              0.84*tEnd   0;       % load off @ 120
              0.93*tEnd   1];      % load on  @ 130

% % --- HARD obstacle course (worst case check, model stalls for most controllers) ---
% ref.omega = [ 0.00*tEnd   130;     % start at nominal
%               0.18*tEnd   200;     % big step up (max speed)
%               0.32*tEnd   150;     % step down WITH load on
%               0.46*tEnd    90;     % step down
%               0.58*tEnd    70;     % step down to min speed WITH load on
%               0.80*tEnd   110;     % step up WITH load on
%               0.90*tEnd   130];    % back to nominal
% ref.load  = [ 0.000*tEnd   0;
%               0.060*tEnd   1;      % load on  @ 130 (reference case)
%               0.120*tEnd   0;      % load off @ 130
%               0.260*tEnd   1;      % load on  @ 200 (smallest load torque)
%               0.400*tEnd   0;      % load off @ 150
%               0.520*tEnd   1;      % load on  @ 90
%               0.660*tEnd   0;      % load off @ 70  (overshoot test)
%               0.720*tEnd   1;      % load on  @ 70  (WORST CASE)
%               0.815*tEnd   0;      % load off during step transient to 110
%               0.940*tEnd   1];     % load on  @ 130

% % --- EASY obstacle course (first tests) ---
% ref.omega = [ 0*tEnd 130; 0.25*tEnd  85; 0.5*tEnd 160; 0.75*tEnd 130];
% ref.load  = [ 0*tEnd   0; 0.10*tEnd   1; 0.37*tEnd  0; 0.75*tEnd   1];

options.ref = ref;   % passed into the optimization automatically via options



% Optimization settings
optSet.globalSearch   = true;                       % true: global search + fminsearch | false: fminsearch only, from tuning above
optSet.names          = {'KI', 'r1', 'r2', 'q'};
optSet.lb             = [0.3   0.05  0.005  0.02];  % lower bounds (global search only); KI >= 0.3 avoids "throttle off" solutions
optSet.ub             = [5     100   10     1   ];  % upper bounds (global search only)
optSet.maxEvalsGlobal = 120;                        % global search evaluations (~7 s each)
optSet.maxIterLocal   = 20;                         % fminsearch iterations

% CONTROLLER VARIANTS for the test bench
% controller1 = least aggressive ... controller3 = tuning (optimized) ... controller5 = most aggressive
makeVariants = true;
alpha = [0.25 0.5 0.75 1 1.3];   % r1, r2 divided by alpha: >1 more aggressive, <1 less aggressive

%% Setup Paths

% Folder containing this script (Main.m)
matlabFolder = fileparts(mfilename('fullpath'));

% Project root folder
projectFolder = fileparts(matlabFolder);

% Add remaining folders in project folder to path
addpath(matlabFolder);
addpath(fullfile(projectFolder, 'Simulink'));
addpath(fullfile(projectFolder, 'Plots'));
addpath(fullfile(projectFolder, 'Data'));


%% Load Data & Parameters (or identify parameters again if specfied in input)
fprintf('\n============== LOAD DATA ==============\n')

% Load Parameters
Parameters
fprintf('\nParameters Script loaded\n')

% Simulation Options
options.sim_options = simopt;
options.enablePlot = false;
options.fig_num = 1;

if runIdentification

    % Load Measurement Data
    quasi = load('quasistatic_0001.mat');
    id = load('dynamic_0002.mat');

    % Parameter identification
    params = linparid(params, quasi.meas);
    params = nonlinparid_Intake_Manifold(params, id, options);
    params = nonlinparid_Engine_Torque_and_Inertia(params, id, options);

    % Save Identified parameters (overwrites old file)
    save(fullfile(matlabFolder, 'identified_params.mat'), 'params');

    fprintf('\nAll parameters identified and saved:\n');

else

    % Load previously identified parameters
    load('identified_params.mat');
    fprintf('\nPreviously identified parameters loaded\n\n');

end

% Display parameters
if disp_params
    disp(params);
end

%% Validation of the identified parameters

if valIdentification
    fprintf('\n============== Validating parameters... ==============\n')
    % with one of these -> 'dynamic_0003.mat' 'studentId_0004.mat' 'studentId_0005.mat'
    PlotModelValidation('ParId_Engine_Torque_and_Inertia', 'dynamic_0003.mat', projectFolder, params, options);
end

%% Normalization & Linearization

[nom, lin] = Linearization(params, options);
lin.nom = nom;

%% Validation of the linearized model

if valLinearization
    % Compare linearized sim output with measurments
    PlotModelValidation('LinearizedModel', 'dynamic_0003.mat', ...
        projectFolder, params, options, lin)

    % Check linearized system behavior
    LinearizedModelCheck
end

%% Controller Synthesis

% tuning parameters are defined in input section

% Build controller
ctrl = ControllerSynthesis(lin, tuning);

% Controller matrices
ISCS_Ad = ctrl.Ad;
ISCS_Bd = ctrl.Bd;
ISCS_Cd = ctrl.Cd;
ISCS_Dd = ctrl.Dd;
Ad = ISCS_Ad;  Bd = ISCS_Bd;  Cd = ISCS_Cd;  Dd = ISCS_Dd;   % both names, in case a block still uses Ad..Dd

% Normalization matrices
ISCS_Tu = diag([nom.u_alpha, nom.du_ign]);
ISCS_Ty = nom.omega_e;

% Save matrices
save(controllername, 'ISCS_Ty', 'ISCS_Tu', 'ISCS_Ad', 'ISCS_Bd', 'ISCS_Cd', 'ISCS_Dd');

%% Test controller on nonlinear engine & time-domain plots and competition cost
fprintf('\n============== CONTROLLER BEFORE OPTIMIZATION: ==============\n');

% Run nonlinear closed-loop Simulink model (may fail if start tuning stalls)
try
    out = sim('ControllerTestModel', tEnd, options.sim_options);

    % Bode and Nyquist Plots
    PlotFrequencyAnalysis(ctrl.Lopen_c, ctrl.Controller_c, ctrl.mu);

    % plots and cost function evaluation
    doPlots = true;
    J_without_opt = AnalyzeNonlinearController(out, nom, tuning, doPlots, options.ref);

    if min(out.omega_e.Data) < 50
        fprintf('Start tuning STALLS (min omega = %.1f rad/s)\n', min(out.omega_e.Data));
    end
catch err
    fprintf('Simulation with start tuning failed: %s\n', err.message);
    for c = 1:numel(err.cause), fprintf('  -> %s\n', err.cause{c}.message); end
    J_without_opt = NaN;
end

%% Tuning optimization wrt competition cost J

if runOptimization
    fprintf('\n============== TUNING OPTIMIZATION ==============\n');

    % global search + fminsearch over optSet.names (see OptimizeControllerTuning.m)
    tuning = OptimizeControllerTuning(tuning, lin, nom, params, options, tEnd, optSet);

    % Rebuild controller with the optimal tuning
    ctrl = ControllerSynthesis(lin, tuning);
    ISCS_Ad = ctrl.Ad;
    ISCS_Bd = ctrl.Bd;
    ISCS_Cd = ctrl.Cd;
    ISCS_Dd = ctrl.Dd;
    Ad = ISCS_Ad;  Bd = ISCS_Bd;  Cd = ISCS_Cd;  Dd = ISCS_Dd;

    % Save under a separate name (optimized), incl. tuning
    [~, baseName] = fileparts(controllername);
    save([baseName '_opt.mat'], 'ISCS_Ty', 'ISCS_Tu', 'ISCS_Ad', 'ISCS_Bd', 'ISCS_Cd', 'ISCS_Dd', 'tuning');

    % Simulate and plot the optimal controller
    try
        out = sim('ControllerTestModel', tEnd, options.sim_options);
        PlotFrequencyAnalysis(ctrl.Lopen_c, ctrl.Controller_c, ctrl.mu);
        doPlots = true;
        J = AnalyzeNonlinearController(out, nom, tuning, doPlots, options.ref);
    catch err
        fprintf('Simulation with optimal tuning failed: %s\n', err.message);
        for c = 1:numel(err.cause), fprintf('  -> %s\n', err.cause{c}.message); end
        J = NaN;
    end

    fprintf('\nJ before: %.4f  ->  J after: %.4f\n', J_without_opt, J);
end

%% Controller family for test bench (aggressiveness variants)
% Variant k: r1/alpha(k), r2/alpha(k) -> alpha > 1: actuation cheaper -> more aggressive
% controller1 = least aggressive ... controller3 = tuning (optimized) ... controller5 = most aggressive
% NOTE: overwrites controller1.mat from above; the optimized result stays in controller1_opt.mat

if makeVariants
    fprintf('\n============== CONTROLLER VARIANTS ==============\n');
    fprintf(' #  alpha |   r1      r2    |     J    | min omega | wc [rad/s] | PM [deg] |  mu   | obs/fb | status\n');

    nVar = numel(alpha);
    res  = struct('out', cell(1, nVar), 'J', NaN, 'tuning', []);

    for k = 1:nVar
        % Variant tuning
        tk = tuning;
        tk.r1 = tuning.r1 / alpha(k);
        tk.r2 = tuning.r2 / alpha(k);
        res(k).tuning = tk;

        % Synthesis + save (only the matrices required for the test bench)
        ctrl_k  = ControllerSynthesis(lin, tk, false);
        ISCS_Ad = ctrl_k.Ad;  ISCS_Bd = ctrl_k.Bd;  ISCS_Cd = ctrl_k.Cd;  ISCS_Dd = ctrl_k.Dd;
        Ad = ISCS_Ad;  Bd = ISCS_Bd;  Cd = ISCS_Cd;  Dd = ISCS_Dd;
        save(sprintf('controller%d.mat', k), 'ISCS_Ty', 'ISCS_Tu', 'ISCS_Ad', 'ISCS_Bd', 'ISCS_Cd', 'ISCS_Dd');

        % Simulate on the obstacle course
        ws = warning('off', 'all');
        try
            out_k = sim('ControllerTestModel', tEnd, options.sim_options);
            res(k).out = out_k;
            res(k).J   = AnalyzeNonlinearController(out_k, nom, tk, false);
            omin    = min(out_k.omega_e.Data);
            stalled = out_k.omega_e.Time(end) < tEnd - 1e-6 || omin < 50;
        catch
            omin = NaN;  stalled = true;
        end
        warning(ws);

        % Status
        if ~ctrl_k.stable,                         status = 'UNSTABLE';
        elseif stalled,                            status = 'STALL';
        elseif ctrl_k.mu < 0.5 || ctrl_k.wc > 4,   status = 'spec violated (mu/wc)';
        else,                                      status = 'ok';
        end

        fprintf(' %d  %5.2f | %6.3g  %6.3g | %8.2f | %9.1f | %10.3f | %8.1f | %5.3f | %6.2f | %s\n', ...
                k, alpha(k), tk.r1, tk.r2, res(k).J, omin, ctrl_k.wc, ctrl_k.Pm, ctrl_k.mu, ...
                ctrl_k.ratio, status);
    end

    % Save the tunings of all variants (for the report / bench notes)
    variantTunings = [res.tuning];
    save('controller_variants_tuning.mat', 'alpha', 'variantTunings');

    %% Plot all variants on the obstacle course
    figure('Name', 'Controller variants on obstacle course');
    cols = lines(nVar);
    tRef = [options.ref.omega(:,1); tEnd];
    wRef = [options.ref.omega(:,2); options.ref.omega(end,2)];

    ax(1) = subplot(3,1,1); hold on; grid on;
    stairs(tRef, wRef, '--k', 'LineWidth', 1.3, 'DisplayName', '\omega_{e,ref}');
    yline(50, ':r', 'LineWidth', 1.2, 'DisplayName', 'Stall limit');
    ylabel('\omega_e [rad/s]');

    ax(2) = subplot(3,1,2); hold on; grid on;  ylabel('u_\alpha [%]');
    ax(3) = subplot(3,1,3); hold on; grid on;  ylabel('\Delta u_\zeta [^\circ CA]');  xlabel('Time t [s]');

    for k = 1:nVar
        if isempty(res(k).out), continue; end   % skip failed simulations
        o   = res(k).out;
        lbl = sprintf('C%d (\\alpha=%g, J=%.0f)', k, alpha(k), res(k).J);
        plot(ax(1), o.omega_e.Time,     o.omega_e.Data,     'Color', cols(k,:), 'LineWidth', 1.2, 'DisplayName', lbl);
        plot(ax(2), o.u_alpha_cmd.Time, o.u_alpha_cmd.Data, 'Color', cols(k,:), 'LineWidth', 1.2);
        plot(ax(3), o.du_ign_cmd.Time,  o.du_ign_cmd.Data,  'Color', cols(k,:), 'LineWidth', 1.2);
    end

    % Load switching times in all subplots
    iSw = find(diff(options.ref.load(:,2)) ~= 0) + 1;
    for a = ax
        for i = iSw.'
            xline(a, options.ref.load(i,1), '--', 'Color', [0 0.6 0], 'HandleVisibility', 'off');
        end
    end

    legend(ax(1), 'Location', 'eastoutside');
    linkaxes(ax, 'x');  xlim([0 tEnd]);
    title(ax(1), sprintf('Controller variants (KI=%.3g, q=%.3g, base r1=%.3g, r2=%.3g)', ...
          tuning.KI, tuning.q, tuning.r1, tuning.r2));
end
