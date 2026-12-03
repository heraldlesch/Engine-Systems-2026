clear; clc; close all;

%% USER INPUT SECTION

% (unnecessary for controller tuning)
runIdentification = false; 
valIdentification = false;
disp_params       = false;
valLinearization  = false;

% === LINEARIZATION POINT TUNING ===

% === CONTROLLER TUNING ===

% start values for the optimization 
controllername_opt = 'controller_opt.mat';
tuning.KI = 1.684;
tuning.r1 = 0.04478;
tuning.r2 = 0.001794;
tuning.q  = 0.03573;    % q -> 0: fast observer, trust measurement; q -> inf: slow observer, trust model
tuning.Ts = 0.001;      % (NOT a tuning parameter, but must also be passed) sampling rate - MUST be 0.001

% controller parameter optimization, if false -> takes directly start values
runOptimization = false;

% controller variants for the test bench controller1 = least aggressive ... controller3 = tuning (optimized) ... controller5 = most aggressive
makeVariants = false;
alpha = [0.25 0.5 0.75 1 1.3];   % r1, r2 divided by alpha: >1 more aggressive, <1 less aggressive

% Global Optimization settings
optSet.globalSearch   = true;                       % true: global search + fminsearch | false: fminsearch only, from tuning above
optSet.names          = {'KI', 'r1', 'r2', 'q'};    % parameters to tune
optSet.lb             = [0.3   0.05  0.005  0.02];  % lower bounds (global search only); KI >= 0.3 avoids "throttle off" solutions
optSet.ub             = [5     100   10     1   ];  % upper bounds (global search only)
optSet.maxEvalsGlobal = 120;                        % global search evaluations (~7 s each)
optSet.maxIterLocal   = 20;                         % fminsearch iterations

% Load omega_ref and load on/off input signals
Controller_Ref_Signals


%% Load Paths & Data & Parameters (or identify parameters again if specfied in input)
fprintf('\n============== LOAD DATA ==============\n')

% Load Paths
Paths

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
    % with one of these -> 'dynamic_0003.mat' 'studentId_0004.mat' 'studentId_0005.mat'
    PlotModelValidation('ParId_Engine_Torque_and_Inertia', 'dynamic_0003.mat', projectFolder, params, options);
end

%% Normalization & Linearization

[nom, lin] = Linearization(params, options);
lin.nom = nom;

%% Validation of the linearized model

if valLinearization
    % Compare linearized sim output with measurments
    PlotModelValidation('LinearizedModel', 'dynamic_0003.mat', projectFolder, params, options, lin)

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

% Normalization matrices
ISCS_Tu = diag([nom.u_alpha, nom.du_ign]);
ISCS_Ty = nom.omega_e;

% Save matrices
save(controllername_opt, 'ISCS_Ty', 'ISCS_Tu', 'ISCS_Ad', 'ISCS_Bd', 'ISCS_Cd', 'ISCS_Dd');

%% Test controller on nonlinear engine & time-domain plots and competition cost
fprintf('\n============== CONTROLLER BEFORE OPTIMIZATION: ==============\n');

J_without_opt = sim_plot_cost_controller(tEnd, options, ctrl, nom, tuning, params);

%% Tuning optimization wrt competition cost J

if runOptimization

    % global search + fminsearch over optSet.names (see OptimizeControllerTuning.m)
    tuning = OptimizeControllerTuning(tuning, lin, nom, params, options, tEnd, optSet);

    % Rebuild controller with the optimal tuning
    ctrl = ControllerSynthesis(lin, tuning);
    ISCS_Ad = ctrl.Ad;
    ISCS_Bd = ctrl.Bd;
    ISCS_Cd = ctrl.Cd;
    ISCS_Dd = ctrl.Dd;

    % Save under a separate name (optimized), incl. tuning
    [~, baseName] = fileparts(controllername_opt);
    save([baseName '_opt.mat'], 'ISCS_Ty', 'ISCS_Tu', 'ISCS_Ad', 'ISCS_Bd', 'ISCS_Cd', 'ISCS_Dd', 'tuning');

    % Simulate and plot the optimal controller
    J = sim_plot_cost_controller(tEnd, options, ctrl, nom, tuning, params);

    fprintf('\nJ before: %.4f  ->  J after: %.4f\n', J_without_opt, J);
end

%% Controller family for test bench (aggressiveness variants)
% Variant k: r1/alpha(k), r2/alpha(k) -> alpha > 1: actuation cheaper -> more aggressive
% controller1 = least aggressive ... controller3 = tuning (optimized) ... controller5 = most aggressive
% NOTE: overwrites controller1.mat from above; the optimized result stays in controller1_opt.mat

if makeVariants
    % create 5 controllers
    Create_all_scaled_controllers
    %% Plot all variants on the obstacle course
    % Plot all scaled parameter sets
    Plot_all_scaled_controllers
    
end
