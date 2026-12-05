clear; clc; close all;

%% USER INPUT SECTION

% (unnecessary for controller tuning)
runIdentification = false; 
valIdentification = false;
disp_params       = false;
valLinearization  = false;
runOptimization = false;
makeVariants = false;

% === JOINT OPTIMIZATION: OPERATING POINT + LQGI ===

runJointOptimization = true;
controllername_opt = 'controller_opt.mat';
optSetJoint.globalSearch = true;

% Startwerte der Reglerparameter
tuning.KI = 1.684;
tuning.r1 = 0.04478;
tuning.r2 = 0.001794;
tuning.q  = 0.03573;
tuning.Ts = 0.001;

% Parameter order:
% [u_alpha, abs(du_ign), KI, r1, r2, q]

optSetJoint.x0 = [ ...
    2.5; ...
    20; ...
    tuning.KI; ...
    tuning.r1; ...
    tuning.r2; ...
    tuning.q];

optSetJoint.lb = [ ...
    2; ...
    15; ...
    0.8; ...
    0.02; ...
    0.0005; ...
    0.015];

optSetJoint.ub = [ ...
    3.5; ...
    35; ...
    2.5; ...
    0.1; ...
    0.005; ...
    0.08];

optSetJoint.maxEvalsGlobal = 15;  % First test
optSetJoint.maxIterLocal = 5;    % First test
% === CONTROLLER TUNING ===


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


%% Normalization & Linearization / Joint Optimization

if runJointOptimization

    [op, tuning, nom, lin, ctrl, Jopt] = ...
        OptimizeJoint(tuning, params, options, tEnd, optSetJoint);

else

    [nom, lin] = Linearization(params, options);
    lin.nom = nom;

    ctrl = ControllerSynthesis(lin, tuning);

end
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
% ctrl = ControllerSynthesis(lin, tuning);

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
if runJointOptimization
    save('joint_optimization_result.mat', ...
        'op', 'tuning', 'nom', 'Jopt');
end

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

