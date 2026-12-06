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
optSetJoint.globalSearch = true;

% --- Separation of scales: how strongly is it enforced? ---
sepLevel = 'mild';    % 'none' | 'mild' | 'medium' | 'strong'

controllername_opt = sprintf('controller_joint_%s.mat', sepLevel);

% basic checks (always active)
options.spec.mu_min          = 0.5;        % [-]     min return difference
options.spec.wc_max          = 4;          % [rad/s] total loop crossover (course limit)
options.spec.PM_min          = 45;         % [deg]   total loop phase margin
options.spec.wc_ign_max      = 1000;       % [rad/s] ignition channel, implementable with Ts = 1 ms
options.spec.omega_nom_range = [110 160];  % [rad/s] allowed nominal speed of the operating point

% separation of scales:  wc_th_max  wc_ign_min  ratio_soft  w_sep
switch sepLevel
    case 'none',   sep = [Inf    0     1     0  ];
    case 'mild',   sep = [10     100   20    30 ];
    case 'medium', sep = [6      150   50    50 ];
    case 'strong', sep = [3      200   100   100];
    otherwise, error('Unknown sepLevel: %s', sepLevel);
end
options.spec.wc_th_max  = sep(1);   % [rad/s] throttle channel crossover, upper limit (hard)
options.spec.wc_ign_min = sep(2);   % [rad/s] ignition channel crossover, lower limit (hard)
options.spec.ratio_soft = sep(3);   % [-]     desired wc_ign / wc_th (soft)
options.spec.w_sep      = sep(4);   % [-]     weight of the soft term (penalty per factor 10)

% Start values of the controller parameters
tuning.KI = 0.255184;
tuning.r1 = 0.0253345;
tuning.r2 = 0.000369666;
tuning.q  = 0.013532;
tuning.Ts = 0.001;

% Parameter order: [u_alpha, abs(du_ign), KI, r1, r2, q]
optSetJoint.x0 = [2.5; 20; tuning.KI; tuning.r1; tuning.r2; tuning.q];
optSetJoint.lb = [1.5; 10; 0.05;  0.01; 1e-4; 1e-3];
optSetJoint.ub = [3.5; 40; 2.5;   10;   0.01; 0.1 ];

optSetJoint.maxEvalsGlobal = 200;   % functional test ca. 15; real run: ~100

optSetJoint.nRestarts = 3;
optSetJoint.maxIterLocal   = 100;    % functional test ca. 6; real run: ~100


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
    save(sprintf('joint_optimization_result_%s.mat', sepLevel), ...
        'op', 'tuning', 'nom', 'Jopt', 'sepLevel');
end

%% Test controller on nonlinear engine & time-domain plots and competition cost
fprintf('\n============== CONTROLLER (%s) ON NONLINEAR MODEL ==============\n', sepLevel);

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

