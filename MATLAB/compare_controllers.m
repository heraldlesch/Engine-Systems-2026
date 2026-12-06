%% Compare all controllers
clear; clc; close all;

%% initialize
runIdentification = false; 
valIdentification = false;
disp_params       = false;
valLinearization  = false;
Load_path_data_params
Controller_Ref_Signals

Ts = 0.001;      % (NOT a tuning parameter, but must also be passed) sampling rate - MUST be 0.001

%% loop over controllers
% controller1 = old, 
% 2 = none, 
% 3 = mild, 
% 4 = medium, 
% 5 = strong
names   = {'old', 'none', 'mild', 'medium', 'strong'};
out_all = cell(1,5);
J_all   = zeros(1,5);

% tuning of each controller
%        KI        r1          r2           q
P = [ 1.684     0.04478     0.001794     0.03573  ;   % old
    2.5       0.0319234   0.00155917   0.0359475;   % none
    1.57841   0.0159276   0.000269448  0.0334446;   % mild
    1.73839   0.01        0.000230365  0.0463274;   % medium
    1.36206   0.0308902   0.000304722  0.033018 ];  % strong

for i = 1:5
    fprintf('\n%-7s:\n', names{i});
    load(sprintf('controller%d.mat', i));          % ISCS_Ad ... ISCS_Ty

    % operating point of this controller (from its normalization matrices)
    nom.u_alpha = ISCS_Tu(1,1);
    nom.du_ign  = ISCS_Tu(2,2);
    nom.omega_e = ISCS_Ty;
    u_alpha     = nom.u_alpha;                     % in case the model reads these
    du_ign_nom  = nom.du_ign;

    tuning = struct('KI', P(i,1), 'r1', P(i,2), 'r2', P(i,3), 'q', P(i,4), 'Ts', Ts);

    out = sim('ControllerTestModel', tEnd, options.sim_options);
    J_all(i) = AnalyzeNonlinearController(out, nom, tuning, true, ref, options);
    sgtitle(sprintf('%s: J = %.2f', names{i}, J_all(i)));
    out_all{i} = out;
end

%% All responses in one figure
figure;

subplot(3,1,1); hold on; grid on;
plot(out_all{1}.omega_ref.Time, out_all{1}.omega_ref.Data, 'k--');
for i = 1:5
    plot(out_all{i}.omega_e.Time, out_all{i}.omega_e.Data);
end
ylabel('\omega_e [rad/s]');
legend([{'ref'}, names]);

subplot(3,1,2); hold on; grid on;
for i = 1:5
    plot(out_all{i}.u_alpha_cmd.Time, out_all{i}.u_alpha_cmd.Data);
end
ylabel('u_\alpha [%]');

subplot(3,1,3); hold on; grid on;
for i = 1:5
    plot(out_all{i}.du_ign_cmd.Time, out_all{i}.du_ign_cmd.Data);
end
ylabel('\Delta u_\zeta [deg CA]');
xlabel('t [s]');