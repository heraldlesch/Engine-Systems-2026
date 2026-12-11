%% Compare controllers: newest vs. old vs. medium (same sim model, same input)
clear; clc; close all;
%% initialize
runIdentification = false;
valIdentification = false;
disp_params       = false;
valLinearization  = false;
Load_path_data_params
Controller_Ref_Signals
Ts = 0.001;      % (NOT a tuning parameter, but must also be passed) sampling rate - MUST be 0.001

%% controllers to compare (files must be on the MATLAB path)
names = {'old', 'medium', 'newest'};
files = {'controller_old.mat', 'controller_medium.mat', 'controller_newest.mat'};
% tuning of each controller (only used for the plot titles and Ts)
%        KI        r1          r2           q
P = [ 1.684     0.04478     0.001794     0.03573   ;   % old
    1.73839   0.01        0.000230365  0.0463274 ;   % medium
    2.5       0.746183    0.00445762   0.00878031];  % newest (old OP + medium separation)

nC      = numel(names);
out_all = cell(1, nC);
J       = zeros(1, nC);
segS    = cell(1, nC);

%% simulate each controller
for i = 1:nC
    fprintf('\n%-7s:\n', names{i});
    load(files{i});                                % ISCS_Ad ... ISCS_Ty
    % operating point of this controller (from its normalization matrices)
    nom.u_alpha = ISCS_Tu(1,1);
    nom.du_ign  = ISCS_Tu(2,2);
    nom.omega_e = ISCS_Ty;
    u_alpha     = nom.u_alpha;                     % in case the model reads these
    du_ign_nom  = nom.du_ign;
    tuning = struct('KI', P(i,1), 'r1', P(i,2), 'r2', P(i,3), 'q', P(i,4), 'Ts', Ts);

    out = sim('ControllerTestModel', tEnd, options.sim_options);
    [J(i), segS{i}] = AnalyzeNonlinearController(out, nom, tuning, true, options.ref, options);
    sgtitle(sprintf('%s: J = %.2f', names{i}, J(i)));
    out_all{i} = out;
end

%% summary table
fprintf('\n%-8s %8s %8s %8s %10s %10s\n', '', 'J', 'speed', 'throttle', 'w_nom', 'du_ign');
for i = 1:nC
    S = load(files{i}, 'ISCS_Tu', 'ISCS_Ty');
    fprintf('%-8s %8.1f %8.1f %8.1f %10.1f %10.2f\n', names{i}, J(i), ...
        sum(segS{i}(:,1)), sum(segS{i}(:,2)), S.ISCS_Ty, S.ISCS_Tu(2,2));
end

% cost per 10 s window (speed + throttle), one column per controller
win = compose('%d-%d', (0:10:110)', (10:10:120)');
tot = cell2mat(cellfun(@(s) sum(s,2), segS, 'UniformOutput', false));
disp(array2table(round(tot,2), 'RowNames', win, 'VariableNames', names))

%% all speed responses in one figure
figure; hold on; grid on;
plot(out_all{1}.omega_ref.Time, out_all{1}.omega_ref.Data, 'k--');
for i = 1:nC
    plot(out_all{i}.omega_e.Time, out_all{i}.omega_e.Data);
end
ylabel('\omega_e [rad/s]'); xlabel('t [s]');
legend([{'ref'}, names], 'Location', 'best');
title('Speed response: newest vs. old vs. medium');