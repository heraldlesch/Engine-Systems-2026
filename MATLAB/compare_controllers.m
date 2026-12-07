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
% for i = 4        % only medium while tuning dist_gain; later back to 1:5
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
    [J(i), segS{i}] = AnalyzeNonlinearController(out, nom, tuning, true, options.ref, options);
    % J_all(i) = sim_plot_cost_controller(tEnd, options, ctrl, nom, tuning, params);
    sgtitle(sprintf('%s: J = %.2f', names{i}, J_all(i)));
    out_all{i} = out;
end


names      = {'old','none','mild','medium','strong'};
benchFiles = {'ctrltest_0075.mat','ctrltest_0076.mat','ctrltest_0077.mat', ...
    'ctrltest_0078.mat','ctrltest_0079.mat'};   % fill in: same order as names
duIgn      = [-20 -23.10 -17.80 -19.30 -18.72];            % nominal ignition per controller

keep = true(12,1); keep(8) = false;                         % window 8 = 70-80 s (the failure)
fprintf('\n%-8s %8s %8s %10s %10s\n', '', 'bench', 'sim', 'bench-w/o', 'sim-w/o');
for i = 1:5
    segB = benchSegments(benchFiles{i}, duIgn(i));
    fprintf('%-8s %8.1f %8.1f %10.1f %10.1f\n', names{i}, ...
        sum(segB(:)), sum(segS{i}(:)), ...
        sum(segB(keep,:),'all'), sum(segS{i}(keep,:),'all'));
    disp([segB segS{i}])
end


% %% All responses in one figure
% figure;
% 
% subplot(3,1,1); hold on; grid on;
% plot(out_all{1}.omega_ref.Time, out_all{1}.omega_ref.Data, 'k--');
% for i = 1:5
%     plot(out_all{i}.omega_e.Time, out_all{i}.omega_e.Data);
% end
% ylabel('\omega_e [rad/s]');
% legend([{'ref'}, names]);
% 
% subplot(3,1,2); hold on; grid on;
% for i = 1:5
%     plot(out_all{i}.u_alpha_cmd.Time, out_all{i}.u_alpha_cmd.Data);
% end
% ylabel('u_\alpha [%]');
% 
% subplot(3,1,3); hold on; grid on;
% for i = 1:5
%     plot(out_all{i}.du_ign_cmd.Time, out_all{i}.du_ign_cmd.Data);
% end
% ylabel('\Delta u_\zeta [deg CA]');
% xlabel('t [s]');
% 

%% for now
% band_noise


function seg = benchSegments(file, du_ign_nom)
m  = load(file);
t  = m.meas.time(:);
w  = m.meas.omega_e.signals.values(:);
wr = m.meas.omega_e_desired.signals.values(:);
ua = m.meas.cont_out.signals.values(:);
n  = min(numel(ua), numel(t));
t = t(1:n); w = w(1:n); wr = wr(1:n); ua = ua(1:n);
kmax = 1/(1 - 2.3345e-4*du_ign_nom^2);
sp = 0.2*kmax^2.5*abs(w - wr);
th = abs(gradient(ua, t));
edges = 0:10:120;
seg = zeros(numel(edges)-1, 2);
for k = 1:numel(edges)-1
    ii = t >= edges(k) & t < edges(k+1);
    seg(k,:) = [trapz(t(ii), sp(ii)), trapz(t(ii), th(ii))];
    
end
fprintf('%s: total %.1f (speed %.1f | throttle %.1f)\n', file, sum(seg(:)), sum(seg(:,1)), sum(seg(:,2)));
end