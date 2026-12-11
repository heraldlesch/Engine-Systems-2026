%% Check: does the linear loop L = P*C match the nonlinear Simulink loop?
% Small speed-reference step at the controller's own operating point, no load,
% no torque disturbance. If the normalization (ISCS_Tu/ISCS_Ty) in Simulink is
% consistent with the linearization, the nonlinear response matches the step
% response of T = L/(1+L), and our wc is computed for the right loop.
clear; clc; close all;
runIdentification = false;
valIdentification = false;
disp_params       = false;
valLinearization  = false;
Load_path_data_params
Controller_Ref_Signals            % defines options, options.sim_options, ...
Ts = 0.001;

%% Controller: medium (change index to test another one)
i     = 4;
names = {'old','none','mild','medium','strong'};
uaNom = [2.5     3.2465  3.0834  3.1237  3.0531];
duIgn = [-20    -23.10  -17.80  -19.30  -18.72];
P = [ 1.684     0.04478     0.001794     0.03573  ;
      2.5       0.0319234   0.00155917   0.0359475;
      1.57841   0.0159276   0.000269448  0.0334446;
      1.73839   0.01        0.000230365  0.0463274;
      1.36206   0.0308902   0.000304722  0.033018 ];
tuning = struct('KI',P(i,1),'r1',P(i,2),'r2',P(i,3),'q',P(i,4),'Ts',Ts);

[nom, lin] = Linearization_OP(params, options, uaNom(i), duIgn(i));
ctrl = ControllerSynthesis(lin, tuning, true);

% hand exactly this controller to Simulink
ISCS_Ad = ctrl.Ad; ISCS_Bd = ctrl.Bd; ISCS_Cd = ctrl.Cd; ISCS_Dd = ctrl.Dd;
Ad = ISCS_Ad; Bd = ISCS_Bd; Cd = ISCS_Cd; Dd = ISCS_Dd;
ISCS_Tu = diag([nom.u_alpha, nom.du_ign]);
ISCS_Ty = nom.omega_e;
u_alpha    = nom.u_alpha;
du_ign_nom = nom.du_ign;

%% Test input: hold omega_nom, small step at t_step, no load
dW     = 5;          % step size [rad/s] (small -> linear, but above the noise)
t_step = 10;         % s, let everything settle first
tEnd   = 25;
w0     = nom.omega_e;
ref.omega = [0 w0; t_step w0; t_step w0+dW; tEnd w0+dW];
ref.load  = [0 0; tEnd 0];
options.ref = ref;
dist_gain = 0;       % torque disturbance off for this test

out = sim('ControllerTestModel', tEnd, options.sim_options);

%% Nonlinear response
t  = out.omega_e.Time;
w  = out.omega_e.Data;
wb = mean(w(t > t_step-2 & t < t_step));          % speed just before the step
ts = t(t >= t_step) - t_step;
dw_nl = w(t >= t_step) - wb;

%% Linear prediction: closed loop T = L/(1+L), normalized -> physical
T = feedback(ctrl.Lopen_c, 1);
tl = linspace(0, tEnd - t_step, 2000)';
dw_lin = dW * step(T, tl);    % normalized step dW/Ty, back to rad/s: *Ty -> dW*step

%% Compare
figure; hold on; grid on;
plot(ts, dw_nl, 'b');
plot(tl, dw_lin, 'r--', 'LineWidth', 1.5);
yline(dW, 'k:');
xlabel('time after step [s]'); ylabel('\Delta\omega_e [rad/s]');
legend('nonlinear Simulink', 'linear T = L/(1+L)', 'reference', 'Location', 'southeast');
title(sprintf('%s: linear vs nonlinear step (wc = %.2f rad/s)', names{i}, ctrl.wc));

% simple numbers
pk_nl  = max(dw_nl);  pk_lin = max(dw_lin);
t63_nl  = ts(find(dw_nl  >= 0.63*dW, 1));
t63_lin = tl(find(dw_lin >= 0.63*dW, 1));
fprintf('\npeak:        nonlinear %.2f | linear %.2f rad/s\n', pk_nl, pk_lin);
fprintf('t(63%%):      nonlinear %.3f | linear %.3f s\n', t63_nl, t63_lin);
fprintf('speed before step %.2f rad/s (omega_nom %.2f)\n', wb, w0);
