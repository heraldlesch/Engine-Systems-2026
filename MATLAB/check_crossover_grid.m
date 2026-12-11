%% Total open-loop crossover of each controller over the test's operating points
% Each controller stays fixed (designed at its own operating point).
% The plant is re-linearized at other throttle positions and rescaled into
% the controller's normalized coordinates, then wc = crossover of P*C.
clear; clc; close all;

runIdentification = false;
valIdentification = false;
disp_params       = false;
valLinearization  = false;
Load_path_data_params
Controller_Ref_Signals
Ts = 0.001;

names = {'old','none','mild','medium','strong'};
uaNom = [2.5     3.2465  3.0834  3.1237  3.0531];
duIgn = [-20    -23.10  -17.80  -19.30  -18.72];
%        KI        r1          r2          
P = [ 1.684     0.04478     0.001794     0.03573  ;   % old
    2.5       0.0319234   0.00155917   0.0359475;   % none
    1.57841   0.0159276   0.000269448  0.0334446;   % mild
    1.73839   0.01        0.000230365  0.0463274;   % medium
    1.36206   0.0308902   0.000304722  0.033018 ];  % strong

% throttle positions covering the test's speed range without load (~78-157 rad/s)
ua_grid = [];

nG    = numel(ua_grid) + 1;            % last column = controller's own operating point
WC    = nan(5, nG);
WOP   = nan(5, nG);

for i = 1:5
    tuning = struct('KI',P(i,1),'r1',P(i,2),'r2',P(i,3),'q',P(i,4),'Ts',Ts);

    % controller at its own operating point
    [nom_c, lin_c] = Linearization_OP(params, options, uaNom(i), duIgn(i));
    ctrl = ControllerSynthesis(lin_c, tuning, false);
    T   = feedback(ctrl.Lopen_c, 1);
    bwT = bandwidth(T);                                        % 1) closed-loop bandwidth
    wIn = max(getGainCrossover(ctrl.Controller_c*ctrl.Plant, 1)); % 2) broken at plant input (2x2)
    wLQ = max(getGainCrossover(ss(ctrl.A, ctrl.B, ctrl.K, 0), 1)); % 3) state-feedback loop
    k = [1 1.2 1.5 2];
    wk = arrayfun(@(kk) max(getGainCrossover(kk*ctrl.Lopen_c,1)), k);
    fprintf('%-7s wc for gain x%s: %s\n', names{i}, mat2str(k), mat2str(wk,3));
    [~,~,~,wD] = margin(c2d(ctrl.Plant, Ts, 'zoh')*ctrl.Controller_d); % 5) discrete
    fprintf('%-7s wc %.2f | bw(T) %.2f | input-loop %.2f | LQ-loop %.2f | discrete %.2f\n', ...
        names{i}, ctrl.wc, bwT, wIn, wLQ, wD);
    C    = ctrl.Controller_c;
    Tuc  = diag([nom_c.u_alpha, nom_c.du_ign]);
    Tyc  = nom_c.omega_e;

    uas = [ua_grid, uaNom(i)];
    for k = 1:nG
        [nom_k, lin_k] = Linearization_OP(params, options, uas(k), duIgn(i));
        Pk   = ss(lin_k.As, lin_k.Bs, lin_k.Cs, lin_k.Ds);   % normalized at its own point
        Tuk  = diag([nom_k.u_alpha, nom_k.du_ign]);
        Tyk  = nom_k.omega_e;

        Pk_c = (Tyk / Tyc) * Pk * (Tuk \ Tuc);               % into controller coordinates
        [~, ~, ~, WC(i,k)] = margin(Pk_c * C);              % same as ctrl.wc in ControllerSynthesis
        WOP(i,k) = nom_k.omega_e;
    end
    fprintf('%-7s done (wc at own point = %.2f, from synthesis %.2f)\n', ...
        names{i}, WC(i,end), ctrl.wc);
end

%% Table: wc per controller and operating point
fprintf('\n%-8s', '');
fprintf('  ua=%-5.2f', ua_grid); fprintf('  own OP\n');
for i = 1:5
    fprintf('%-8s', names{i});
    fprintf('  %8.2f', WC(i,:)); fprintf('\n');
    fprintf('%-8s', '  omega');
    fprintf('  %8.0f', WOP(i,:)); fprintf('\n');
end
wcMax = max(WC, [], 2);
fprintf('\nmax wc over grid:');
for i = 1:5, fprintf('  %s %.2f', names{i}, wcMax(i)); end
fprintf('\n');