function [nom, lin] = Linearization_OP(params, options, u_alpha_OP, du_ign_OP)
% Independent linearization for operating point optimization
% Original Linearization.m remains unchanged.

%% Operating point values

u_alpha = u_alpha_OP;
du_ign_nom = du_ign_OP;

% Make operating point available to Simulink
assignin('base', 'u_alpha', u_alpha);
assignin('base', 'du_ign_nom', du_ign_nom);

%% Steady-state simulation

tEnd = 60;
out = sim('NonlinearModel', tEnd, options.sim_options);

%% Extract simulation results

omega_e = out.omega_e.Data;
p_m = out.p_m.Data;

nom.u_alpha = u_alpha;
nom.du_ign = du_ign_nom;
nom.omega_e = omega_e(end);
nom.p_m = p_m(end);

%% Nominal delay times

nom.tau_IPS = 2*pi / nom.omega_e;
nom.tau_ign = 2*pi / (5*nom.omega_e);

nom.q_IPS = out.mdot_beta.Data(end) / nom.omega_e;
nom.q_ign = nom.du_ign;

%% 4th order Pade approximation

[numIPS, denIPS] = pade(nom.tau_IPS, 4);
sysIPS = ss(tf(numIPS, denIPS));
[Aips, Bips, Cips, Dips] = ssdata(sysIPS);

[numIGN, denIGN] = pade(nom.tau_ign, 4);
sysIGN = ss(tf(numIGN, denIGN));
[Aign, Bign, Cign, Dign] = ssdata(sysIGN);

%% Initial conditions

x0ips = -(Aips \ Bips);
x0ign = -(Aign \ Bign);

%% Store Pade variables

nom.Aips = Aips;
nom.Bips = Bips;
nom.Cips = Cips;
nom.Dips = Dips;
nom.x0ips = x0ips;

nom.Aign = Aign;
nom.Bign = Bign;
nom.Cign = Cign;
nom.Dign = Dign;
nom.x0ign = x0ign;

%% Linearization

u_norm = [1; 1];
x_norm = [1; 1; nom.x0ips; nom.x0ign];

% Make nominal values available to Simulink
assignin('base', 'nom', nom);

[lin.As, lin.Bs, lin.Cs, lin.Ds] = ...
    linmod('NonlinearModelNorm', x_norm, u_norm);

end