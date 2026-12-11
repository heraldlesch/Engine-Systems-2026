% bench (medium = 0078)
m   = load('ctrltest_0078.mat');      % medium
out = out_all{4};                     % medium
tb = m.meas.time(:);
eb = m.meas.omega_e.signals.values(:) - m.meas.omega_e_desired.signals.values(:);

% simulation (same controller), shifted by the settle time
ts = out.omega_e.Time - options.t_settle;
es = out.omega_e.Data - interp1(out.omega_ref.Time, out.omega_ref.Data, out.omega_e.Time, 'previous', 'extrap');

figure; hold on; grid on;
plot(tb, eb, 'Color', [0.7 0.7 0.7]);
plot(ts, es, 'b');
xlim([20 30]); ylim([-10 10]);
xlabel('t [s] (bench time)'); ylabel('\omega_e - \omega_{ref} [rad/s]');
legend('bench', 'sim');