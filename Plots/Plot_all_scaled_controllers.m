figure('Name', 'Controller variants on obstacle course');
cols = lines(nVar);
tRef = [options.ref.omega(:,1); tEnd];
wRef = [options.ref.omega(:,2); options.ref.omega(end,2)];

ax(1) = subplot(3,1,1); hold on; grid on;
stairs(tRef, wRef, '--k', 'LineWidth', 1.3, 'DisplayName', '\omega_{e,ref}');
yline(50, ':r', 'LineWidth', 1.2, 'DisplayName', 'Stall limit');
ylabel('\omega_e [rad/s]');

ax(2) = subplot(3,1,2); hold on; grid on;  ylabel('u_\alpha [%]');
ax(3) = subplot(3,1,3); hold on; grid on;  ylabel('\Delta u_\zeta [^\circ CA]');  xlabel('Time t [s]');

for k = 1:nVar
    if isempty(res(k).out), continue; end   % skip failed simulations
    o   = res(k).out;
    lbl = sprintf('C%d (\\alpha=%g, J=%.0f)', k, alpha(k), res(k).J);
    plot(ax(1), o.omega_e.Time,     o.omega_e.Data,     'Color', cols(k,:), 'LineWidth', 1.2, 'DisplayName', lbl);
    plot(ax(2), o.u_alpha_cmd.Time, o.u_alpha_cmd.Data, 'Color', cols(k,:), 'LineWidth', 1.2);
    plot(ax(3), o.du_ign_cmd.Time,  o.du_ign_cmd.Data,  'Color', cols(k,:), 'LineWidth', 1.2);
end

% Load switching times in all subplots
iSw = find(diff(options.ref.load(:,2)) ~= 0) + 1;
for a = ax
    for i = iSw.'
        xline(a, options.ref.load(i,1), '--', 'Color', [0 0.6 0], 'HandleVisibility', 'off');
    end
end

legend(ax(1), 'Location', 'eastoutside');
linkaxes(ax, 'x');  xlim([0 tEnd]);
title(ax(1), sprintf('Controller variants (KI=%.3g, q=%.3g, base r1=%.3g, r2=%.3g)', ...
    tuning.KI, tuning.q, tuning.r1, tuning.r2));