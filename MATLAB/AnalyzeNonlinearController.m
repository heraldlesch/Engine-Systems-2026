function [J, seg] = AnalyzeNonlinearController(out, nom, tuning, doPlots, ref, options)
% 1) optionally does plots (with load switching times if ref is passed)
% 2) calculates the cost function with current tuning parameters

%% (needed for both following sections)
% sim outputs
t         = out.omega_e.Time;
omega     = out.omega_e.Data;       % [rad/s]
u_alpha   = out.u_alpha_cmd.Data;   % [%]
du_ign    = out.du_ign_cmd.Data;    % [deg CA]

% Align reference speed with t in case omega_ref has its own time vector
if isequal(t, out.omega_ref.Time)
    omega_ref = out.omega_ref.Data;
else
    omega_ref = interp1(out.omega_ref.Time, out.omega_ref.Data, t, 'previous', 'extrap');
end

%% 1) Time-domain plots of speed, throttle, and ignition
if doPlots

    % --- Time-Domain Plot (Speed + Both Actuators) ---
    figure('Name', 'Nonlinear Closed-Loop Time-Domain Response');

    subplot(3, 1, 1);
    plot(t, omega_ref, '--k', 'LineWidth', 1.3, 'DisplayName', '\omega_{e,ref}');
    hold on;
    plot(t, omega, 'b', 'LineWidth', 1.5, 'DisplayName', '\omega_e');
    yline(50, ':r', 'LineWidth', 1.2, 'DisplayName', 'Stall limit (50 rad/s)');

    % Mark load switching times (from ref.load in Main)
    if nargin >= 5
        tLoad = ref.load(:,1);
        TLoad = ref.load(:,2);
        iSwitch = find(diff(TLoad) ~= 0) + 1;    % rows where the load changes
        for k = 1:numel(iSwitch)
            i = iSwitch(k);
            if TLoad(i) > TLoad(i-1), lbl = 'load on'; else, lbl = 'load off'; end
            h = xline(tLoad(i), '--', lbl, 'Color', [0 0.6 0], 'LineWidth', 1.2, ...
                'LabelVerticalAlignment', 'bottom');
            if k == 1
                h.DisplayName = 'Load switching';
            else
                h.HandleVisibility = 'off';
            end
        end
    end

    ylabel('\omega_e [rad/s]');
    title(sprintf('Closed-Loop Response (K_I=%.2f, r_1=%.2f, r_2=%.2f, q=%.3g)', ...
        tuning.KI, tuning.r1, tuning.r2, tuning.q));
    legend('Location', 'best');
    grid on;

    subplot(3, 1, 2);
    plot(t, u_alpha, 'b', 'LineWidth', 1.5);
    ylabel('u_\alpha [%]');
    grid on;

    subplot(3, 1, 3);
    plot(t, du_ign, 'b', 'LineWidth', 1.5);
    ylabel('\Delta u_\zeta [^\circ CA]');
    xlabel('Time t [s]');
    grid on;
end

%% 2) Competition Cost Function J
k_zeta = 2.3345e-4;                % [(deg CA)^-2]
Delta_u_zeta_nom = nom.du_ign;     % [deg CA]
k_max = 1 / (1 - k_zeta * (Delta_u_zeta_nom^2));
speed_err_term     = 0.2 * (k_max^2.5) * abs(omega - omega_ref);
du_alpha_dt        = gradient(u_alpha, t);
throttle_rate_term = abs(du_alpha_dt);

idx = t >= options.t_settle;       % only evaluate after settling phase
J = trapz(t(idx), speed_err_term(idx) + throttle_rate_term(idx));
fprintf('speed %.1f | throttle %.1f\n', ...
    trapz(t(idx), speed_err_term(idx)), trapz(t(idx), throttle_rate_term(idx)));
if doPlots
    fprintf('Competition cost J = %.6f\n', J);
end


edges = (0:10:120) + options.t_settle;            % 10 s windows, in bench record time
seg = zeros(numel(edges)-1, 2);
for k = 1:numel(edges)-1
    ii = t >= edges(k) & t < edges(k+1);
    seg(k,:) = [trapz(t(ii), speed_err_term(ii)), trapz(t(ii), throttle_rate_term(ii))];
end
disp(array2table(seg, 'VariableNames', {'speed','throttle'}, ...
    'RowNames', compose('%d-%d', edges(1:end-1)'-options.t_settle, edges(2:end)'-options.t_settle)))


end
