fprintf('\n============== CONTROLLER VARIANTS ==============\n');
fprintf(' #  alpha |   r1      r2    |     J    | min omega | wc [rad/s] | PM [deg] |  mu   | obs/fb | status\n');

nVar = numel(alpha);
res  = struct('out', cell(1, nVar), 'J', NaN, 'tuning', []);

for k = 1:nVar
    % Variant tuning
    tk = tuning;
    tk.r1 = tuning.r1 / alpha(k);
    tk.r2 = tuning.r2 / alpha(k);
    res(k).tuning = tk;

    % Synthesis + save (only the matrices required for the test bench)
    ctrl_k  = ControllerSynthesis(lin, tk, false);
    ISCS_Ad = ctrl_k.Ad;  ISCS_Bd = ctrl_k.Bd;  ISCS_Cd = ctrl_k.Cd;  ISCS_Dd = ctrl_k.Dd;
    Ad = ISCS_Ad;  Bd = ISCS_Bd;  Cd = ISCS_Cd;  Dd = ISCS_Dd;
    save(sprintf('controller%d.mat', k), 'ISCS_Ty', 'ISCS_Tu', 'ISCS_Ad', 'ISCS_Bd', 'ISCS_Cd', 'ISCS_Dd');

    % Simulate on the obstacle course
    ws = warning('off', 'all');
    try
        out_k = sim('ControllerTestModel', tEnd, options.sim_options);
        res(k).out = out_k;
        res(k).J   = AnalyzeNonlinearController(out_k, nom, tk, false);
        omin    = min(out_k.omega_e.Data);
        stalled = out_k.omega_e.Time(end) < tEnd - 1e-6 || omin < 50;
    catch
        omin = NaN;  stalled = true;
    end
    warning(ws);

    % Status
    if ~ctrl_k.stable,                         status = 'UNSTABLE';
    elseif stalled,                            status = 'STALL';
    elseif ctrl_k.mu < 0.5 || ctrl_k.wc > 4,   status = 'spec violated (mu/wc)';
    else,                                      status = 'ok';
    end

    fprintf(' %d  %5.2f | %6.3g  %6.3g | %8.2f | %9.1f | %10.3f | %8.1f | %5.3f | %6.2f | %s\n', ...
        k, alpha(k), tk.r1, tk.r2, res(k).J, omin, ctrl_k.wc, ctrl_k.Pm, ctrl_k.mu, ...
        ctrl_k.ratio, status);
end

% Save the tunings of all variants (for the report / bench notes)
variantTunings = [res.tuning];
save('controller_variants_tuning.mat', 'alpha', 'variantTunings');