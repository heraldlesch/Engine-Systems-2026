function J = sim_plot_cost_controller(tEnd, options, ctrl, nom, tuning, params)
    
    ISCS_Ad = ctrl.Ad;
    ISCS_Bd = ctrl.Bd;
    ISCS_Cd = ctrl.Cd;
    ISCS_Dd = ctrl.Dd;

    ISCS_Tu = diag([nom.u_alpha, nom.du_ign]);
    ISCS_Ty = nom.omega_e;

    try
        out = sim('ControllerTestModel', tEnd, options.sim_options);
        PlotFrequencyAnalysis(ctrl.Lopen_c, ctrl.Controller_c, ctrl.mu);
        doPlots = true;
        J = AnalyzeNonlinearController(out, nom, tuning, doPlots, options.ref, options);
    catch err
        fprintf('Simulation with optimal tuning failed: %s\n', err.message);
        for c = 1:numel(err.cause), fprintf('  -> %s\n', err.cause{c}.message); end
        J = NaN;
    end

end