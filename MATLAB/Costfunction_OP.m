function J = Costfunction_OP(z, tuning, params, options, tEnd, lb, ub)

% Ensure column vectors
z  = z(:);
lb = lb(:);
ub = ub(:);

% Check optimization bounds
if any(z < lb) || any(z > ub)

    violation = max(lb-z,0) + max(z-ub,0);

    J = 1e6 + 1e4*sum(violation.^2);

    [n,Jbest] = evalLog_OP('add',J);

    fprintf(' Eval %3d: J = %9.2f | outside bounds\n', ...
        n,J);

    return
end

% Evaluate valid operating point
[J,~,~,~,~] = Evaluate_OP( ...
    z,tuning,params,options,tEnd);

end