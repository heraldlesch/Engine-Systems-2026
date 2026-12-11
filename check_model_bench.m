t  = out.omega_e.Time;
e  = out.omega_e.Data - interp1(out.omega_ref.Time, out.omega_ref.Data, t, 'previous', 'extrap');
tu = (t(1):1e-3:t(end))';  eu = interp1(t, e, tu);          % uniform 1 kHz
q  = (tu>=35 & tu<39.5) | (tu>=65 & tu<69.5) | (tu>=95 & tu<99.5) | (tu>=123 & tu<129.5);

[z,p,k] = butter(2, [0.1 0.5]/500, 'bandpass'); [sos,g] = zp2sos(z,p,k); e1 = filtfilt(sos,g,eu);
[z,p,k] = butter(2, [0.5 2]/500,   'bandpass'); [sos,g] = zp2sos(z,p,k); e2 = filtfilt(sos,g,eu);
fprintf('0.1-0.5 Hz: %.2f rad/s (bench ~2.0) | 0.5-2 Hz: %.2f rad/s (bench ~0.9)\n', rms(e1(q)), rms(e2(q)));