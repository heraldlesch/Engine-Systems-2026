%% EstimateSpeedNoise.m
% Estimates the speed-measurement noise from the steadiest sections of a
% measurement file and computes the "Noise power" for the Simulink
% Band-Limited White Noise block (variance = noise power / sample time).
%
% Method: split the measured speed into windows, remove offset + linear
% trend in each window, keep the windows with the least remaining slow
% variation (= steady operation), and take the median residual std there.

clear; clc;

%% Settings
dataFile  = 'dynamic_0002.mat';  % measurement file (must be on the path)
Ts        = 0.001;               % sample time of the noise block [s]
winTime   = 1;                   % window length [s]
steadyPct = 20;                  % use the steadiest 20 % of all windows
smoothT   = 0.2;                 % time constant to separate slow dynamics [s]

%% Load data
load(dataFile, 'meas');
t = meas.omega_e.time(:);
w = meas.omega_e.signals.values(:);

dt       = median(diff(t));                 % data sample time
nWin     = round(winTime / dt);             % samples per window
nSmooth  = max(3, round(smoothT / dt));     % samples for moving average
nWindows = floor(numel(w) / nWin);

%% Analyze each window
sigmaWin = zeros(nWindows, 1);   % noise std in window
driftWin = zeros(nWindows, 1);   % slow variation left after detrending

for k = 1:nWindows
    idx      = (k-1)*nWin + (1:nWin);
    residual = detrend(w(idx));              % remove offset + linear trend
    slow     = movmean(residual, nSmooth);   % remaining slow dynamics
    sigmaWin(k) = std(residual - slow);      % high-frequency part = noise
    driftWin(k) = max(slow) - min(slow);     % how "unsteady" the window is
end

%% Select steadiest windows (no toolbox needed)
driftSorted = sort(driftWin);
threshold   = driftSorted(max(1, ceil(steadyPct/100 * nWindows)));
steady      = driftWin <= threshold;

sigma       = median(sigmaWin(steady));
noise_power = sigma^2 * Ts;

%% Output
fprintf('\nData file:            %s\n', dataFile);
fprintf('Data sample time:     %.4g s\n', dt);
fprintf('Windows used:         %d of %d (steadiest %d %%)\n', nnz(steady), nWindows, steadyPct);
fprintf('Noise std sigma:      %.4f rad/s\n', sigma);
fprintf('\n>> Noise power for Band-Limited White Noise block:  %.4g\n\n', noise_power);

%% Plot: measured speed with the selected steady windows highlighted
figure('Name', 'Speed noise estimation');
plot(t, w, 'b'); hold on; grid on;
for k = find(steady).'
    idx = (k-1)*nWin + (1:nWin);
    plot(t(idx), w(idx), 'r', 'LineWidth', 1.2);
end
xlabel('Time [s]'); ylabel('\omega_e [rad/s]');
title(sprintf('Steady windows used (red): \\sigma = %.3f rad/s', sigma));
