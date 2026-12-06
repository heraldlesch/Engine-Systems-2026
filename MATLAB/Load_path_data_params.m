fprintf('\n============== LOAD DATA ==============\n')

% Load Paths
% Folder containing this script (Main.m)
matlabFolder = fileparts(mfilename('fullpath'));

% Project root folder
projectFolder = fileparts(matlabFolder);

% Add remaining folders in project folder to path
addpath(matlabFolder);
addpath(fullfile(projectFolder, 'Simulink'));
addpath(fullfile(projectFolder, 'Plots'));
addpath(fullfile(projectFolder, 'Data'));

% Load Parameters
Parameters
fprintf('\nParameters Script loaded\n')

% Simulation Options
options.sim_options = simopt;
options.enablePlot = false;
options.fig_num = 1;

if runIdentification
    % Load Measurement Data
    quasi = load('quasistatic_0001.mat');
    id = load('dynamic_0002.mat');

    % Parameter identification
    params = linparid(params, quasi.meas);
    params = nonlinparid_Intake_Manifold(params, id, options);
    params = nonlinparid_Engine_Torque_and_Inertia(params, id, options);

    % Save Identified parameters (overwrites old file)
    save(fullfile(matlabFolder, 'identified_params.mat'), 'params');

    fprintf('\nAll parameters identified and saved:\n');

else

    % Load previously identified parameters
    load('identified_params.mat');
    fprintf('\nPreviously identified parameters loaded\n\n');

end

% Display parameters
if disp_params
    disp(params);
end