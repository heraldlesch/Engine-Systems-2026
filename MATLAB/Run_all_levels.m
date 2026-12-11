clear; clc; close all;

% these are needed so your pc is not flooded with 10000GB
Simulink.sdi.clear;                    % empty the Data Inspector repository
Simulink.sdi.setAutoArchiveMode(false);
Simulink.sdi.setArchiveRunLimit(0);    % don't keep old runs

runLevels = {'medium'};

for iRunLevel = 1:numel(runLevels)
    sepLevel = runLevels{iRunLevel};
    diary(sprintf('log_joint_%s.txt', sepLevel));      % log per level
    fprintf('\n\n######## sepLevel = %s ########\n', sepLevel);
    try
        Main_function
    catch ME
        fprintf(2, '\nRun %s failed: %s\n', sepLevel, ME.message);
    end
    diary off
    close all
end