%% buck_closed_loop_sim.m
% Simulates the closed-loop switching buck converter with the PI controller
% and compares the start-up and input-voltage step responses with the
% averaged closed-loop model.
%
% Project : Power Electronics Portfolio - 01 Buck Converter
% Author  : Yunus Emre Tuncer

%% 1) Controller design (also runs buck_design)
buck_pi_design;                                % Defines Kp, Ki, Tref, Tline, ...
close all;                                     % Close the design figures

scriptDir  = fileparts(mfilename('fullpath'));
projectDir = fullfile(scriptDir, '..');
addpath(fullfile(projectDir, 'models'));
resultsDir = fullfile(projectDir, 'results');

%% 2) Simulation settings
tStop    = 20e-3;                              % Simulation stop time [s]
tVinStep = 6e-3;                               % Input-voltage step time [s]
dVin     = -4;                                 % Input-voltage step: 24 V -> 20 V

simOut  = sim('buck_closed_loop');
tV      = simOut.vOut.Time;
vOutSim = squeeze(simOut.vOut.Data);
tI      = simOut.iL.Time;
iLSim   = squeeze(simOut.iL.Data);

%% 3) Averaged-model prediction (superposition of both inputs)
tModel  = (0:1e-6:tStop)';
refIn   = Vout * ones(size(tModel));           % Reference: 0 -> Vout at t = 0
lineIn  = dVin * (tModel >= tVinStep);         % Input-voltage step at tVinStep
vModel  = lsim(Tref, refIn, tModel) + lsim(Tline, lineIn, tModel);

%% 4) Metrics
% Start-up overshoot (before the input step)
isStartup         = tV < tVinStep;
overshootSim      = 100 * (max(vOutSim(isStartup)) - Vout) / Vout;
overshootModel    = 100 * (max(vModel(tModel < tVinStep)) - Vout) / Vout;

% Input-voltage step: maximum dip and final error
isAfterStep = tV >= tVinStep;
dipSim      = min(vOutSim(isAfterStep)) - Vout;
dipModel    = min(vModel(tModel >= tVinStep)) - Vout;

isFinal     = tV >= tStop - 1e-3;
finalError  = time_average(tV(isFinal), vOutSim(isFinal)) - Vout;

fprintf('\n========== CLOSED-LOOP SIMULATION (PI) ==========\n');
fprintf('%-30s %10s %10s\n', 'Quantity', 'Averaged', 'Switching');
fprintf('%s\n', repmat('-', 1, 52));
fprintf('%-30s %10.2f %10.2f\n', 'Start-up overshoot [%]', overshootModel, overshootSim);
fprintf('%-30s %10.3f %10.3f\n', 'Max dip after Vin step [V]', dipModel, dipSim);
fprintf('Final error (last 1 ms)        : %.4f V\n', finalError);

%% 5) Plots
fig = figure('Name', 'Buck - Closed-Loop PI Simulation', 'Position', [100 100 900 800]);
tiledlayout(3, 1, 'TileSpacing', 'compact');

nexttile;
plot(tV * 1e3, vOutSim, 'LineWidth', 1); hold on;
plot(tModel * 1e3, vModel, '--', 'LineWidth', 2);
xline(tVinStep * 1e3, ':', 'V_{in} step', 'LabelVerticalAlignment', 'bottom');
grid on; ylabel('v_{out} [V]');
legend('Switching model', 'Averaged model', 'Location', 'southeast');
title('Output voltage: start-up and input-voltage step (PI control)');

nexttile;
plot(tV * 1e3, vOutSim, 'LineWidth', 1); hold on;
plot(tModel * 1e3, vModel, '--', 'LineWidth', 2);
xlim([tVinStep - 0.5e-3, tStop] * 1e3);
grid on; ylabel('v_{out} [V]');
title(sprintf('Zoom: input step %g V -> %g V', Vin, Vin + dVin));

nexttile;
plot(tI * 1e3, iLSim, 'LineWidth', 1);
grid on; xlabel('Time [ms]'); ylabel('i_L [A]');
title('Inductor current');

exportgraphics(fig, fullfile(resultsDir, 'pi_closed_loop_simulation.png'), 'Resolution', 150);