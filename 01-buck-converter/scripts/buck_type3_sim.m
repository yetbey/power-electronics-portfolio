%% buck_type3_sim.m
% Simulates the closed-loop switching buck converter with the Type III
% compensator, validates it against the averaged model and compares its
% input-voltage step response with the PI-controlled converter.
%
% Project : Power Electronics Portfolio - 01 Buck Converter
% Author  : Yunus Emre Tuncer

%% 1) Controller designs (also runs buck_design and buck_pi_design)
buck_type3_design;
close all;                                     % Close the design figures

scriptDir  = fileparts(mfilename('fullpath'));
projectDir = fullfile(scriptDir, '..');
addpath(fullfile(projectDir, 'models'));
resultsDir = fullfile(projectDir, 'results');

%% 2) Simulation settings (shared by both models)
tStop    = 12e-3;                              % Simulation stop time [s]
tVinStep = 6e-3;                               % Input-voltage step time [s]
dVin     = -4;                                 % Input-voltage step: 24 V -> 20 V

simT3 = sim('buck_closed_loop_type3');
simPI = sim('buck_closed_loop');

tT3  = simT3.vOut.Time;   vT3  = squeeze(simT3.vOut.Data);
tPI  = simPI.vOut.Time;   vPI  = squeeze(simPI.vOut.Data);
tIT3 = simT3.iL.Time;     iLT3 = squeeze(simT3.iL.Data);

%% 3) Averaged-model prediction for the Type III loop
TrefT3   = feedback(Ct3 * Gvd, Hsense);        % vout/vref with Type III
tModel   = (0:1e-6:tStop)';
refIn    = Vout * min(tModel / tSoftStart, 1); % Soft-start ramp, then constant
lineIn   = dVin * (tModel >= tVinStep);        % Input-voltage step
vModelT3 = lsim(TrefT3, refIn, tModel) + lsim(TlineT3, lineIn, tModel);

%% 4) Metrics (switching models)
band = 0.02 * Vout;                            % +/-2 % recovery band
[dipPI, recPI] = step_metrics(tPI, vPI, tVinStep, Vout, band);
[dipT3, recT3] = step_metrics(tT3, vT3, tVinStep, Vout, band);

isStartup     = tT3 < tVinStep;
overshootT3   = 100 * (max(vT3(isStartup)) - Vout) / Vout;

fprintf('\n====== INPUT STEP %+g V: PI vs TYPE III (switching models) ======\n', dVin);
fprintf('%-28s %10s %10s\n', 'Quantity', 'PI', 'Type III');
fprintf('%s\n', repmat('-', 1, 50));
fprintf('%-28s %10.3f %10.3f\n', 'Max dip [V]',              dipPI, dipT3);
fprintf('%-28s %10.2f %10.2f\n', 'Recovery time (2 %%) [ms]', recPI*1e3, recT3*1e3);
fprintf('Type III start-up overshoot (incl. ripple): %.2f %%\n', overshootT3);

%% 5) Plots
fig = figure('Name', 'Buck - Type III Simulation', 'Position', [100 100 900 800]);
tiledlayout(3, 1, 'TileSpacing', 'compact');

nexttile;
plot(tT3 * 1e3, vT3, 'LineWidth', 1); hold on;
plot(tModel * 1e3, vModelT3, '--', 'LineWidth', 2);
xline(tVinStep * 1e3, ':', 'V_{in} step', 'LabelVerticalAlignment', 'bottom');
grid on; ylabel('v_{out} [V]');
legend('Switching model', 'Averaged model', 'Location', 'southeast');
title('Type III: soft-start and input-voltage step');

nexttile;
plot(tPI * 1e3, vPI, 'LineWidth', 1); hold on;
plot(tT3 * 1e3, vT3, 'LineWidth', 1);
xlim([tVinStep - 0.5e-3, tStop] * 1e3);
grid on; ylabel('v_{out} [V]');
legend('PI', 'Type III', 'Location', 'southeast');
title(sprintf('Input step %g V -> %g V: PI vs Type III (switching models)', Vin, Vin + dVin));

nexttile;
plot(tIT3 * 1e3, iLT3, 'LineWidth', 1);
grid on; xlabel('Time [ms]'); ylabel('i_L [A]');
title('Inductor current (Type III)');

exportgraphics(fig, fullfile(resultsDir, 'type3_closed_loop_simulation.png'), 'Resolution', 150);

%% Local functions
function [dip, recoveryTime] = step_metrics(t, v, tStep, vRef, band)
%STEP_METRICS Maximum dip and recovery time after a disturbance at tStep.
isAfter      = t >= tStep;
dip          = min(v(isAfter)) - vRef;
idxOut       = find(isAfter & abs(v - vRef) > band, 1, 'last');
recoveryTime = t(idxOut) - tStep;
end