%% buck_analysis.m
% Runs the switching buck converter model and compares the simulation
% results with the analytical design values (steady state and start-up).
%
% Project : Power Electronics Portfolio - 01 Buck Converter
% Author  : Yunus Emre Tuncer

%% 1) Design values and folder setup
buck_design;                                   % Computes design values (clears workspace)

scriptDir  = fileparts(mfilename('fullpath'));
projectDir = fullfile(scriptDir, '..');
addpath(fullfile(projectDir, 'models'));
resultsDir = fullfile(projectDir, 'results');

%% 2) Run the simulation
modelName = 'buck_switching';
simOut    = sim(modelName);

tI      = simOut.iL.Time;
iLSim   = squeeze(simOut.iL.Data);
tV      = simOut.vOut.Time;
vOutSim = squeeze(simOut.vOut.Data);

%% 3) Steady-state metrics (last 1 ms of the simulation)
window    = 1e-3;
isSteadyI = tI >= tI(end) - window;
isSteadyV = tV >= tV(end) - window;

% Time-weighted averages (the solver uses a variable time step)
iLAvgSim   = trapz(tI(isSteadyI), iLSim(isSteadyI)) / window;
vOutAvgSim = trapz(tV(isSteadyV), vOutSim(isSteadyV)) / window;

deltaILSim   = max(iLSim(isSteadyI))   - min(iLSim(isSteadyI));
deltaVoutSim = max(vOutSim(isSteadyV)) - min(vOutSim(isSteadyV));

%% 4) Start-up transient metrics
[vPeakSim, idxPeak] = max(vOutSim);
tPeakSim     = tV(idxPeak);
overshootSim = 100 * (vPeakSim - vOutAvgSim) / vOutAvgSim;

settlingBand = 0.02 * vOutAvgSim;                                     % +/-2 % band
idxLastOut   = find(abs(vOutSim - vOutAvgSim) > settlingBand, 1, 'last');
tSettleSim   = tV(idxLastOut);

% Second-order LC filter theory (averaged model)
w0   = 1 / sqrt(L * C);                        % Natural frequency [rad/s]
zeta = (1 / (2 * Rload)) * sqrt(L / C);        % Damping ratio [-]
overshootTheory = 100 * exp(-pi * zeta / sqrt(1 - zeta^2));
tPeakTheory     = pi / (w0 * sqrt(1 - zeta^2));
tSettleTheory   = 4 / (zeta * w0);             % 2 % criterion (approximation)

%% 5) Comparison table
printRow = @(name, theory, sim) fprintf('%-28s %10.4g %10.4g %8.2f\n', ...
    name, theory, sim, 100 * abs(sim - theory) / abs(theory));

fprintf('\n=========== THEORY vs SIMULATION ===========\n');
fprintf('%-28s %10s %10s %8s\n', 'Quantity', 'Theory', 'Sim', 'Err [%]');
fprintf('%s\n', repmat('-', 1, 60));
printRow('Output voltage avg [V]',  Vout,                   vOutAvgSim);
printRow('Inductor current avg [A]', Iout,                  iLAvgSim);
printRow('Current ripple p-p [A]',  deltaILActual,          deltaILSim);
printRow('Voltage ripple p-p [mV]', deltaVoutActual * 1e3,  deltaVoutSim * 1e3);
printRow('Overshoot [%]',           overshootTheory,        overshootSim);
printRow('Peak time [us]',          tPeakTheory * 1e6,      tPeakSim * 1e6);
printRow('Settling time 2% [us]',   tSettleTheory * 1e6,    tSettleSim * 1e6);
fprintf('Damping ratio zeta = %.3f\n', zeta);

%% 6) Plots
fig = figure('Name', 'Buck - Simulation Results', 'Position', [100 100 900 750]);
tiledlayout(3, 1, 'TileSpacing', 'compact');

nexttile;
plot(tV * 1e3, vOutSim, 'LineWidth', 1.2); hold on;
yline(Vout, '--r', 'Reference');
grid on; ylabel('v_{out} [V]');
title(sprintf('Output voltage (overshoot = %.1f %%)', overshootSim));

nexttile;
plot(tI * 1e3, iLSim, 'LineWidth', 1);
grid on; ylabel('i_L [A]');
title('Inductor current (start-up and steady state)');

nexttile;
plot(tI * 1e3, iLSim, 'LineWidth', 1.5);
grid on; xlabel('Time [ms]'); ylabel('i_L [A]');
xlim([tI(end) - 5 * Tsw, tI(end)] * 1e3);    % Last 5 switching periods
title(sprintf('Inductor current, steady state zoom (\\Deltai_L = %.3f A)', deltaILSim));

exportgraphics(fig, fullfile(resultsDir, 'simulation_results.png'), 'Resolution', 150);