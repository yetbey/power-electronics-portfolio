%% buck_efficiency_sim.m
% Measures the efficiency of the closed-loop switching model (Type III) with
% non-ideal component parameters and compares it with the analytical loss
% model. The switching model uses instantaneous switching, so it is compared
% with the conduction losses of the analytical model only.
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

%% 2) Operating points and simulation settings
ioutPoints = [0.5 1 2 3];                      % Load currents [A]
tStopEff   = 8e-3;                             % Simulation stop time [s]
tAvg       = 2e-3;                             % Averaging window at the end [s]

nPoints   = numel(ioutPoints);
effSim    = zeros(1, nPoints);
effModel  = zeros(1, nPoints);
lossSim   = zeros(1, nPoints);
lossModel = zeros(1, nPoints);

%% 3) Simulate each operating point
for idx = 1:nPoints
    iout = ioutPoints(idx);

    simIn = Simulink.SimulationInput('buck_closed_loop_type3');
    simIn = simIn.setVariable('compSim',   comp);       % Non-ideal components
    simIn = simIn.setVariable('iLoadBase', iout/2);
    simIn = simIn.setVariable('iLoadStep', iout/2);     % Switch stays closed: total = iout
    simIn = simIn.setVariable('tStop',     tStopEff);
    simIn = simIn.setModelParameter('StopTime', num2str(tStopEff));
    simOut = sim(simIn);

    tV      = simOut.vOut.Time;  vOutSim = squeeze(simOut.vOut.Data);
    tIn     = simOut.iIn.Time;   iInSim  = squeeze(simOut.iIn.Data);
    isAvgV  = tV  >= tStopEff - tAvg;
    isAvgI  = tIn >= tStopEff - tAvg;

    pOut = time_average(tV(isAvgV), vOutSim(isAvgV).^2) / (Vout / iout);
    pIn  = Vin * time_average(tIn(isAvgI), iInSim(isAvgI));
    effSim(idx)  = pOut / pIn;
    lossSim(idx) = pIn - pOut;

    % Analytical model: conduction losses only (no switching or gate losses)
    lm = buck_loss_model(Vin, Vout, iout, L, fsw, comp);
    lossModel(idx) = lm.mosfetCond + lm.diodeCond + lm.inductorCopper + lm.capacitorEsr;
    effModel(idx)  = Vout * iout / (Vout * iout + lossModel(idx));
end

%% 4) Comparison table
fprintf('\n====== EFFICIENCY: SWITCHING MODEL vs ANALYTICAL (conduction only) ======\n');
fprintf('%8s %14s %14s %12s %12s\n', 'Iout [A]', 'Loss sim [W]', 'Loss model [W]', ...
    'Eff sim [%]', 'Eff model [%]');
for idx = 1:nPoints
    fprintf('%8.2f %14.3f %14.3f %12.2f %12.2f\n', ioutPoints(idx), lossSim(idx), ...
        lossModel(idx), 100*effSim(idx), 100*effModel(idx));
end

%% 5) Plot
figEff = figure('Name', 'Buck - Simulated vs Analytical Efficiency');
plot(ioutPoints, 100*effSim, 'o-', 'LineWidth', 1.5, 'MarkerSize', 8); hold on;
plot(ioutPoints, 100*effModel, 's--', 'LineWidth', 1.5, 'MarkerSize', 8);
grid on; xlabel('Load current [A]'); ylabel('Efficiency [%]');
legend('Switching model (simulated)', 'Analytical model (conduction losses)', ...
    'Location', 'southwest');
title(sprintf('Efficiency at V_{in} = %g V: simulation vs analytical model', Vin));
exportgraphics(figEff, fullfile(resultsDir, 'efficiency_sim_vs_model.png'), 'Resolution', 150);