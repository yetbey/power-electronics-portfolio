%% buck_losses.m
% Analytical loss and efficiency analysis of the buck converter: loss
% breakdown at the nominal point, efficiency versus load for several input
% voltages, and a what-if comparison with a synchronous design.
%
% Project : Power Electronics Portfolio - 01 Buck Converter
% Author  : Yunus Emre Tuncer

%% 1) Design values and folder setup
buck_design;                                   % Computes design values (clears workspace)

scriptDir  = fileparts(mfilename('fullpath'));
resultsDir = fullfile(scriptDir, '..', 'results');

%% 2) Loss breakdown at the nominal operating point
lossNom = buck_loss_model(Vin, Vout, Iout, L, fsw, comp);

lossNames  = {'MOSFET conduction', 'MOSFET switching', 'Gate drive', ...
    'Diode conduction', 'Inductor copper', 'Capacitor ESR'};
lossValues = [lossNom.mosfetCond, lossNom.mosfetSwitch, lossNom.gateDrive, ...
    lossNom.diodeCond, lossNom.inductorCopper, lossNom.capacitorEsr];

fprintf('\n========== LOSS BREAKDOWN (Vin = %g V, Iout = %g A) ==========\n', Vin, Iout);
fprintf('Duty cycle with drops : %.3f (ideal %.3f)\n', lossNom.D, D);
for idx = 1:numel(lossNames)
    fprintf('%-21s : %6.3f W (%4.1f %%)\n', lossNames{idx}, lossValues(idx), ...
        100 * lossValues(idx) / lossNom.total);
end
fprintf('%-21s : %6.3f W\n',  'Total loss', lossNom.total);
fprintf('%-21s : %6.2f %%\n', 'Efficiency', 100 * lossNom.efficiency);

%% 3) What-if: synchronous buck (a low-side MOSFET replaces the diode)
compSync    = comp;
compSync.Vf = 0;                               % No forward-voltage drop
compSync.Rd = comp.RdsOn;                      % Low-side MOSFET on-resistance
compSync.Qg = 2 * comp.Qg;                     % Two gates to drive
lossSync    = buck_loss_model(Vin, Vout, Iout, L, fsw, compSync);

fprintf('\nSynchronous what-if   : %.3f W loss, %.2f %% efficiency\n', ...
    lossSync.total, 100 * lossSync.efficiency);

%% 4) Efficiency versus load for several input voltages
ioutSweep = linspace(0.4, 3, 60);              % Load current [A] (CCM over the whole range)
vinSet    = [VinMin, Vin, VinMax];

effMap  = zeros(numel(vinSet), numel(ioutSweep));
effSync = zeros(1, numel(ioutSweep));
for col = 1:numel(ioutSweep)
    for row = 1:numel(vinSet)
        res = buck_loss_model(vinSet(row), Vout, ioutSweep(col), L, fsw, comp);
        effMap(row, col) = res.efficiency;
    end
    resSync      = buck_loss_model(Vin, Vout, ioutSweep(col), L, fsw, compSync);
    effSync(col) = resSync.efficiency;
end

%% 5) Plots
% Efficiency curves
figEff = figure('Name', 'Buck - Efficiency');
plot(ioutSweep, 100 * effMap', 'LineWidth', 1.5); hold on;
plot(ioutSweep, 100 * effSync, '--', 'LineWidth', 1.5);
grid on; xlabel('Load current [A]'); ylabel('Efficiency [%]');
legendText = arrayfun(@(v) sprintf('V_{in} = %g V', v), vinSet, 'UniformOutput', false);
legend([legendText, {sprintf('Synchronous, V_{in} = %g V', Vin)}], 'Location', 'southwest');
title('Estimated efficiency (analytical loss model)');
exportgraphics(figEff, fullfile(resultsDir, 'efficiency_vs_load.png'), 'Resolution', 150);

% Loss breakdown
figLoss = figure('Name', 'Buck - Loss Breakdown');
barh(categorical(lossNames, lossNames), lossValues);
grid on; xlabel('Loss [W]');
title(sprintf('Loss breakdown at V_{in} = %g V, I_{out} = %g A (\\eta = %.1f %%)', ...
    Vin, Iout, 100 * lossNom.efficiency));
exportgraphics(figLoss, fullfile(resultsDir, 'loss_breakdown.png'), 'Resolution', 150);