%% buck_robustness.m
% Worst-case analysis of the PI and Type III voltage loops over the input-
% voltage and load range (averaged CCM model), plus closed-loop output
% impedance and load-step predictions at the nominal operating point.
%
% Project : Power Electronics Portfolio - 01 Buck Converter
% Author  : Yunus Emre Tuncer

%% 1) Controller designs (also runs buck_design and buck_pi_design)
buck_type3_design;
close all;                                     % Close the design figures

scriptDir  = fileparts(mfilename('fullpath'));
resultsDir = fullfile(scriptDir, '..', 'results');

%% 2) Operating range (controllers stay fixed at their nominal design)
vinRange  = [18 24 30];                        % Input voltage [V]
ioutRange = [0.5 1 2];                         % Load current [A] (CCM above ~0.27 A)

%% 3) Loop margins over the operating range
nCases = numel(vinRange) * numel(ioutRange);
data   = zeros(nCases, 8);
row    = 0;

for vinCase = vinRange
    for ioutCase = ioutRange
        row = row + 1;

        gvdCase = buck_plant(vinCase, Vout/vinCase, L, C, Vout/ioutCase);
        tPiCase = Cpi * gvdCase * Hsense;
        tT3Case = Ct3 * gvdCase * Hsense;

        [~, pmPiCase, ~, wcPiCase] = margin(tPiCase);
        [~, pmT3Case, ~, wcT3Case] = margin(tT3Case);
        stablePi = isstable(feedback(tPiCase, 1));
        stableT3 = isstable(feedback(tT3Case, 1));

        data(row, :) = [vinCase, ioutCase, ...
                        wcPiCase/(2*pi), pmPiCase, stablePi, ...
                        wcT3Case/(2*pi), pmT3Case, stableT3];
    end
end

results = array2table(data, 'VariableNames', ...
    {'Vin_V', 'Iout_A', 'fcPI_Hz', 'pmPI_deg', 'stablePI', ...
     'fcT3_Hz', 'pmT3_deg', 'stableT3'});

fprintf('\n=============== WORST-CASE LOOP ANALYSIS ===============\n');
disp(results);

[minPmPi, idxPi] = min(results.pmPI_deg);
[minPmT3, idxT3] = min(results.pmT3_deg);
fprintf('Worst PI phase margin       : %6.1f deg at Vin = %g V, Iout = %g A\n', ...
        minPmPi, results.Vin_V(idxPi), results.Iout_A(idxPi));
fprintf('Worst Type III phase margin : %6.1f deg at Vin = %g V, Iout = %g A\n', ...
        minPmT3, results.Vin_V(idxT3), results.Iout_A(idxT3));

%% 4) Type III loop gain versus load (nominal input voltage)
loopsVsLoad = cell(1, numel(ioutRange));
legendText  = cell(1, numel(ioutRange));
for idx = 1:numel(ioutRange)
    gvdCase          = buck_plant(Vin, D, L, C, Vout/ioutRange(idx));
    loopsVsLoad{idx} = Ct3 * gvdCase * Hsense;
    legendText{idx}  = sprintf('I_{out} = %g A', ioutRange(idx));
end

opts = bodeoptions;
opts.FreqUnits = 'Hz';
opts.Grid      = 'on';

figLoad = figure('Name', 'Buck - Type III Loop Gain vs Load');
bodeplot(loopsVsLoad{:}, {2*pi*100, 2*pi*100e3}, opts);
legend(legendText, 'Location', 'southwest');
title(sprintf('Type III loop gain vs load (V_{in} = %g V)', Vin));
exportgraphics(figLoad, fullfile(resultsDir, 'robustness_loop_vs_load.png'), 'Resolution', 150);

%% 5) Output impedance and load-step prediction (nominal operating point)
[~, ~, Zout] = buck_plant(Vin, D, L, C, Rload);
ZclPi = minreal(Zout / (1 + T));               % Closed-loop output impedance, PI
ZclT3 = minreal(Zout / (1 + Tt3));             % Closed-loop output impedance, Type III

optsZ = opts;
optsZ.PhaseVisible = 'off';
figZ = figure('Name', 'Buck - Output Impedance');
bodeplot(Zout, ZclPi, ZclT3, {2*pi*10, 2*pi*100e3}, optsZ);
legend('Open loop', 'PI', 'Type III', 'Location', 'northwest');
title('Output impedance |Z_{out}| (dB\Omega)');
exportgraphics(figZ, fullfile(resultsDir, 'robustness_output_impedance.png'), 'Resolution', 150);

% Load step 2 A -> 1 A: vout = -Zout * iload
dIload = -1;                                   % Load current step [A]
tLoad  = (0:1e-6:3e-3)';
dvOpen = step(-dIload * Zout,  tLoad);
dvPi   = step(-dIload * ZclPi, tLoad);
dvT3   = step(-dIload * ZclT3, tLoad);

fprintf('\n------ Load step %+g A (averaged model) ------\n', dIload);
fprintf('Open loop : peak deviation %.3f V\n', max(abs(dvOpen)));
fprintf('PI        : peak deviation %.3f V\n', max(abs(dvPi)));
fprintf('Type III  : peak deviation %.3f V\n', max(abs(dvT3)));
fprintf('Rule of thumb dI/(2*pi*fc*C) for Type III: %.3f V\n', ...
        abs(dIload) / (2*pi*fcT3*C));

figStep = figure('Name', 'Buck - Load Step Prediction');
plot(tLoad * 1e3, Vout + dvOpen, 'LineWidth', 1.5); hold on;
plot(tLoad * 1e3, Vout + dvPi,   'LineWidth', 1.5);
plot(tLoad * 1e3, Vout + dvT3,   'LineWidth', 1.5);
yline(Vout, '--r');
grid on; xlabel('Time [ms]'); ylabel('v_{out} [V]');
legend('Open loop', 'PI', 'Type III', 'Location', 'northeast');
title(sprintf('Load step %g A -> %g A (averaged model)', Iout, Iout + dIload));
exportgraphics(figStep, fullfile(resultsDir, 'robustness_load_step.png'), 'Resolution', 150);