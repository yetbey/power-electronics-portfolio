%% buck_pi_design.m
% Designs a PI output-voltage controller for the buck converter using the
% averaged transfer functions, then evaluates the loop gain, stability
% margins and closed-loop responses (reference step and input-voltage step).
%
% Project : Power Electronics Portfolio - 01 Buck Converter
% Author  : Yunus Emre Tuncer

%% 1) Plant model and folder setup
buck_design;                                   % Computes design values (clears workspace)

scriptDir  = fileparts(mfilename('fullpath'));
resultsDir = fullfile(scriptDir, '..', 'results');

[Gvd, Gvg] = buck_plant(Vin, D, L, C, Rload);
s          = tf('s');

% Voltage sensing path: first-order low-pass filter (unity DC gain)
Hsense = sensing_filter(fSense);
Hdc    = dcgain(Hsense);                       % DC gain of the sensing path

% Worst-case plant for robust design: maximum input voltage, minimum load
GvdWorst = buck_plant(VinMax, Vout/VinMax, L, C, Vout/IoutMin);

%% 2) Design requirements
peakLimit = 0.5;                               % Max worst-case loop gain at the LC resonance (-6 dB)

%% 3) PI controller design, C(s) = Kp + Ki/s
% Worst-case resonant peak of the plant (maximum input voltage, minimum load)
[gvdPeak, wPeakGvd] = getPeakGain(GvdWorst);

% PI zero placed at the worst-case resonant frequency, so |C(j*wPeak)| = sqrt(2)*Kp.
% Kp keeps the worst-case loop gain at the resonance below peakLimit.
Kp = peakLimit / (sqrt(2) * gvdPeak * Hdc);
Ki = Kp * wPeakGvd;

Cpi = Kp + Ki/s;
fz  = Ki / Kp / (2*pi);                        % PI zero frequency [Hz]

%% 4) Loop gain and stability margins
T = Cpi * Gvd * Hsense;
[~, phaseMargin, ~, wcActual] = margin(T);

% Loop gain around the LC resonance (0.5x to 2x the plant peak frequency)
w           = logspace(log10(2*pi*10), log10(2*pi*100e3), 2000);
TWorst      = Cpi * GvdWorst * Hsense;         % Loop gain at the worst-case point
magT        = squeeze(abs(freqresp(TWorst, w)));
isResonance = w > 0.5*wPeakGvd & w < 2*wPeakGvd;
resonantT   = max(magT(isResonance));

fprintf('\n=============== PI CONTROLLER DESIGN ===============\n');
fprintf('Kp                    : %.5f\n', Kp);
fprintf('Ki                    : %.2f 1/s\n', Ki);
fprintf('PI zero frequency     : %.0f Hz\n', fz);
fprintf('Crossover, actual     : %.0f Hz\n', wcActual/(2*pi));
fprintf('Phase margin          : %.1f deg\n', phaseMargin);
fprintf('Worst loop gain at res: %.1f dB (limit %.1f dB)\n', ...
        20*log10(resonantT), 20*log10(peakLimit));

%% 5) Closed-loop transfer functions (averaged model)
Tref  = feedback(Cpi * Gvd, Hsense);           % vout/vref = C*Gvd / (1 + T)
Tline = minreal(Gvg / (1 + T));                % vout/vin with feedback

%% 6) Reference step response (0 -> 12 V)
refInfo = stepinfo(Vout * Tref);
fprintf('\n------ Reference step (0 -> %g V) ------\n', Vout);
fprintf('Rise time (10-90 %%)   : %.2f ms\n', refInfo.RiseTime * 1e3);
fprintf('Settling time (2 %%)   : %.2f ms\n', refInfo.SettlingTime * 1e3);
fprintf('Overshoot             : %.1f %%\n', refInfo.Overshoot);

%% 7) Input-voltage step response (24 V -> 20 V), open loop vs closed loop
dVinTest = -4;                                     % Input voltage step [V]
t    = (0:1e-6:10e-3)';
dvOutOpen   = step(dVinTest * Gvg,   t);
dvOutClosed = step(dVinTest * Tline, t);

fprintf('\n------ Input step (%+g V) ------\n', dVinTest);
fprintf('Open loop  : max dip %.2f V, final %.2f V\n', min(dvOutOpen),   dvOutOpen(end));
fprintf('Closed loop: max dip %.2f V, final %.3f V\n', min(dvOutClosed), dvOutClosed(end));

%% 8) Plots
% Loop gain Bode diagram
opts = bodeoptions;
opts.FreqUnits = 'Hz';
opts.Grid      = 'on';
figLoop = figure('Name', 'Buck - Loop Gain');
bodeplot(Gvd, Cpi, T, {2*pi*10, 2*pi*100e3}, opts);
legend('G_{vd}(s)  plant', 'C(s)  PI controller', 'T(s)  loop gain', 'Location', 'southwest');
title(sprintf('Loop gain: f_c = %.0f Hz, PM = %.0f^\\circ', wcActual/(2*pi), phaseMargin));
exportgraphics(figLoop, fullfile(resultsDir, 'pi_loop_gain.png'), 'Resolution', 150);

% Closed-loop time responses
figResp = figure('Name', 'Buck - PI Closed-Loop Responses', 'Position', [100 100 900 650]);
tiledlayout(2, 1, 'TileSpacing', 'compact');

nexttile;
[yRef, tRef] = step(Vout * Tref, 10e-3);
plot(tRef * 1e3, yRef, 'LineWidth', 1.5); hold on;
yline(Vout, '--r', 'Reference', 'LabelVerticalAlignment', 'bottom');
grid on; ylabel('v_{out} [V]');
title('Reference step (averaged model)');

nexttile;
plot(t * 1e3, Vout + dvOutOpen,   'LineWidth', 1.5); hold on;
plot(t * 1e3, Vout + dvOutClosed, 'LineWidth', 1.5);
yline(Vout, '--r');
grid on; xlabel('Time [ms]'); ylabel('v_{out} [V]');
legend('Open loop', 'Closed loop (PI)', 'Location', 'southeast');
title(sprintf('Input voltage step %g V -> %g V', Vin, Vin + dVinTest));

exportgraphics(figResp, fullfile(resultsDir, 'pi_closed_loop_responses.png'), 'Resolution', 150);