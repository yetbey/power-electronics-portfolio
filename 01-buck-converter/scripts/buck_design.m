%% buck_design.m
% Steady-state design of a non-synchronous buck converter.
% Computes the duty cycle, inductor and capacitor values, ripple
% and operating-mode checks from the design specification.
%
% Project : Power Electronics Portfolio - 01 Buck Converter
% Author  : Yunus Emre Tuncer

clear; clc; close all;

%% 1) Design specification
Vin  = 24;                  % Input voltage [V]
Vout = 12;                  % Output voltage [V]
Iout = 2;                   % Rated load current [A]
fsw  = 50e3;                % Switching frequency [Hz]
rippleCurrentRatio = 0.30;  % Allowed peak-to-peak inductor ripple (fraction of Iout)
rippleVoltageRatio = 0.01;  % Allowed peak-to-peak output ripple (fraction of Vout)
loadStepCurrent    = 1;     % Required load-step size [A]
transientLimit     = 0.05;  % Allowed output deviation during a load step (fraction of Vout)
fcTarget           = fsw/10;% Target voltage-loop crossover frequency [Hz]
VinMin             = 18;    % Minimum input voltage [V]
VinMax             = 30;    % Maximum input voltage [V]
IoutMin            = 0.5;   % Minimum load for loop design (CCM) [A]

%% 2) Derived quantities
D         = Vout / Vin;                  % Ideal duty cycle (volt-second balance)
Rload     = Vout / Iout;                 % Load resistance [Ohm]
Pout      = Vout * Iout;                 % Output power [W]
Tsw       = 1 / fsw;                     % Switching period [s]
deltaIL   = rippleCurrentRatio * Iout;   % Target inductor ripple [A]
deltaVout = rippleVoltageRatio * Vout;   % Target output ripple [V]

%% 3) Minimum component values
Lmin = (Vin - Vout) * D / (fsw * deltaIL);   % From inductor current slope during on-time
CminRipple    = deltaIL / (8 * fsw * deltaVout);                             % Ripple requirement
CminTransient = loadStepCurrent / (2*pi * fcTarget * transientLimit * Vout); % Load-step requirement
Cmin          = max(CminRipple, CminTransient);

%% 4) Standard value selection (next higher E12 value)
E12 = [1.0 1.2 1.5 1.8 2.2 2.7 3.3 3.9 4.7 5.6 6.8 8.2];
L = nextStandardValue(Lmin, E12);
C = nextStandardValue(Cmin, E12);

%% 5) Performance with the selected components
deltaILActual   = (Vin - Vout) * D / (fsw * L);
deltaVoutActual = deltaILActual / (8 * fsw * C);
ILpeak    = Iout + deltaILActual / 2;
ILvalley  = Iout - deltaILActual / 2;
Lcritical = (1 - D) * Rload / (2 * fsw);     % CCM/DCM boundary
f0        = 1 / (2 * pi * sqrt(L * C));      % LC filter resonant frequency [Hz]

%% 6) Design report
fprintf('============ BUCK CONVERTER DESIGN ============\n');
fprintf('Specification         : %g V -> %g V, %g A (%g W), fsw = %g kHz\n', ...
    Vin, Vout, Iout, Pout, fsw/1e3);
fprintf('Duty cycle D          : %.3f\n', D);
fprintf('Load resistance       : %.2f Ohm\n', Rload);
fprintf('Inductor  L_min / L   : %.1f uH / %.1f uH\n', Lmin*1e6, L*1e6);
fprintf('C_min ripple/transient: %.2f uF / %.2f uF\n', CminRipple*1e6, CminTransient*1e6);
fprintf('Capacitor C_min / C   : %.2f uF / %.2f uF\n', Cmin*1e6, C*1e6);
fprintf('Current ripple        : %.3f A (%.1f %% of Iout)\n', ...
    deltaILActual, 100*deltaILActual/Iout);
fprintf('Voltage ripple        : %.1f mV (%.2f %% of Vout)\n', ...
    deltaVoutActual*1e3, 100*deltaVoutActual/Vout);
fprintf('Inductor current      : valley %.3f A / peak %.3f A\n', ILvalley, ILpeak);
fprintf('Resonant frequency f0 : %.2f kHz (fsw/f0 = %.1f)\n', f0/1e3, fsw/f0);
if L > Lcritical
    fprintf('Operating mode        : CCM (L > L_crit = %.1f uH)\n', Lcritical*1e6);
else
    fprintf('Operating mode        : WARNING - DCM (L <= L_crit = %.1f uH)\n', Lcritical*1e6);
end

%% 7) Ideal inductor current waveform (3 switching periods)
t     = linspace(0, 3*Tsw, 3000);
phase = mod(t, Tsw) / Tsw;          % Position within each period (0..1)
isOn  = phase < D;                  % Switch state: true = ON
iL    = zeros(size(t));
iL(isOn)  = ILvalley + deltaILActual * phase(isOn) / D;              % Rising slope
iL(~isOn) = ILpeak - deltaILActual * (phase(~isOn) - D) / (1 - D);   % Falling slope

fig = figure('Name', 'Buck - Ideal Inductor Current');
plot(t*1e6, iL, 'LineWidth', 1.5); hold on;
yline(Iout, '--r', 'Average = I_{out}');
grid on;
xlim([0, 3*Tsw*1e6]);
xlabel('Time [\mus]');
ylabel('i_L [A]');
title(sprintf('Ideal inductor current (L = %.0f \\muH, D = %.2f)', L*1e6, D));

%% 8) Save the figure to the results folder
scriptDir  = fileparts(mfilename('fullpath'));
resultsDir = fullfile(scriptDir, '..', 'results');
exportgraphics(fig, fullfile(resultsDir, 'ideal_inductor_current.png'), 'Resolution', 150);

%% 9) Default simulation settings (used by the Simulink model)
tStop = 5e-3;      % Simulation stop time [s]
tStep = 4e-3;      % Duty-cycle step time [s]
dStep = 0;         % Duty-cycle step size (0 = no step)
tVinStep = 4e-3;   % Input-voltage step time [s]
dVin     = 0;      % Input-voltage step size [V] (0 = no step)
fSense   = 25e3;   % Output-voltage sensing filter cutoff [Hz]
tSoftStart = 2e-3; % Reference soft-start ramp time [s]
iLoadBase  = Iout/2;  % Permanently connected load current [A]
iLoadStep  = Iout/2;  % Switched load current [A]
tLoadOff   = 1;       % Switched load disconnect time [s] (1 s = never)
tLoadOn    = 1;       % Switched load reconnect time [s] (1 s = never)

%% 10) Non-ideal component parameters (typical assumed values; replace with datasheet values)
comp.RdsOn  = 20e-3;   % MOSFET on-resistance [Ohm]
comp.tRise  = 20e-9;   % MOSFET switching rise time [s]
comp.tFall  = 20e-9;   % MOSFET switching fall time [s]
comp.Qg     = 10e-9;   % MOSFET total gate charge [C]
comp.Vdrive = 10;      % Gate drive voltage [V]
comp.Vf     = 0.45;    % Schottky diode forward voltage [V]
comp.Rd     = 20e-3;   % Diode dynamic (on) resistance [Ohm]
comp.DCR    = 50e-3;   % Inductor DC resistance [Ohm]
comp.ESR    = 30e-3;   % Output capacitor equivalent series resistance [Ohm]

% Component set used by the switching models (near-ideal by default)
compIdeal       = comp;
compIdeal.RdsOn = 1e-3;
compIdeal.Vf    = 1e-3;
compIdeal.Rd    = 1e-3;
compIdeal.DCR   = 0;
compIdeal.ESR   = 0;
compSim         = compIdeal;

%% Local functions
function value = nextStandardValue(x, series)
%NEXTSTANDARDVALUE Return the smallest standard value that is >= x.
decade     = 10^floor(log10(x));
candidates = [series * decade, 10 * decade];
value      = candidates(find(candidates >= x * (1 - 1e-9), 1));
end