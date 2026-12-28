function loss = buck_loss_model(Vin, Vout, Iout, L, fsw, comp)
%BUCK_LOSS_MODEL Analytical CCM loss model of a non-synchronous buck converter.
%   loss = BUCK_LOSS_MODEL(Vin, Vout, Iout, L, fsw, comp) returns a struct with
%   the duty cycle including conduction drops, the individual losses [W],
%   the total loss [W] and the efficiency. COMP holds the component parameters.
%
%   Project : Power Electronics Portfolio - 01 Buck Converter
%   Author  : Yunus Emre Tuncer

% Duty cycle from volt-second balance including conduction drops
vOn  = Vin - Iout*(comp.RdsOn + comp.DCR) - Vout;       % Inductor voltage, switch on
vOff = Vout + comp.Vf + Iout*(comp.Rd + comp.DCR);      % Inductor voltage magnitude, switch off
D    = vOff / (vOn + vOff);

% CCM triangular current waveforms
dIL      = vOn * D / (fsw * L);                         % Peak-to-peak inductor ripple [A]
iValley  = Iout - dIL/2;
iPeak    = Iout + dIL/2;
iLrms2   = Iout^2 + dIL^2/12;                           % Squared RMS inductor current
iSwRms2  = D * iLrms2;                                  % Squared RMS switch current
iDRms2   = (1 - D) * iLrms2;                            % Squared RMS diode current
iCRms2   = dIL^2 / 12;                                  % Squared RMS capacitor current

% Individual losses [W]
loss.D              = D;
loss.mosfetCond     = iSwRms2 * comp.RdsOn;
loss.mosfetSwitch   = 0.5 * Vin * (iValley*comp.tRise + iPeak*comp.tFall) * fsw;
loss.gateDrive      = comp.Qg * comp.Vdrive * fsw;
loss.diodeCond      = comp.Vf * Iout * (1 - D) + iDRms2 * comp.Rd;
loss.inductorCopper = iLrms2 * comp.DCR;
loss.capacitorEsr   = iCRms2 * comp.ESR;

loss.total = loss.mosfetCond + loss.mosfetSwitch + loss.gateDrive + ...
    loss.diodeCond + loss.inductorCopper + loss.capacitorEsr;

pOut            = Vout * Iout;
loss.efficiency = pOut / (pOut + loss.total);
end