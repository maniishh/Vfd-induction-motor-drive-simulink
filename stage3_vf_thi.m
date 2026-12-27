%% Stage 3: Update vfd_4kw with Open-Loop V/f Ramp Start & Third-Harmonic Injection
mdl = 'vfd_4kw';
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(mdl); open_system(mdl);
Ts = str2double(get_param([mdl '/powergui'], 'SampleTime'));
set_param(mdl, 'StopTime', '2.0');
set_param([mdl '/LoadStep'], 'Time', '1.3');

% Remove fixed Stage 2 sine reference
lh = get_param([mdl '/RefSine'], 'LineHandles');
delete_line(lh.Outport);
delete_block([mdl '/RefSine']);

% Ramp f_ref: 0 -> 50 Hz in 0.8 s (62.5 Hz/s)
add_block('simulink/Sources/Ramp', [mdl '/F_ramp'], 'Position', [20 300 50 330], ...
    'slope', '62.5', 'start', '0', 'InitialOutput', '0');
add_block('simulink/Discontinuities/Saturation', [mdl '/F_sat'], 'Position', [75 300 105 330], ...
    'UpperLimit', '50', 'LowerLimit', '0');

% V/f law with 15 V boost: Vll = 15 + (385/50)*f; m = Vll * 2*sqrt(2)/(sqrt(3)*615)
add_block('simulink/Math Operations/Gain', [mdl '/Vf_slope'], 'Position', [130 270 165 295], ...
    'Gain', '385/50');
add_block('simulink/Math Operations/Bias', [mdl '/Vf_boost'], 'Position', [185 270 215 295], ...
    'Bias', '15');
add_block('simulink/Math Operations/Gain', [mdl '/ToModIdx'], 'Position', [230 270 265 295], ...
    'Gain', '2*sqrt(2)/(sqrt(3)*615)');
add_block('simulink/Discontinuities/Saturation', [mdl '/M_sat'], 'Position', [280 270 305 295], ...
    'UpperLimit', '2/sqrt(3)', 'LowerLimit', '0');

% Electrical angle theta = integral(2*pi*f_ref dt)
add_block('simulink/Math Operations/Gain', [mdl '/ToRad'], 'Position', [130 315 165 340], ...
    'Gain', '2*pi');
add_block('simulink/Discrete/Discrete-Time Integrator', [mdl '/Theta'], ...
    'Position', [180 310 215 345], 'SampleTime', num2str(Ts), 'InitialCondition', '0');

% Fundamental sin(theta + [0 -2pi/3 2pi/3]) + (1/6)*sin(3*theta)
add_block('simulink/Sources/Constant', [mdl '/PhaseOff'], 'Position', [130 360 185 385], ...
    'Value', '[0 -2*pi/3 2*pi/3]');
add_block('simulink/Math Operations/Sum', [mdl '/ThetaABC'], 'Position', [225 320 245 345]);
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/Sin1'], ...
    'Position', [255 318 280 347], 'Operator', 'sin');
add_block('simulink/Math Operations/Gain', [mdl '/Harm3'], 'Position', [185 430 210 455], 'Gain', '3');
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/Sin3'], ...
    'Position', [220 428 245 457], 'Operator', 'sin');
add_block('simulink/Math Operations/Gain', [mdl '/THI_gain'], 'Position', [255 430 280 455], 'Gain', '1/6');
add_block('simulink/Math Operations/Sum', [mdl '/AddTHI'], 'Position', [290 322 308 352]);
add_block('simulink/Math Operations/Product', [mdl '/ModProd'], 'Position', [320 295 340 340]);
set_param([mdl '/Comp'], 'Position', [355 312 380 347]);

% Wiring
add_line(mdl, 'F_ramp/1', 'F_sat/1');
add_line(mdl, 'F_sat/1', 'Vf_slope/1');
add_line(mdl, 'Vf_slope/1', 'Vf_boost/1');
add_line(mdl, 'Vf_boost/1', 'ToModIdx/1');
add_line(mdl, 'ToModIdx/1', 'M_sat/1');
add_line(mdl, 'F_sat/1', 'ToRad/1');
add_line(mdl, 'ToRad/1', 'Theta/1');
add_line(mdl, 'Theta/1', 'ThetaABC/1');
add_line(mdl, 'PhaseOff/1', 'ThetaABC/2');
add_line(mdl, 'ThetaABC/1', 'Sin1/1');
add_line(mdl, 'Theta/1', 'Harm3/1');
add_line(mdl, 'Harm3/1', 'Sin3/1');
add_line(mdl, 'Sin3/1', 'THI_gain/1');
add_line(mdl, 'Sin1/1', 'AddTHI/1');
add_line(mdl, 'THI_gain/1', 'AddTHI/2');
add_line(mdl, 'M_sat/1', 'ModProd/1');
add_line(mdl, 'AddTHI/1', 'ModProd/2');
add_line(mdl, 'ModProd/1', 'Comp/1');

% Log f_ref as 5th channel
set_param([mdl '/Mux'], 'Inputs', '5');
add_line(mdl, 'F_sat/1', 'Mux/5');

save_system(mdl);
out = sim(mdl);
t = out.s1.time; y = out.s1.signals.values;
idx = t >= 1.75 & t <= 1.95;
fprintf('Vdc mean: %.1f V | Vdc ripple: %.1f Vpp | f_ref final: %.1f Hz\n', ...
    mean(y(idx,4)), max(y(idx,4))-min(y(idx,4)), y(end,5));
fprintf('No-load speed: %.1f rpm | Loaded speed: %.1f rpm | Te: %.2f N.m\n', ...
    y(find(t>=1.20,1),1), y(find(t>=1.95,1),1), y(find(t>=1.95,1),2));
fprintf('Peak start Ia (0-0.8s): %.1f A | Steady-state loaded Ia RMS: %.2f A\n', ...
    max(abs(y(t<=0.8,3))), rms(y(idx,3)));
