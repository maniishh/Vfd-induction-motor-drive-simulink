%% Stage 4: Update vfd_4kw with Closed-Loop PI Speed Control (Slip Regulation)
mdl = 'vfd_4kw';
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(mdl); open_system(mdl);
Ts = str2double(get_param([mdl '/powergui'], 'SampleTime'));

% Speed reference: 0 -> 1430 rpm (expressed as synchronous Hz = 1430/30 = 47.67 Hz)
set_param([mdl '/F_sat'], 'UpperLimit', '1430/30');
lh = get_param([mdl '/F_sat'], 'LineHandles');
delete_line(lh.Outport);

% Rotor electrical frequency f_r = wm * p/(2*pi) = wm/pi (4-pole, p = 2)
add_block('simulink/Math Operations/Gain', [mdl '/WmToHz'], ...
    'Position', [15 360 55 390], 'Gain', '1/pi');
add_block('simulink/Discrete/Unit Delay', [mdl '/FbDelay'], ...
    'Position', [65 360 95 390], 'SampleTime', num2str(Ts));

% PI slip regulator: e = f_ref* - f_r -> f_slip in [-5, +5] Hz
add_block('simulink/Math Operations/Sum', [mdl '/SpeedErr'], ...
    'Position', [115 305 135 340], 'Inputs', '+-');
add_block('simulink/Discrete/Discrete PID Controller', [mdl '/PI_Slip'], ...
    'Position', [15 215 65 255], 'Controller', 'PI', 'SampleTime', num2str(Ts), ...
    'P', '0.15', 'I', '2.0', 'LimitOutput', 'on', ...
    'UpperSaturationLimit', '5', 'LowerSaturationLimit', '-5', ...
    'AntiWindupMode', 'clamping');

% Stator frequency f_s = clamp(f_r + f_slip, 0, 55) Hz
add_block('simulink/Math Operations/Sum', [mdl '/Fs_sum'], ...
    'Position', [80 220 100 255], 'Inputs', '++');
add_block('simulink/Discontinuities/Saturation', [mdl '/Fs_sat'], ...
    'Position', [110 222 135 252], 'UpperLimit', '55', 'LowerLimit', '0');

% Wiring
add_line(mdl, 'BusSel/1', 'WmToHz/1');
add_line(mdl, 'WmToHz/1', 'FbDelay/1');
add_line(mdl, 'F_sat/1', 'SpeedErr/1');
add_line(mdl, 'FbDelay/1', 'SpeedErr/2');
add_line(mdl, 'SpeedErr/1', 'PI_Slip/1');
add_line(mdl, 'FbDelay/1', 'Fs_sum/1');
add_line(mdl, 'PI_Slip/1', 'Fs_sum/2');
add_line(mdl, 'Fs_sum/1', 'Fs_sat/1');
add_line(mdl, 'Fs_sat/1', 'Vf_slope/1');
add_line(mdl, 'Fs_sat/1', 'ToRad/1');
add_line(mdl, 'Fs_sat/1', 'Mux/5');

save_system(mdl);
out = sim(mdl);
t = out.s1.time; y = out.s1.signals.values;
idx = t >= 1.75 & t <= 1.95;
dip = 1430 - min(y(t >= 1.3, 1));
fprintf('No-load speed: %.1f rpm (fs=%.2f Hz) | Loaded speed: %.1f rpm (fs=%.2f Hz)\n', ...
    y(find(t>=1.20,1),1), y(find(t>=1.20,1),5), y(find(t>=1.95,1),1), y(find(t>=1.95,1),5));
fprintf('Speed dip on load step: %.1f rpm | Te: %.2f N.m\n', dip, y(find(t>=1.95,1),2));
fprintf('Peak start Ia (0-0.8s): %.1f A | Loaded Ia RMS: %.2f A | Vdc: %.1f V\n', ...
    max(abs(y(t<=0.8,3))), rms(y(idx,3)), mean(y(idx,4)));
