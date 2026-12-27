%% Stage 2: Update vfd_4kw with 440 V Diode Rectifier, DC Link, IGBT Inverter & SPWM
mdl = 'vfd_4kw';
if bdIsLoaded(mdl), close_system(mdl, 0); end
load_system(mdl); open_system(mdl);
Ts = 5e-6; fsw = 5000;
set_param(mdl, 'StopTime', '1.5', 'FixedStep', num2str(Ts));
set_param([mdl '/powergui'], 'SampleTime', num2str(Ts));
set_param([mdl '/Source'], 'Voltage', '440');
set_param([mdl '/LoadStep'], 'Time', '0.9');

% Disconnect Source -> Motor and shift downstream blocks right by 340 px
lh = get_param([mdl '/Source'], 'LineHandles');
delete_line(lh.RConn);
for b = {'Motor','LoadStep','BusSel','RadToRpm','Scope','Mux','Log'}
    p = get_param([mdl '/' b{1}], 'Position');
    set_param([mdl '/' b{1}], 'Position', p + [340 0 340 0]);
end

% Add LineZ (baseline for Stage 5), Rectifier, DC Link, Vdc sensor, Inverter
add_block('powerlib/Elements/Three-Phase Series RLC Branch', [mdl '/LineZ'], ...
    'Position', [150 155 210 225], 'BranchType', 'RL', ...
    'Resistance', '0.05', 'Inductance', '1e-4');

add_block('powerlib/Power Electronics/Universal Bridge', [mdl '/Rectifier'], ...
    'Position', [245 145 315 235], 'Arms', '3', 'Device', 'Diodes', ...
    'SnubberResistance', '1e5', 'SnubberCapacitance', 'inf', 'Ron', '1e-3', 'Lon', '0');

add_block('powerlib/Elements/Series RLC Branch', [mdl '/C_dc'], ...
    'Position', [355 160 390 220], 'Orientation', 'down', 'BranchType', 'RC', ...
    'Resistance', '0.05', 'Capacitance', '1000e-6', 'Setx0', 'on', 'InitialVoltage', '594');

add_block('powerlib/Measurements/Voltage Measurement', [mdl '/V_dc'], ...
    'Position', [405 180 430 205]);

add_block('powerlib/Power Electronics/Universal Bridge', [mdl '/Inverter'], ...
    'Position', [465 145 540 235], 'Orientation', 'left', 'Arms', '3', ...
    'Device', 'IGBT / Diodes', 'SnubberResistance', '1e4', 'SnubberCapacitance', 'inf', ...
    'Ron', '1e-3', 'Lon', '0');

% 5 kHz SPWM (ma = 1.0, 50 Hz -> ~364 Vrms L-L fundamental before Stage 3 THI)
add_block('simulink/Sources/Sine Wave', [mdl '/RefSine'], ...
    'Position', [240 310 275 340], 'Amplitude', '1.0', 'Frequency', '2*pi*50', ...
    'Phase', '[0 -2*pi/3 2*pi/3]', 'SampleTime', num2str(Ts));
add_block('simulink/Sources/Repeating Sequence', [mdl '/Carrier'], ...
    'Position', [240 365 275 395], 'rep_seq_t', sprintf('[0 %.9g %.9g]', 0.5/fsw, 1/fsw), ...
    'rep_seq_y', '[-1 1 -1]');
add_block('simulink/Logic and Bit Operations/Relational Operator', [mdl '/Comp'], ...
    'Position', [315 320 345 355], 'Operator', '>=');
add_block('simulink/Logic and Bit Operations/Logical Operator', [mdl '/NotG'], ...
    'Position', [370 365 400 395], 'Operator', 'NOT');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxP'], 'Position', [380 300 385 345], 'Outputs', '3');
add_block('simulink/Signal Routing/Demux', [mdl '/DemuxN'], 'Position', [420 355 425 400], 'Outputs', '3');
add_block('simulink/Signal Routing/Mux', [mdl '/GateMux'], 'Position', [465 305 470 395], 'Inputs', '6');
add_block('simulink/Signal Attributes/Data Type Conversion', [mdl '/ToDbl'], ...
    'Position', [495 335 535 365], 'OutDataTypeStr', 'double');

% Electrical wiring
for k = 1:3
    add_line(mdl, sprintf('Source/RConn%d', k), sprintf('LineZ/LConn%d', k));
    add_line(mdl, sprintf('LineZ/RConn%d', k), sprintf('Rectifier/LConn%d', k));
    add_line(mdl, sprintf('Inverter/LConn%d', k), sprintf('Motor/LConn%d', k));
end
add_line(mdl, 'Rectifier/RConn1', 'C_dc/LConn1');
add_line(mdl, 'Rectifier/RConn2', 'C_dc/RConn1');
add_line(mdl, 'C_dc/LConn1', 'Inverter/RConn1');
add_line(mdl, 'C_dc/RConn1', 'Inverter/RConn2');
add_line(mdl, 'C_dc/LConn1', 'V_dc/LConn1');
add_line(mdl, 'C_dc/RConn1', 'V_dc/LConn2');

% PWM gate wiring [A+ A- B+ B- C+ C-]
add_line(mdl, 'RefSine/1', 'Comp/1');
add_line(mdl, 'Carrier/1', 'Comp/2');
add_line(mdl, 'Comp/1', 'DemuxP/1');
add_line(mdl, 'Comp/1', 'NotG/1');
add_line(mdl, 'NotG/1', 'DemuxN/1');
for k = 1:3
    add_line(mdl, sprintf('DemuxP/%d', k), sprintf('GateMux/%d', 2*k-1));
    add_line(mdl, sprintf('DemuxN/%d', k), sprintf('GateMux/%d', 2*k));
end
add_line(mdl, 'GateMux/1', 'ToDbl/1');
add_line(mdl, 'ToDbl/1', 'Inverter/1');

% Log Vdc as 4th channel
set_param([mdl '/Mux'], 'Inputs', '4');
add_line(mdl, 'V_dc/1', 'Mux/4');

save_system(mdl);
out = sim(mdl);
t = out.s1.time; y = out.s1.signals.values;
idx = t >= 1.25 & t <= 1.45;
fprintf('Vdc mean: %.1f V | Vdc ripple: %.1f Vpp\n', mean(y(idx,4)), max(y(idx,4))-min(y(idx,4)));
fprintf('No-load speed: %.1f rpm | Loaded speed: %.1f rpm | Te: %.2f N.m\n', ...
    y(find(t>=0.85,1),1), y(find(t>=1.45,1),1), y(find(t>=1.45,1),2));
fprintf('Peak start Ia: %.1f A | Steady-state loaded Ia RMS: %.2f A\n', max(abs(y(:,3))), rms(y(idx,3)));
